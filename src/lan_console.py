"""Extend the installed Wheeltec HTTPS gateway without changing its network policy."""
import asyncio
import gzip
from io import BytesIO
import json
from pathlib import Path
import re

from jinja2 import Environment, FileSystemLoader
from PIL import Image
from tornado.httpclient import AsyncHTTPClient, HTTPClientError
from tornado.iostream import StreamClosedError
from tornado.web import HTTPError

from drive_session import DRIVE_ACTIONS, DRIVE_READS, DriveSession, command_timeout, frame_headers


VIEWER_PAGES = {'/', '/teleop', '/room', '/lab'}
PREFIX = '/direct/api/'
PREVIEWS = {'low': (256, 45), 'medium': (384, 58), 'high': (640, 68)}
# Only single, complete responses. Never buffer or compress SSE, MJPEG or control posts.
JSON_READS = {
    PREFIX + 'state', '/status', '/teleop/state', '/room/map', '/room/sightings',
    '/lab/map', '/lab/scan', '/lab/cloud', '/lab/model', '/paper/status',
}


def preview(jpeg, quality):
    width, level = PREVIEWS[quality]
    with Image.open(BytesIO(jpeg), formats=['JPEG']) as image:
        if image.width * image.height > 4096 * 2160:
            raise ValueError('Oversized camera frame')
        image.thumbnail((width, width), Image.Resampling.BILINEAR)
        target = BytesIO()
        image.save(target, format='JPEG', quality=level)
        return target.getvalue()


def accepts_gzip(header):
    for item in header.lower().split(','):
        coding, _, params = item.partition(';')
        if coding.strip() == 'gzip':
            if not params:
                return True
            try:
                return 0 < float(params.strip().removeprefix('q=')) <= 1
            except ValueError:
                return False
    return False


def lan_links(path, html):
    """Keep mobile links on the authenticated origin, including older GPU templates."""
    if path == '/lab':
        # LingBot only has a desktop loopback listener. A phone cannot reach it at 127.0.0.1.
        html = re.sub(
            rb'<a [^>]*href="http://127\.0\.0\.1:8772/"[^>]*>.*?</a>',
            '<span class="meta">LingBot 三维重建仅限控制电脑</span>'.encode(), html, count=1, flags=re.S,
        )
    if path == '/paper/' and b'href="/direct"' not in html:
        lab = b'<a class="link" href="/lab"'
        html = html.replace(lab, '<a class="link" href="/direct">极速直驱</a>'.encode() + lab, 1)
    return html


def install_routes(lan, templates, viewer='http://127.0.0.1:18769', drive='http://127.0.0.1:12345',
                   sensor='http://127.0.0.1:18812'):
    """Register only UI routes. The original prepare(), login and stream handlers stay in charge."""
    env = Environment(loader=FileSystemLoader(templates), autoescape=True)
    direct = env.get_template('direct.html').render().encode()
    lan.PAGES.add('/direct')
    lan.GETS.add('/direct')
    lan.GETS.update(PREFIX + key for key in DRIVE_READS)
    lan.POSTS.update(PREFIX + key for key in DRIVE_ACTIONS)
    original_rewrite = lan.rewrite

    def rewrite(path, html):
        return lan_links(path, original_rewrite(path, html))

    lan.rewrite = rewrite

    async def send(action, body):
        result = await AsyncHTTPClient().fetch(
            drive + '/api/' + DRIVE_ACTIONS[action], method='POST',
            headers={'Content-Type': 'application/json'}, body=json.dumps(body),
            request_timeout=command_timeout(action), follow_redirects=False, raise_error=False,
        )
        data = json.loads(result.body)
        if not isinstance(data, dict):
            raise ValueError
        return result.code, data

    session = DriveSession(send)

    class UnifiedConsole(lan.Console):
        def write(self, chunk):
            # The gateway writes rewritten pages and finite upstream bodies once as bytes.
            # Login, errors and JSON command responses keep the original no-store policy.
            path = self.request.path
            if self.request.method == 'GET' and self.get_status() == 200 and isinstance(chunk, bytes):
                if path in lan.PAGES:
                    # Tornado checks the representation ETag after auth and the viewer pause check.
                    self.set_header('Cache-Control', 'private, no-cache, must-revalidate')
                if (path in lan.PAGES or path in JSON_READS) and len(chunk) >= 1024:
                    self.add_header('Vary', 'Accept-Encoding')
                    if accepts_gzip(self.request.headers.get('Accept-Encoding', '')):
                        chunk = gzip.compress(chunk, compresslevel=4, mtime=0)
                        self.set_header('Content-Encoding', 'gzip')
            super().write(chunk)

        async def get(self):
            # The installed handler delegates approved JSON posts to get() after authentication.
            path = self.request.path
            if path == '/direct':
                self.set_header('Content-Type', 'text/html; charset=utf-8')
                self.finish(lan.rewrite(path, direct))
            elif path.startswith(PREFIX):
                try:
                    await self.drive_request(path[len(PREFIX):])
                except (OSError, HTTPClientError, asyncio.TimeoutError):
                    raise HTTPError(503)
            elif path in VIEWER_PAGES and self.request.method == 'GET':
                await self.viewer_page(path)
            elif (path == '/teleop/frame.jpg' and self.request.method == 'GET'
                  and 'preview' in self.request.query_arguments):
                await self.teleop_preview()
            else:
                await super().get()

        async def teleop_preview(self):
            """Pace only the authenticated, on-demand JPEG over the vehicle WLAN."""
            try:
                reply = await AsyncHTTPClient().fetch(
                    viewer + self.request.uri, request_timeout=.5, follow_redirects=False, raise_error=False,
                )
            except (OSError, HTTPClientError, asyncio.TimeoutError):
                raise HTTPError(503)
            if reply.code in (204, 404, 409, 503):
                self.set_status(reply.code)
                return
            if (reply.code != 200 or reply.headers.get('Content-Type', '').split(';')[0] != 'image/jpeg'
                    or not reply.body or not reply.headers.get('X-Frame-Id') or not reply.headers.get('X-Stamp-Ns')):
                raise HTTPError(502)
            self.set_header('Content-Type', 'image/jpeg')
            for name in ('X-Frame-Id', 'X-Stamp-Ns'):
                self.set_header(name, reply.headers[name])
            self.set_header('Content-Length', len(reply.body))
            # Leave space for the HTTPS response headers in the first packet. Subsequent
            # writes should fit a single segment. Tornado restores Nagle after finish().
            stream = self.request.connection.stream
            stream.set_nodelay(True)
            offset, size = 0, 600
            try:
                while not stream.closed():
                    self.write(reply.body[offset:offset + size])
                    offset += size
                    if offset >= len(reply.body):
                        break
                    await self.flush()
                    await asyncio.sleep(.002)
                    size = 1200
            except StreamClosedError:
                return

        async def viewer_page(self, path):
            try:
                reply = await AsyncHTTPClient().fetch(
                    viewer + self.request.uri, headers={'X-Wheeltec-Direct': '1'},
                    request_timeout=5, follow_redirects=False, raise_error=False,
                )
            except (OSError, HTTPClientError, asyncio.TimeoutError):
                self.redirect('/direct?paused=1')
                return
            if reply.code in (404, 502, 503):
                # While direct control is active the viewer responds only to /healthz.
                self.redirect('/direct?paused=1')
                return
            if reply.code != 200 or not reply.headers.get('Content-Type', '').startswith('text/html'):
                raise HTTPError(502)
            self.set_header('Content-Type', 'text/html; charset=utf-8')
            self.finish(lan.rewrite(path, reply.body))

        async def drive_request(self, action):
            if self.request.method == 'POST' and action in DRIVE_ACTIONS:
                if len(self.request.body) > 1024:
                    raise HTTPError(413)
                try:
                    body = json.loads(self.request.body)
                except ValueError:
                    raise HTTPError(400)
                status, result = await session.execute(action, body)
                self.set_status(status)
                self.finish(result)
                return
            if self.request.method != 'GET' or action not in DRIVE_READS:
                raise HTTPError(404)
            quality = self.get_query_argument('quality', '') if action == 'camera.jpg' else ''
            if quality in PREVIEWS:
                # Same loopback JPEG the hub reads, including the age it drops when proxying.
                # Older installations without this sensor can still serve the original JPEG.
                try:
                    frame = await AsyncHTTPClient().fetch(
                        sensor + '/camera.jpg', request_timeout=.45, follow_redirects=False,
                    )
                except (OSError, HTTPClientError, asyncio.TimeoutError):
                    pass
                else:
                    if frame.code != 200 or frame.headers.get('Content-Type', '').split(';')[0] != 'image/jpeg':
                        raise HTTPError(502)
                    try:
                        data = await asyncio.to_thread(preview, frame.body, quality)
                    except (OSError, ValueError):
                        raise HTTPError(502)
                    self.set_header('Content-Type', 'image/jpeg')
                    for key, value in frame_headers(frame.body, frame.headers).items():
                        self.set_header(key, value)
                    self.finish(data)
                    return
            reply = await AsyncHTTPClient().fetch(
                drive + '/api/' + action, request_timeout=3, follow_redirects=False, raise_error=False,
            )
            expected = 'image/jpeg' if action == 'camera.jpg' and reply.code == 200 else 'application/json'
            if reply.headers.get('Content-Type', '').split(';')[0] != expected or 300 <= reply.code < 400:
                raise HTTPError(502)
            self.set_status(reply.code)
            self.set_header('Content-Type', expected)
            if expected == 'image/jpeg':
                for key, value in frame_headers(reply.body, reply.headers).items():
                    self.set_header(key, value)
            self.finish(reply.body)

    lan.Console = UnifiedConsole


if __name__ == '__main__':
    # Supplied by the existing on-vehicle installation, including its private WLAN settings.
    import gateway

    install_routes(gateway, Path(__file__).resolve().parent / 'templates')
    asyncio.run(gateway.main())
