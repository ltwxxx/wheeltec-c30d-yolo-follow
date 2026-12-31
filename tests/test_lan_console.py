"""Exercise the LAN UI with a stand-in HTTPS access policy and simulated car."""
import asyncio
import gzip
from io import BytesIO
import json
from types import SimpleNamespace

from PIL import Image
from tornado.httpclient import AsyncHTTPClient
from tornado.httpserver import HTTPServer
from tornado.testing import bind_unused_port
from tornado.web import Application, HTTPError, RequestHandler

from lan_console import install_routes, lan_links
from runtime_paths import TEMPLATES_DIR


def test_mobile_links_avoid_a_phone_loopback_and_duplicate_direct_tabs():
    lab = b'<a class="row reconstruction" href="http://127.0.0.1:8772/"><svg></svg></a><a href="/room">Room</a>'
    assert b'127.0.0.1' not in lan_links('/lab', lab)
    assert b'href="/room"' in lan_links('/lab', lab)
    paper = lan_links('/paper/', b'<a class="link" href="/lab">Lab</a>')
    assert lan_links('/paper/', paper).count(b'href="/direct"') == 1


def test_lan_console_keeps_access_checks_and_shares_direct_controls():
    calls = []
    preview_reads, writes = [], []
    paused = False
    source = BytesIO()
    Image.new('RGB', (640, 480), 'teal').save(source, 'JPEG')

    class Robot(RequestHandler):
        def get(self):
            if self.request.path == '/teleop/frame.jpg':
                preview_reads.append(self.request.query)
                if self.get_query_argument('boot') != 'current':
                    raise HTTPError(409)
                if self.get_query_argument('after', '') == 'rgb-12':
                    self.set_status(204)
                    return
                if self.get_query_argument('preview') == 'missing':
                    self.redirect('/camera.jpg')
                    return
                self.set_header('Content-Type', 'image/jpeg')
                self.set_header('X-Frame-Id', 'rgb-12')
                self.set_header('X-Stamp-Ns', '12300000000')
                self.set_header('Cache-Control', 'public')
                self.finish(source.getvalue())
            elif self.request.path == '/camera.jpg':
                self.set_header('Content-Type', 'image/jpeg')
                self.set_header('X-BTF-Camera-Age-Ms', '65')
                self.finish(source.getvalue())
            elif self.request.path == '/api/camera.jpg':
                self.set_header('Content-Type', 'image/jpeg')
                self.finish(b'frame')
            elif self.request.path == '/api/state':
                self.finish({'state': 'idle', 'detail': 'live' * 800})
            elif paused:
                raise HTTPError(404)
            else:
                assert self.request.headers.get('X-Wheeltec-Direct') == '1'
                self.finish('<a href="/direct">Drive</a><a href="http://127.0.0.1:8770/">Paper</a>')

        def post(self):
            calls.append((self.request.path, json.loads(self.request.body)))
            self.finish({'ok': True, 'motion': {'mode': 'armed', 'backend': 'direct', 'lease_held': True}})

    class AccessPolicy(RequestHandler):
        def write(self, chunk):
            if self.request.path == '/teleop/frame.jpg' and self.get_status() == 200:
                writes.append(len(chunk))
            super().write(chunk)

        def prepare(self):
            self.set_header('Cache-Control', 'no-store')
            if not self.request.headers.get('X-Test-Session'):
                raise HTTPError(401)
            paths = lan.GETS if self.request.method == 'GET' else lan.POSTS
            if self.request.path not in paths:
                raise HTTPError(404)

        async def get(self):
            self.finish('original handler')

        async def post(self):
            await self.get()

    def serve(handler):
        sock, port = bind_unused_port()
        server = HTTPServer(Application([(r'/.*', handler)]))
        server.add_socket(sock)
        return server, f'http://127.0.0.1:{port}'

    def rewrite(path, html):
        return html.replace(b'http://127.0.0.1:8770/', b'/paper/')

    lan = SimpleNamespace(Console=AccessPolicy, PAGES={'/'}, GETS={'/', '/status', '/teleop/frame.jpg'},
                          POSTS=set(), rewrite=rewrite)

    async def run():
        nonlocal paused
        robot, upstream = serve(Robot)
        install_routes(lan, TEMPLATES_DIR, upstream, upstream, upstream)
        gateway, url = serve(lan.Console)
        client = AsyncHTTPClient()

        async def fetch(path, body=None, authorized=True, headers=None):
            return await client.fetch(
                url + path, method='POST' if body is not None else 'GET',
                headers={**({'X-Test-Session': 'ok'} if authorized else {}), **(headers or {})},
                decompress_response=False,
                body=json.dumps(body) if body is not None else None, follow_redirects=False, raise_error=False,
            )

        try:
            assert (await fetch('/direct', authorized=False)).code == 401
            assert (await fetch('/direct/api/arm', {}, authorized=False)).code == 401
            assert (await fetch('/direct/api/unlimited', {})).code == 404
            assert (await fetch('/shutdown', {})).code == 404
            assert (await fetch('/status')).body == b'original handler'
            uri = '/teleop/frame.jpg?preview=small&boot=current'
            assert (await fetch(uri, authorized=False)).code == 401
            assert (await fetch(uri, {})).code == 404
            assert not preview_reads
            frame = await fetch(uri)
            assert preview_reads == ['preview=small&boot=current']
            assert frame.code == 200 and frame.body == source.getvalue()
            assert frame.headers['Content-Type'] == 'image/jpeg'
            assert frame.headers['X-Frame-Id'] == 'rgb-12' and frame.headers['X-Stamp-Ns'] == '12300000000'
            assert int(frame.headers['Content-Length']) == len(frame.body)
            assert frame.headers['Cache-Control'] == 'no-store'
            assert len(writes) > 1 and max(writes) <= 1200
            assert (await fetch(uri + '&after=rgb-12')).code == 204
            assert (await fetch(uri.replace('current', 'old'))).code == 409
            assert (await fetch(uri.replace('small', 'missing'))).code == 502
            assert (await fetch('/teleop/frame.jpg')).body == b'original handler'
            home = (await fetch('/')).body
            assert b'href="/direct"' in home and b'href="/paper/"' in home
            page = (await fetch('/direct')).body
            assert b'aria-keyshortcuts="Escape"' in page and b'href="/paper/"' in page
            encoding = {'Accept-Encoding': 'br, gzip'}
            compressed = await fetch('/direct', headers=encoding)
            assert compressed.headers['Content-Encoding'] == 'gzip'
            assert 'Accept-Encoding' in compressed.headers['Vary']
            assert 'no-cache' in compressed.headers['Cache-Control']
            assert gzip.decompress(compressed.body) == page
            check = dict(encoding, **{'If-None-Match': compressed.headers['Etag']})
            assert (await fetch('/direct', headers=check)).code == 304
            assert (await fetch('/direct', headers=check, authorized=False)).code == 401
            assert (await fetch('/direct', headers={'Accept-Encoding': 'gzip;q=0'})).body == page
            info = await fetch('/direct/api/state', headers=encoding)
            assert info.headers['Cache-Control'] == 'no-store'
            assert json.loads(gzip.decompress(info.body))['state'] == 'idle'
            assert json.loads((await fetch('/direct/api/state')).body)['state'] == 'idle'
            assert (await fetch('/direct/api/camera.jpg')).body == b'frame'
            ids = set()
            for tier, width in [('low', 256), ('medium', 384), ('high', 640)]:
                frame = await fetch('/direct/api/camera.jpg?quality=' + tier, headers=encoding)
                assert frame.headers['Cache-Control'] == 'no-store'
                assert frame.headers['X-BTF-Camera-Age-Ms'] == '65'
                assert 'Content-Encoding' not in frame.headers
                ids.add(frame.headers['X-Wheeltec-Frame'])
                assert Image.open(BytesIO(frame.body)).size == (width, width * 3 // 4)
            assert len(ids) == 1
            assert (await fetch('/direct/api/camera.jpg?quality=low', authorized=False)).code == 401
            assert (await fetch('/direct/api/manual', {'owner': 'wrong'})).code == 409
            assert calls == []
            owner = json.loads((await fetch('/direct/api/arm', {})).body)['owner']
            paused = True
            assert (await fetch('/', headers=check)).headers['Location'] == '/direct?paused=1'
            assert (await fetch('/direct')).code == 200
            assert (await fetch('/direct/api/heartbeat', {'owner': owner})).code == 200
            assert (await fetch('/direct/api/estop', {})).code == 200
            assert (await fetch('/direct/api/heartbeat', {'owner': owner})).code == 409
            assert calls == [('/api/direct/arm', {}), ('/api/heartbeat', {}), ('/api/estop', {})]
        finally:
            for server in (gateway, robot):
                server.stop()
                await server.close_all_connections()

    asyncio.run(run())
