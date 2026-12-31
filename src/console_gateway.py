"""Keep the 8769 UI online when the direct driver suspends the robot viewer."""
import asyncio
from pathlib import Path

from aiohttp import ClientError, ClientSession, ClientTimeout, web
from jinja2 import Environment, FileSystemLoader
from yarl import URL

from drive_session import DRIVE_ACTIONS, DRIVE_READS, DriveSession, command_timeout, frame_headers


PAGES = {'/', '/teleop', '/lab', '/room'}
HOP_HEADERS = {
    'connection', 'keep-alive', 'proxy-authenticate', 'proxy-authorization',
    'te', 'trailer', 'transfer-encoding', 'upgrade',
}


def error(message, status=409):
    return web.json_response({'ok': False, 'error': message}, status=status)


@web.middleware
async def local_only(request, handler):
    host = request.headers.get('Host', '')
    if host not in ('localhost:8769', '127.0.0.1:8769'):
        return error('请使用本机 8769 控制台', 400)
    origin = request.headers.get('Origin')
    if origin is not None and origin != 'http://' + host:
        return error('请求来源无效', 403)
    if request.method not in ('GET', 'HEAD', 'POST') or not request.raw_path.startswith('/'):
        return error('不支持该请求', 405)
    if request.path.startswith('/direct/') and request.method == 'POST':
        if not origin or request.content_type != 'application/json':
            return error('直驱操作需要同源 JSON 请求', 403)
    try:
        return await handler(request)
    except (ClientError, asyncio.TimeoutError):
        return error('车端暂时无响应，请检查小车连接', 503)


async def protect(request, response):
    response.headers['Cache-Control'] = 'no-store'
    response.headers['X-Frame-Options'] = 'DENY'
    response.headers['X-Content-Type-Options'] = 'nosniff'


class Gateway:
    def __init__(self, viewer, drive):
        self.viewer = viewer
        self.drive = drive
        self.control = DriveSession(self.send)

    async def connections(self, app):
        async with ClientSession(auto_decompress=False, trust_env=False) as client:
            self.client = client
            yield

    async def console(self, request):
        # Preserve the original Host, Origin, page identity, byte ranges and streaming.
        headers = {k: v for k, v in request.headers.items()
                   if k.lower() not in HOP_HEADERS | {'content-length', 'x-wheeltec-direct'}}
        headers['X-Wheeltec-Direct'] = '1'
        target = URL(self.viewer + request.raw_path, encoded=True)
        page = request.method == 'GET' and request.path in PAGES
        body = await request.read() if request.can_read_body else None
        timeout = ClientTimeout(total=None, sock_connect=3, sock_read=5 if page else 90)
        try:
            upstream = await self.client.request(request.method, target, data=body, headers=headers,
                                                 allow_redirects=False, timeout=timeout)
        except (ClientError, asyncio.TimeoutError):
            if page:
                raise web.HTTPFound('/direct?paused=1')
            raise
        async with upstream:
            if page and upstream.status in (404, 502, 503):
                # The direct controller serves only /healthz on the viewer port.
                raise web.HTTPFound('/direct?paused=1')
            headers = {k: v for k, v in upstream.headers.items() if k.lower() not in HOP_HEADERS}
            response = web.StreamResponse(status=upstream.status, headers=headers)
            await response.prepare(request)
            try:
                async for data in upstream.content.iter_any():
                    await response.write(data)
                await response.write_eof()
            except (ClientError, asyncio.TimeoutError, ConnectionError):
                response.force_close()
            return response

    async def read_drive(self, request):
        resource = request.match_info['resource']
        if resource not in DRIVE_READS:
            raise web.HTTPNotFound()
        async with self.client.get(self.drive + '/api/' + resource, allow_redirects=False,
                                   timeout=ClientTimeout(total=3)) as result:
            expected = 'image/jpeg' if resource == 'camera.jpg' and result.status == 200 else 'application/json'
            if result.content_type != expected:
                return error('直驱服务响应格式错误', 502)
            body = await result.read()
            headers = frame_headers(body, result.headers) if expected == 'image/jpeg' else None
            return web.Response(body=body, status=result.status, content_type=expected, headers=headers)

    async def send(self, action, payload):
        timeout = command_timeout(action)
        async with self.client.post(self.drive + '/api/' + DRIVE_ACTIONS[action], json=payload,
                                    timeout=ClientTimeout(total=timeout), allow_redirects=False) as response:
            data = await response.json()
            if not isinstance(data, dict):
                raise ValueError
            return response.status, data

    async def command(self, request):
        action = request.match_info['action']
        if action not in DRIVE_ACTIONS:
            raise web.HTTPNotFound()
        if request.content_length is None or request.content_length > 1024:
            return error('请求长度无效', 413)
        try:
            body = await request.json()
        except ValueError:
            return error('无效的 JSON', 400)
        status, result = await self.control.execute(action, body)
        return web.json_response(result, status=status)


def make_app(viewer='http://127.0.0.1:18769', drive='http://127.0.0.1:12345', templates=None):
    if templates is None:
        folder = Path(__file__).resolve().parent
        templates = folder / 'templates' if (folder / 'templates').is_dir() else folder.parent / 'web/templates'
    env = Environment(loader=FileSystemLoader(templates), autoescape=True)
    html = env.get_template('direct.html').render()

    async def direct_page(request):
        return web.Response(text=html, content_type='text/html')

    gateway = Gateway(viewer, drive)
    app = web.Application(middlewares=[local_only], client_max_size=512 * 1024 + 1)
    app.cleanup_ctx.append(gateway.connections)
    app.on_response_prepare.append(protect)
    app.router.add_get('/direct', direct_page)
    app.router.add_get('/direct/api/{resource}', gateway.read_drive)
    app.router.add_post('/direct/api/{action}', gateway.command)
    app.router.add_route('*', '/{path:.*}', gateway.console)
    return app


if __name__ == '__main__':
    web.run_app(make_app(), host='127.0.0.1', port=8769, access_log=None)
