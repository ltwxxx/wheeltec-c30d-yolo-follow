"""Real local HTTP servers with simulated hardware. Never connect to a vehicle."""
import asyncio
from contextlib import asynccontextmanager

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from console_gateway import make_app
from drive_session import vector

HOST = '127.0.0.1:8769'
HEADERS = {'Host': HOST, 'Origin': 'http://' + HOST}
ARMED = {'mode': 'armed', 'lease_held': True, 'backend': 'direct'}


@asynccontextmanager
async def servers(handler):
    upstream = web.Application()
    upstream.router.add_route('*', '/{path:.*}', handler)
    async with TestServer(upstream) as robot:
        address = str(robot.make_url('/')).rstrip('/')
        async with TestClient(TestServer(make_app(address, address)), headers=HEADERS) as client:
            yield client


def test_viewer_identity_ranges_and_takeover_fallback():
    async def robot(request):
        assert request.headers['Host'] == HOST
        assert request.headers['X-Wheeltec-Direct'] == '1'
        if request.path in ('/', '/teleop'):
            return web.Response(status=404)
        if request.path == '/follow':
            assert request.headers['X-Follow-Page'] == 'unique'
            assert (await request.json())['stop']
            return web.json_response({'ok': True})
        if request.path == '/video':
            assert request.query['fps'] == '30' and request.headers['Range'] == 'bytes=0-2'
            return web.Response(body=b'abc', status=206, headers={'Content-Range': 'bytes 0-2/8'})
        return web.json_response({'view_only': True, 'bf_shim': True})

    async def run():
        async with servers(robot) as client:
            for path in ('/', '/teleop'):
                response = await client.get(path, allow_redirects=False)
                assert response.status == 302 and response.headers['Location'] == '/direct?paused=1'
            assert (await (await client.get('/healthz')).json())['bf_shim']
            response = await client.post('/follow', json={'stop': True}, headers={'X-Follow-Page': 'unique'})
            assert (await response.json())['ok']
            response = await client.get('/video?fps=30', headers={'Range': 'bytes=0-2'})
            assert response.status == 206 and await response.read() == b'abc'
            assert response.headers['Content-Range'] == 'bytes 0-2/8'

    asyncio.run(run())


def test_page_is_passive_and_controls_are_scoped():
    calls = []

    async def robot(request):
        calls.append((request.path, await request.json() if request.method == 'POST' else None))
        if request.path == '/api/camera.jpg':
            return web.Response(body=b'frame', content_type='image/jpeg', headers={'X-BTF-Camera-Age-Ms': '21'})
        return web.json_response({'ok': True, 'motion': ARMED})

    async def run():
        async with servers(robot) as client:
            response = await client.get('/direct')
            page = await response.text()
            assert 'href="/direct" aria-current="page"' in page and 'href="/teleop"' in page
            assert response.headers['X-Frame-Options'] == 'DENY'
            assert (await (await client.get('/direct/api/state')).json())['motion'] == ARMED
            frame = await client.get('/direct/api/camera.jpg?quality=low')
            assert await frame.read() == b'frame'
            assert frame.headers['X-BTF-Camera-Age-Ms'] == '21'
            assert frame.headers['X-Wheeltec-Frame']
            assert calls == [('/api/state', None), ('/api/camera.jpg', None)]
            assert (await client.get('/direct', headers={'Host': 'untrusted'})).status == 400
            path = '/direct/api/'
            assert (await client.post(path+'arm', headers={'Origin': 'http://other'}, json={})).status == 403
            assert (await client.post(path+'unlimited', json={'on': True})).status == 404
            for action in ('manual', 'heartbeat', 'release'):
                assert (await client.post(path+action, json={'owner': 'not-this-tab'})).status == 409
            assert len(calls) == 2
            owner = (await (await client.post(path+'arm', json={})).json())['owner']
            assert (await client.post(path+'arm', json={})).status == 409
            assert (await client.post(path+'heartbeat', json={'owner': owner})).status == 200
            cmd = {'forward_mps': .25, 'turn_rad_s': -2.5}
            assert (await client.post(path+'manual', json=dict(cmd, owner=owner))).status == 200
            assert calls[-1] == ('/api/direct/manual', cmd)
            assert (await client.post(path+'manual', json=dict(cmd, owner=owner, forward_mps=2))).status == 400
            assert (await client.post(path+'release', json={'owner': owner})).status == 200
            assert (await client.post(path+'manual', json=dict(cmd, owner=owner))).status == 409
            assert calls[-1] == ('/api/stop', {})
            assert (await client.post(path+'estop', json={})).status == 200
            assert calls[-1] == ('/api/estop', {})

    asyncio.run(run())


def test_estop_wins_during_preflight():
    async def run():
        entered, resume = asyncio.Event(), asyncio.Event()
        actions = []

        async def robot(request):
            actions.append(request.path)
            if request.path == '/api/direct/arm':
                entered.set()
                await resume.wait()
            return web.json_response({'ok': True, 'motion': ARMED})

        async with servers(robot) as client:
            task = asyncio.ensure_future(client.post('/direct/api/arm', json={}))
            await asyncio.wait_for(entered.wait(), timeout=3)
            assert (await client.post('/direct/api/estop', json={})).status == 200
            resume.set()
            assert (await task).status == 409
            assert actions == ['/api/direct/arm', '/api/estop', '/api/estop']

    asyncio.run(run())


@pytest.mark.parametrize('forward,turn,valid', [
    (1., -2.5, True), (-1., 2.5, True), (0, 4, True), (0, -4, True), (0, 0, True),
    (.1, 3, False), (-1.01, 0, False), (True, 0, False), ('1', 0, False),
    (float('nan'), 0, False), (0, float('inf'), False),
])
def test_direct_limits(forward, turn, valid):
    assert (vector({'forward_mps': forward, 'turn_rad_s': turn}) is not None) == valid
