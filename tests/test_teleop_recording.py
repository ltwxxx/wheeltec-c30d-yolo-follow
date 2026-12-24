"""Exercise the robot recorder without launching an encoder or using the camera."""
import io
from types import SimpleNamespace

import pytest

import teleop_recording as video


@pytest.mark.parametrize('failure', ['disk', 'missing', 'bad_clip', 'timeout'])
def test_recording_failure_never_publishes_a_partial_clip(tmp_path, monkeypatch, failure):
    recorder = video.CameraRecorder(tmp_path)
    monkeypatch.setattr(video.shutil, 'which', lambda name: None if failure == 'missing' else name)
    free = video.RESERVE_BYTES + video.MAX_BYTES - int(failure == 'disk')
    monkeypatch.setattr(video.shutil, 'disk_usage', lambda _: SimpleNamespace(free=free))

    def fail(path):
        assert failure not in ('disk', 'missing')
        path.write_bytes(b'broken')
        if failure == 'timeout':
            raise video.subprocess.TimeoutExpired('ffmpeg', 10)
        raise ValueError('invalid')

    monkeypatch.setattr(recorder, '_capture', fail)
    recorder._record('wheeltec-20261224-123456-abcdef987654.mp4')
    assert not list(tmp_path.iterdir())
    assert recorder.status()['phase'] == 'idle'
    assert '已保存' not in recorder.status()['message']


def test_capture_uses_only_local_camera_and_quits_gracefully(tmp_path, monkeypatch):
    recorder = video.CameraRecorder(tmp_path)
    path = tmp_path / 'clip.mp4.part'
    calls = []

    class Encoder:
        stdin = io.BytesIO()
        done = False

        def __init__(self, args, **kwargs):
            calls.append(args)
            assert args[args.index('-i') + 1] == 'http://127.0.0.1:18767/color.mjpg'
            assert '-an' in args and args[-1] == str(path)
            assert int(args[args.index('-t') + 1]) == video.MAX_SECONDS
            assert int(args[args.index('-fs') + 1]) == video.MAX_BYTES

        def poll(self):
            return 0 if self.done else None

        def communicate(self, *, input, timeout):
            assert input == b'q\n' and timeout <= 10
            self.done = True

    monkeypatch.setattr(video.subprocess, 'Popen', Encoder)
    monkeypatch.setattr(video, 'valid_clip', lambda p: p == path)
    recorder._stop.set()
    assert recorder._capture(path) == ''
    assert len(calls) == 1 and Encoder.stdin.closed
