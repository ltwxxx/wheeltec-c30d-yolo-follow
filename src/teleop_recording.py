"""One bounded, robot-local front camera recording, independent of drive control."""
import json
import logging
from pathlib import Path
import re
import secrets
import shutil
import subprocess
import threading
import time


CAMERA = 'http://127.0.0.1:18767/color.mjpg'
CLIP = re.compile(r'wheeltec-[0-9]{8}-[0-9]{6}-[0-9a-f]{12}\.mp4')
MAX_SECONDS = 15 * 60
MAX_BYTES = 1024 ** 3
RESERVE_BYTES = 2 * 1024 ** 3


def encoder_command(path):
    # The multipart source has no declared frame rate. Timestamp each exposure
    # on arrival so dropped frames never speed up the drive in the saved file.
    return [
        'nice', '-n', '8', 'ffmpeg', '-hide_banner', '-loglevel', 'error', '-n',
        '-rw_timeout', '3000000', '-use_wallclock_as_timestamps', '1',
        '-threads', '1', '-analyzeduration', '100000', '-probesize', '60000',
        '-f', 'mpjpeg', '-i', CAMERA, '-an', '-c:v', 'libx264', '-preset', 'ultrafast',
        '-threads', '1', '-crf', '22', '-pix_fmt', 'yuv420p', '-r', '30', '-g', '30',
        '-t', str(MAX_SECONDS), '-fs', str(MAX_BYTES), '-flush_packets', '1',
        '-movflags', '+faststart', '-f', 'mp4', str(path),
    ]


def valid_clip(path):
    result = subprocess.run(
        ['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries',
         'stream=codec_name,nb_frames', '-of', 'json', str(path)],
        capture_output=True, timeout=6, check=True,
    )
    streams = json.loads(result.stdout).get('streams', [])
    return bool(streams and streams[0].get('codec_name') == 'h264'
                and int(streams[0].get('nb_frames', 0)) > 0)


class CameraRecorder:
    def __init__(self, directory):
        self.directory = Path(directory)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._phase = 'idle'
        self._name = self._message = ''
        self._started = 0.

    def status(self):
        with self._lock:
            elapsed = time.monotonic() - self._started if self._started else 0.
            return dict(phase=self._phase, id=self._name, elapsed_s=int(elapsed),
                        message=self._message, limit_s=MAX_SECONDS)

    def available(self, name):
        if not CLIP.fullmatch(name):
            return False
        path = self.directory / name
        return not path.is_symlink() and path.is_file()

    def clips(self):
        clips = []
        for path in self.directory.glob('wheeltec-*.mp4'):
            if self.available(path.name):
                clips.append(dict(name=path.name, bytes=path.stat().st_size))
        return sorted(clips, key=lambda item: item['name'], reverse=True)

    def start(self):
        with self._lock:
            if self._phase != 'idle':
                raise ValueError('已有录像任务，请等待当前录像保存')
            self._name = time.strftime('wheeltec-%Y%m%d-%H%M%S-') + secrets.token_hex(6) + '.mp4'
            self._phase, self._message = 'starting', ''
            self._stop.clear()
            threading.Thread(target=self._record, args=(self._name,), daemon=True).start()

    def stop(self, name):
        with self._lock:
            if not name or name != self._name or self._phase == 'idle':
                raise ValueError('录像已结束或已更换，请查看当前录像')
            self._phase = 'saving'
            self._stop.set()

    def _capture(self, path):
        # Only this worker waits for disk or FFmpeg. No control locks, extra
        # camera device opens, or second preview stream over the SSH link.
        process = subprocess.Popen(encoder_command(path), stdin=subprocess.PIPE,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        reason = ''
        deadline = time.monotonic() + MAX_SECONDS
        previous_size, last_change = 0, time.monotonic()
        try:
            while process.poll() is None:
                if self._stop.wait(.25):
                    break
                now = time.monotonic()
                size = path.stat().st_size if path.exists() else 0
                if size > previous_size:
                    previous_size, last_change = size, now
                    with self._lock:
                        if self._phase == 'starting':
                            self._phase, self._started = 'recording', now
                if now - last_change > 5:
                    reason = '相机数据中断'
                    break
                if now >= deadline or size >= MAX_BYTES:
                    reason = '已达单段上限'
                    break
                if shutil.disk_usage(self.directory).free < RESERVE_BYTES:
                    reason = '车端空间不足'
                    break
            with self._lock:
                self._phase = 'saving'
            if process.poll() is None:
                # FFmpeg closes the MP4 index on q. A hung camera cannot block
                # the console or leave an unbounded encoder behind.
                process.communicate(input=b'q\n', timeout=10)
            elif not self._stop.is_set() and not reason:
                reason = ('已达单段上限' if time.monotonic() >= deadline - 1
                          or path.stat().st_size >= MAX_BYTES else '相机数据中断')
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
            process.stdin.close()
        if not valid_clip(path):
            raise ValueError('没有可用画面')
        return reason

    def _record(self, name):
        path = self.directory / (name + '.part')
        message = '录像失败，请检查车头相机和车端编码器'
        try:
            self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
            if not all(shutil.which(tool) for tool in ('nice', 'ffmpeg', 'ffprobe')):
                message = '车端缺少 FFmpeg 录像工具'
            elif shutil.disk_usage(self.directory).free < RESERVE_BYTES + MAX_BYTES:
                message = '车端可用空间不足 3 GiB，请先整理录像'
            else:
                reason = self._capture(path)
                path.rename(self.directory / name)
                message = (reason + '，' if reason else '') + '已保存到小车'
        except (OSError, ValueError, subprocess.SubprocessError):
            logging.exception('Could not finish camera recording')
        finally:
            try:
                path.unlink(missing_ok=True)
            finally:
                with self._lock:
                    self._phase, self._message, self._started = 'idle', message, 0.
