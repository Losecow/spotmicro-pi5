"""
robot/camera.py

라즈베리파이 카메라 화면을 JPEG 사진으로 계속 받아 오는 모듈입니다.

Raspberry Pi OS에 들어 있는 rpicam-vid 프로그램을 실행해 그 출력을 읽습니다.
화면을 보는 사람이 있을 때만 카메라를 켜고, 5초 동안 아무도 안 보면 끕니다.
"""

import shutil
import subprocess
import threading
import time

IDLE_S = 5.0        # 이 시간 동안 아무도 안 보면 카메라를 끕니다.
RETRY_S = 3.0       # 카메라가 안 켜졌을 때 다시 시도하는 간격
START, END = b"\xff\xd8", b"\xff\xd9"     # JPEG 사진의 처음과 끝


def camera_command(width, height, fps, rotate):
    program = shutil.which("rpicam-vid") or shutil.which("libcamera-vid")
    if not program:
        return None
    return ["nice", "-n", "10", program, "-t", "0", "-n", "--codec", "mjpeg", "-o", "-", "--flush",
            "--width", str(width), "--height", str(height), "--framerate", str(fps),
            "--quality", "50", "--rotation", str(rotate)]


class Camera:
    def __init__(self, command):
        self.command = command
        self.error = "" if command else "rpicam-vid 프로그램이 없어요."
        self.frame, self.number = None, 0
        self.wanted = 0.0
        self.retry_at = 0.0
        self.process = None
        self.changed = threading.Condition()

    def get(self, after, timeout=2.0):
        """after번보다 새로운 사진을 (번호, 사진)으로 돌려줍니다. 없으면 None입니다."""
        end = time.monotonic() + timeout
        with self.changed:
            self.wanted = time.monotonic()
            self._start()
            while self.frame is None or self.number <= after:
                left = end - time.monotonic()
                if left <= 0 or (self.error and self.process is None):
                    return None
                self.changed.wait(left)
            return self.number, self.frame

    def _start(self):
        if self.process or not self.command or time.monotonic() < self.retry_at:
            return
        self.error, self.frame = "", None
        try:
            self.process = subprocess.Popen(self.command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except OSError as e:
            self.error = f"카메라를 켜지 못했어요. ({e})"
            self.retry_at = time.monotonic() + RETRY_S
            return
        threading.Thread(target=self._read, args=(self.process,), daemon=True).start()

    def _read(self, process):
        log = []
        threading.Thread(target=lambda: log.extend(process.stderr.read().decode(errors="replace").splitlines()[-3:]),
                         daemon=True).start()
        data = b""
        while True:
            part = process.stdout.read1(65536)
            if not part or time.monotonic() - self.wanted > IDLE_S:
                break
            data += part
            while (end := data.find(END)) >= 0:
                begin = data.find(START)
                if 0 <= begin < end:
                    with self.changed:
                        self.frame, self.number = data[begin:end + 2], self.number + 1
                        self.changed.notify_all()
                data = data[end + 2:]
            if len(data) > 4_000_000:
                data = b""
        failed = not part
        self._kill(process)
        time.sleep(0.1)
        with self.changed:
            if self.process is process:
                self.process, self.frame = None, None
            if failed:
                text = " ".join(log)
                self.error = ("카메라를 찾지 못했어요. 케이블을 확인하세요." if "no cameras" in text.lower()
                              else "카메라를 다른 프로그램이 쓰고 있어요." if "in use" in text.lower() or "acquire" in text.lower()
                              else "카메라가 꺼졌어요. " + text[-120:])
                self.retry_at = time.monotonic() + RETRY_S
            self.changed.notify_all()

    @staticmethod
    def _kill(process):
        process.terminate()
        try:
            process.wait(2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()

    def close(self):
        process = self.process
        if process:
            self._kill(process)
