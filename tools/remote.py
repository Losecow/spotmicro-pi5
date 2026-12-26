"""아이폰이나 컴퓨터의 웹 브라우저로 로봇을 조종하는 프로그램입니다.

    python tools/remote.py            # 로봇 조종
    python tools/remote.py --fake     # 로봇 없이 화면만 시험

실행하면 나오는 주소를 같은 와이파이(핫스팟)에 있는 기기의 브라우저에서 엽니다.
버튼을 누르고 있는 동안만 움직이고, 0.5초 동안 신호가 없으면 스스로 멈춥니다.
"""
import argparse
import json
import math
import signal
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "tools"), str(ROOT / "tests")]
from robot.camera import Camera, camera_command  # noqa: E402
from robot.motion import DT, FORWARD_SPEED, TURN_SPEED, Motion, clamp  # noqa: E402

PAGE = Path(__file__).with_name("remote.html")
SIGNAL_LOST_S = 0.5        # 폰 신호가 이만큼 없으면 멈춥니다.
DRIVER_FREE_S = 2.0        # 조종하던 기기가 이만큼 조용하면 다른 기기가 조종할 수 있습니다.
BOARD_LOST_S = 0.5         # 서보 보드가 이만큼 응답하지 않으면 멈춥니다.
FALL_DEG, FALL_S = 45.0, 0.3
HEADING_KP, HEADING_MAX = 2.0, 4.0   # 똑바로 걸을 때 방향을 되돌리는 세기와 한계 (도/s)
ACTIONS = ("rise", "sit", "lie", "stand_up", "freeze", "shutdown")


def say(text):
    try:
        print(text, flush=True)
    except OSError:
        pass                        # SSH가 끊겨 출력할 곳이 없어도 로봇은 계속 제어합니다.


class Remote:
    """웹에서 받은 명령을 제어 루프에 넘겨 주는 곳입니다."""

    def __init__(self):
        self.lock = threading.Lock()
        self.driver = None
        self.seen = -math.inf
        self.seq = -1
        self.ack = 0
        self.command = {}
        self.actions = []
        self.status = {"state": "off", "message": "", "heading": 0.0}

    def receive(self, data):
        now = time.monotonic()
        who = str(data.get("id", ""))[:40]
        with self.lock:
            if who != self.driver and now - self.seen > DRIVER_FREE_S:
                self.driver, self.seq, self.ack = who, -1, 0
            mine = who == self.driver
            act = data.get("act") or {}
            name, number = act.get("name"), int(act.get("n", 0))
            if mine and int(data.get("seq", 0)) > self.seq:    # 늦게 도착한 옛 명령은 버립니다.
                self.seq, self.seen = int(data.get("seq", 0)), now
                self.command = {k: self._pair(data.get(k)) for k in ("drive", "lean", "move")}
                if name in ACTIONS and number > self.ack:
                    self.ack = number
                    self.actions.append(name)
            elif not mine and name == "freeze":                # 비상 정지는 누구나 누를 수 있습니다.
                self.actions.append(name)
            return {**self.status, "driver": mine, "ack": self.ack if mine else number}

    @staticmethod
    def _pair(value):
        try:
            a, b = (float(v) for v in value)
        except (TypeError, ValueError):
            return 0.0, 0.0
        return (clamp(a, 1.0), clamp(b, 1.0)) if math.isfinite(a) and math.isfinite(b) else (0.0, 0.0)

    def take(self):
        """지금 명령과 새로 눌린 동작을 꺼냅니다. 신호가 끊겼으면 빈 명령입니다."""
        with self.lock:
            actions, self.actions = self.actions, []
            alive = time.monotonic() - self.seen < SIGNAL_LOST_S
            return (dict(self.command) if alive else {}), actions

    def publish(self, **status):
        with self.lock:
            self.status = status


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    disable_nagle_algorithm = True
    timeout = 30
    remote = None
    camera = None

    def _send(self, body, kind, code=200, **headers):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for name, value in headers.items():
            self.send_header(name.replace("_", "-"), value)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self._send(PAGE.read_bytes(), "text/html; charset=utf-8")
        elif self.path.startswith("/frame.jpg?"):
            self._send_frame()
        else:
            self._send(b"", "text/plain", 404)

    def _send_frame(self):
        """가장 새 사진 한 장을 보냅니다. 폰이 받고 나서 다음 장을 달라고 하므로 조종 신호가 밀리지 않습니다."""
        try:
            after = int(self.path.split("?", 1)[1])
        except ValueError:
            after = 0
        found = self.camera.get(after)
        if found:
            self._send(found[1], "image/jpeg", X_Frame=str(found[0]))
        else:
            self._send(self.camera.error.encode(), "text/plain; charset=utf-8", 503)

    def do_POST(self):
        try:
            size = int(self.headers.get("Content-Length", 0))
            if self.path != "/api" or not 0 < size < 2000 or "json" not in self.headers.get("Content-Type", ""):
                raise ValueError
            answer = self.remote.receive(json.loads(self.rfile.read(size)))
        except (ValueError, TypeError, AttributeError):
            self.close_connection = True
            self._send(b"{}", "application/json", 400)
            return
        self._send(json.dumps(answer).encode(), "application/json")

    def log_message(self, *args):
        pass


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        pass                        # 폰이 화면을 끄면 연결이 끊기는 것은 정상입니다.


# ---------------------------------------------------------------
# 하드웨어
# ---------------------------------------------------------------
class ServoOutput:
    """바뀐 서보에만 명령을 보냅니다. I2C가 느려서(50 kHz) 보내는 양을 줄입니다."""

    def __init__(self):
        from robot.servo import ServoController
        self.servos = ServoController()
        self.names = list(self.servos.servos)
        self.sent, self.ok, self.turn = {}, {}, 0

    def wake(self, angles):
        """힘이 풀린 서보를 하나씩 켭니다. 한꺼번에 켜면 전류가 크게 튑니다."""
        self.sent.clear()
        self.ok.clear()
        for name in self.names:
            self._set(name, angles[name])
            time.sleep(0.05)

    def _set(self, name, deg):
        board = self.servos.servos[name]["board"]
        self.ok.setdefault(board, time.monotonic())
        try:
            self.servos.set_angle(name, deg)
            self.sent[name] = deg
            self.ok[board] = time.monotonic()
        except OSError:
            self.sent.pop(name, None)

    def write(self, angles):
        """서보에 보냅니다. 응답하지 않는 보드가 있으면 그 주소를 돌려줍니다."""
        self.turn = (self.turn + 1) % len(self.names)       # 안 바뀐 서보도 하나씩 돌아가며 확인합니다.
        for i, name in enumerate(self.names):
            if i == self.turn or abs(angles[name] - self.sent.get(name, 999.0)) > 0.1:
                self._set(name, angles[name])
        now = time.monotonic()
        return next((b for b, t in self.ok.items() if now - t > BOARD_LOST_S), None)

    def release(self):
        for _ in range(3):
            self.servos.release_all()
            time.sleep(0.02)

    def close(self):
        self.servos.close()


class FakeOutput:
    def __init__(self):
        self.on = False

    def wake(self, angles):
        self.on = True

    def write(self, angles):
        return None

    def release(self):
        self.on = False

    def close(self):
        pass


def make_imu(bus):
    import imu_test as bno
    from walk_straight import YawSensor

    class Imu(YawSensor):
        """도는 각도와 함께, 섰을 때보다 얼마나 기울었는지도 잽니다."""

        up = None
        level = None

        def _raw_rate(self):
            d = self.bus.read_i2c_block_data(self.addr, 0x14, 6)
            gyro = [bno.to_signed(d[i], d[i + 1]) / 16 for i in (0, 2, 4)]
            up = bno.read_gravity(self.bus, self.addr)
            size = math.sqrt(sum(a * a for a in up))
            if not 5 < size < 15:
                raise OSError("중력 값이 이상합니다.")
            self.up = [a / size for a in up]
            return sum(w * a for w, a in zip(gyro, self.up))

        def set_level(self):
            self.level = self.up

        def tilt(self):
            if not self.level or not self.up or self.misses:
                return 0.0
            return math.degrees(math.acos(clamp(sum(a * b for a, b in zip(self.up, self.level)), 1.0)))

    return Imu(bus)


# ---------------------------------------------------------------
# 제어 루프
# ---------------------------------------------------------------
class Controller:
    def __init__(self, remote, output, imu):
        self.remote, self.output, self.imu = remote, output, imu
        self.motion = Motion()
        self.message = ""
        self.heading_goal = None
        self.stood = self.fallen = 0.0
        self.powered = False

    def shut_down_pi(self):
        """파이 전원을 끕니다. 로봇이 힘을 푼 상태에서만 됩니다."""
        if self.motion.state != "off":
            return
        if isinstance(self.output, FakeOutput):
            self.message = "시험 중이라 끄지 않았어요."
            return
        result = subprocess.run(["sudo", "-n", "systemctl", "poweroff"], capture_output=True, timeout=5)
        self.message = ("파이를 끄는 중이에요. 초록 불이 꺼지면 배터리를 빼세요." if result.returncode == 0
                        else "파이를 끄지 못했어요. 터미널에서 sudo poweroff를 쓰세요.")

    def act(self, name):
        if name == "shutdown":
            self.shut_down_pi()
            return
        done = getattr(self.motion, name)()
        if name == "rise" and done:
            self.message = ""
            self.stood = 0.0
            if self.imu:
                self.imu.level, self.imu.yaw = None, 0.0
            self.output.wake(self.motion.step())
            self.powered = True
        elif done and name != "freeze":
            self.message = ""

    def tick(self):
        yaw = self.imu.update() if self.imu else 0.0
        command, actions = self.remote.take()
        for name in actions:
            self.act(name)
        self._watch_fall()
        go, turn = command.get("drive", (0.0, 0.0))
        v, w = go * FORWARD_SPEED, turn * TURN_SPEED
        if v and not w and self.motion.state == "walk":        # 똑바로 걸을 때는 처음 방향을 지킵니다.
            if self.heading_goal is None:
                self.heading_goal = yaw
            w = clamp(HEADING_KP * (self.heading_goal - yaw), HEADING_MAX)
        else:
            self.heading_goal = None
        angles = self.motion.step(v, w, command.get("lean", (0.0, 0.0)), command.get("move", (0.0, 0.0)))
        if angles is None:
            if self.powered:
                self.output.release()
                self.powered = False
        else:
            lost = self.output.write(angles)
            if lost:
                self.motion.freeze()
                self.message = f"서보 보드 {lost} 신호가 끊겼어요. 로봇을 받치고 배터리 쪽을 확인하세요."
        if self.imu and self.imu.misses > 25:
            self.message = "기울기 센서 신호가 끊겼어요. 넘어져도 알아채지 못합니다."
        elif self.message.startswith("기울기 센서"):
            self.message = ""
        self.remote.publish(state=self.motion.state, message=self.message, heading=round(yaw, 1),
                            tilt=round(self.imu.tilt(), 1) if self.imu else None)

    def _watch_fall(self):
        if not self.imu or not self.powered:
            return
        if self.imu.level is None:
            self.stood = self.stood + DT if self.motion.state == "stand" else 0.0
            if self.stood > 0.5 and not self.imu.misses:       # 일어서서 0.5초 뒤의 기울기를 0도로 삼습니다.
                self.imu.set_level()
            return
        self.fallen = self.fallen + DT if self.imu.tilt() > FALL_DEG else 0.0
        if self.fallen > FALL_S:
            self.motion.power_off()
            self.fallen = 0.0
            self.message = "넘어져서 힘을 풀었어요. 바로 세운 뒤 일어서기를 누르세요."

    def run(self, stop):
        due = time.monotonic()
        while not stop.is_set():
            self.tick()
            due = max(due + DT, time.monotonic() - DT)
            time.sleep(max(0.0, due - time.monotonic()))
        self._shut_down()

    def _shut_down(self):
        """프로그램을 끌 때 엎드린 뒤 힘을 풉니다."""
        if not self.powered:
            return
        say("엎드린 뒤 끕니다. 급하면 Ctrl+C를 한 번 더 누르세요.")
        end = time.monotonic() + 15
        while self.motion.state != "off" and time.monotonic() < end:
            if self.motion.state == "frozen":
                self.motion.stand_up()
            self.motion.lie()
            angles = self.motion.step()
            if angles:
                self.output.write(angles)
            time.sleep(DT)


def addresses(port):
    found = [f"http://{socket.gethostname()}.local:{port}"]
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            found.append(f"http://{s.getsockname()[0]}:{port}")
    except OSError:
        pass
    return found


def main():
    p = argparse.ArgumentParser(description="웹으로 로봇 조종")
    p.add_argument("--fake", action="store_true", help="로봇 없이 화면만 시험")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--rotate", type=int, choices=(0, 180), default=180, help="카메라 화면이 뒤집혀 보이면 180")
    args = p.parse_args()

    Handler.remote = remote = Remote()
    Handler.camera = camera = Camera(camera_command(640, 360, 15, args.rotate))
    try:
        server = Server(("", args.port), Handler)
    except OSError:
        raise SystemExit(f"{args.port}번 포트를 이미 쓰고 있습니다. 조종 프로그램이 이미 켜져 있습니다.\n"
                         "자동 실행을 멈추려면: sudo systemctl stop spotmicro\n"
                         "직접 켠 것을 끄려면: pkill -f tools/remote.py")

    stop = threading.Event()

    def on_signal(*_):
        if stop.is_set():
            raise KeyboardInterrupt
        stop.set()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, signal.SIG_IGN)           # 핫스팟이 끊겨도 로봇이 주저앉지 않게 합니다.

    bus, output = None, None
    try:
        if args.fake:
            output, imu = FakeOutput(), None
        else:
            from smbus2 import SMBus
            say("센서를 준비합니다. 로봇을 가만히 두세요.")
            bus = SMBus(1)
            imu = make_imu(bus)
            imu.reset()
            output = ServoOutput()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        say("아이폰 사파리에서 여세요 (안 열리면 두 번째 주소):")
        for url in addresses(args.port):
            say("  " + url)
        say("끄려면 Ctrl+C")
        Controller(remote, output, imu).run(stop)
    except KeyboardInterrupt:
        pass
    finally:
        if output:
            output.release()
            output.close()
        if bus:
            bus.close()
        camera.close()
        server.server_close()
    say("껐습니다.")


if __name__ == "__main__":
    main()
