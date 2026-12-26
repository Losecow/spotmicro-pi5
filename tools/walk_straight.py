"""BNO055로 몸이 도는 각도를 재면서 똑바로 걷는 프로그램입니다.

    python tools/walk_straight.py --check       # 센서 방향 확인 (서보는 움직이지 않음)
    python tools/walk_straight.py --seconds 8   # 똑바로 걷기
"""
import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "tests")]
from smbus2 import SMBus  # noqa: E402
import imu_test as bno  # noqa: E402
from robot.gait import TrotGait  # noqa: E402

GYR_DATA = 0x14    # 자이로 x, y, z (각 2바이트, 1도/초 = 16)
RAMP_S = 2.0       # 걸음 폭을 키우는 시간 (초)
MAX_TRIM = 0.6     # 좌우 걸음 폭 보정의 한계


class YawSensor:
    """자이로 값을 중력 방향으로 투영해, 센서를 붙인 방향과 상관없이 몸이 도는 속도를 구합니다."""

    def __init__(self, bus):
        self.bus = bus
        self.addr = bno.find_sensor(bus)
        if self.addr is None:
            raise SystemExit("BNO055를 찾지 못했습니다. i2cdetect -y 1 로 28이 보이는지 확인하세요.")
        bno.init(bus, self.addr)
        time.sleep(0.5)
        self.yaw = 0.0
        self.bias = 0.0
        self.rate = 0.0
        self.misses = 0
        self.last = time.monotonic()

    def _raw_rate(self):
        d = self.bus.read_i2c_block_data(self.addr, GYR_DATA, 6)
        gyro = [bno.to_signed(d[i], d[i + 1]) / 16 for i in (0, 2, 4)]
        up = bno.read_gravity(self.bus, self.addr)
        size = sum(a * a for a in up) ** 0.5
        if not 5 < size < 15:
            raise OSError("중력 값이 이상합니다.")
        return sum(w * a for w, a in zip(gyro, up)) / size   # + 이면 왼쪽으로 도는 중

    def reset(self, seconds=1.0):
        """가만히 있을 때의 오차를 재고, 지금 방향을 0도로 정합니다."""
        values = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                values.append(self._raw_rate())
            except OSError:
                pass
            time.sleep(0.02)
        if len(values) < 5:
            raise SystemExit("BNO055 값을 읽지 못했습니다. tests/imu_test.py로 확인하세요.")
        self.bias = sum(values) / len(values)
        self.yaw = self.rate = 0.0
        self.misses = 0
        self.last = time.monotonic()

    def update(self):
        """몸이 돌아간 각도(도)를 돌려줍니다. 왼쪽이 +입니다."""
        try:
            self.rate = self._raw_rate() - self.bias
            self.misses = 0
        except OSError:
            self.misses += 1          # 한두 번 놓치면 직전 속도를 그대로 씁니다.
        now = time.monotonic()
        self.yaw += self.rate * (now - self.last)
        self.last = now
        return self.yaw


class SteerGait(TrotGait):
    """왼쪽과 오른쪽 다리의 걸음 폭을 다르게 해서 방향을 바꿉니다. trim이 +면 오른쪽으로 돕니다."""

    trim = 0.0

    def foot(self, leg, t):
        base = self.step_length
        self.step_length = base * (1 + self.trim if leg.endswith("L") else 1 - self.trim)
        try:
            return super().foot(leg, t)
        finally:
            self.step_length = base


def clamp(v, limit):
    return max(-limit, min(limit, v))


class SignalLost(SystemExit):
    """서보 보드에 명령이 전달되지 않을 때 프로그램을 끝냅니다."""


LOST_S = 0.5       # 이 시간 동안 한 보드가 계속 응답하지 않으면 신호가 끊긴 것으로 봅니다.
last_ok = {}


def send(servos, angles):
    for name, deg in angles.items():
        board = servos.servos[name]["board"]
        last_ok.setdefault(board, time.monotonic())
        try:
            servos.set_angle(name, deg)
            last_ok[board] = time.monotonic()
        except OSError as e:          # 한두 번 놓친 것은 다음 명령으로 넘어갑니다.
            lost = time.monotonic() - last_ok[board]
            if lost > LOST_S:
                raise SignalLost(f"\n서보 보드 {board} 신호가 {lost:.1f}초 동안 끊겼습니다 ({name}: {e}).\n"
                                 "로봇을 받치고 UBEC를 끈 뒤 i2cdetect -y 1 로 확인하세요.") from None


def stand(servos):
    last_ok.clear()
    for name in servos.servos:
        send(servos, {name: 0})
        time.sleep(0.1)


def check(sensor):
    input("로봇을 바닥에 가만히 두고 엔터: ")
    sensor.reset()
    print("손으로 로봇을 왼쪽으로 돌려 보세요. 각도가 +로 커지면 정상입니다. (Ctrl+C로 끝)")
    n = 0
    while True:
        yaw = sensor.update()
        n += 1
        if n % 10 == 0:
            print(f"\r돌아간 각도 {yaw:+7.1f}도   ", end="", flush=True)
        time.sleep(0.02)


def walk(sensor, servos, args):
    gait = SteerGait(step_length=0, step_height=0, period=args.period)
    stand(servos)
    input("바닥에 내려놓고 손을 뗀 뒤 엔터 (1초 동안 건드리지 마세요): ")
    sensor.reset()
    last_ok.clear()
    total = 0.0
    start = last = time.monotonic()
    next_print = 0.0
    while True:
        now = time.monotonic()
        t = now - start
        if t > args.seconds:
            break
        yaw = sensor.update()
        if sensor.misses > 25:
            print("BNO055 값이 끊겨서 멈춥니다.")
            break
        # 왼쪽(+)으로 돌아갔으면 trim을 +로 줘서 오른쪽으로 되돌립니다.
        total = clamp(total + args.ki * yaw * (now - last), MAX_TRIM)
        last = now
        gait.trim = clamp(args.kp * yaw + total, MAX_TRIM)
        ramp = min(1.0, t / RAMP_S)
        gait.step_length = args.step * ramp
        gait.step_height = args.lift * ramp
        # 뒤로 걸을 때는 보정 방향이 반대입니다.
        if args.step < 0:
            gait.trim = -gait.trim
        send(servos, gait.servo_angles(t))
        if t >= next_print:
            print(f"{t:4.1f}초  방향 {yaw:+6.1f}도  보정 {gait.trim:+.2f}")
            next_print += 0.5
        time.sleep(0.01)
    print(f"끝: 방향 {sensor.yaw:+.1f}도")
    last_ok.clear()
    send(servos, {name: 0 for name in servos.servos})
    input("로봇을 손으로 받쳤으면 엔터 (힘이 풀립니다): ")


def main():
    p = argparse.ArgumentParser(description="BNO055로 똑바로 걷기")
    p.add_argument("--check", action="store_true", help="센서 방향만 확인")
    p.add_argument("--step", type=float, default=35, help="걸음 폭 mm")
    p.add_argument("--lift", type=float, default=20, help="발 드는 높이 mm")
    p.add_argument("--period", type=float, default=0.6, help="한 주기 시간 초")
    p.add_argument("--seconds", type=float, default=8, help="걷는 시간 초")
    p.add_argument("--kp", type=float, default=0.02, help="1도 돌아갔을 때 보정 크기")
    p.add_argument("--ki", type=float, default=0.02, help="계속 휠 때 보정을 키우는 속도")
    args = p.parse_args()

    servos = None
    with SMBus(1) as bus:
        try:
            sensor = YawSensor(bus)
            if args.check:
                check(sensor)
            else:
                from robot.servo import ServoController
                servos = ServoController()
                input("로봇을 받침에 올리고 손을 뺐으면 엔터: ")
                walk(sensor, servos, args)
        except KeyboardInterrupt:
            print("\n멈춥니다.")
        finally:
            if servos:
                servos.release_all()
                servos.close()


if __name__ == "__main__":
    main()
