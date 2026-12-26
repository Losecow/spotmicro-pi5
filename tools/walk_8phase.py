"""8단계 걸음: 한 번에 한 발만 들고, 발을 들기 전에 몸통을 반대쪽으로 옮깁니다.

mike4192/spotMicro (MIT License, Copyright (c) 2020 mike4192)의
spot_micro_walk.cpp 걸음 방식을 파이썬으로 옮기고 이 로봇에 맞게 고쳤습니다.
https://github.com/mike4192/spotMicro

    python tools/walk_8phase.py --air       # 받침 위에서 시험
    python tools/walk_8phase.py             # 바닥에서 걷기
"""
import argparse
import sys
import time
from math import cos, pi, radians, sin
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
from robot.kinematics import pose_to_servos, stand_feet  # noqa: E402
from walk_straight import YawSensor, clamp, last_ok, send, stand  # noqa: E402

DT = 0.02
MAX_YAW_RATE = 4.0      # 방향을 되돌리는 속도의 한계 (도/s). 크면 발을 몸 안쪽에 디뎌 넘어집니다.
# 단계마다 (드는 발, 몸통 앞뒤 위치, 몸통 좌우 위치). 드는 발이 없으면 몸통을 다음 위치로 옮깁니다.
PHASES = [
    (None, "front", "left"), ("RR", "front", "left"),
    (None, "back", "left"), ("FR", "back", "left"),
    (None, "front", "right"), ("RL", "front", "right"),
    (None, "back", "right"), ("FL", "back", "right"),
]


def rotate(x, y, deg):
    a = radians(deg)
    return x * cos(a) - y * sin(a), x * sin(a) + y * cos(a)


class EightPhaseGait:
    def __init__(self, args):
        self.a = args
        self.home = {leg: (x + (args.front_offset if leg[0] == "F" else 0.0), y,
                           z - (args.rear_up if leg[0] == "R" else 0.0))
                     for leg, (x, y, z) in stand_feet(args.height).items()}
        self.feet = {leg: list(p) for leg, p in self.home.items()}
        self.body = [0.0, 0.0]
        self.body_from = (0.0, 0.0)
        swing, shift = max(4, round(args.swing / DT)), max(4, round(args.shift_time / DT))
        self.lengths = [swing if leg else shift for leg, _, _ in PHASES]   # 단계마다 걸리는 횟수
        self.total = sum(self.lengths)
        self.stance_s = (self.total - swing) * DT   # 발이 바닥에 붙어 있는 시간
        self.phase = self.n = self.cycle = 0

    def step(self, speed, yaw_rate, last=False):
        """DT초만큼 진행합니다. speed는 mm/s, yaw_rate는 도/s (왼쪽이 +)입니다.

        last가 참이면 바퀴가 끝날 때 네 발이 제자리에 오도록 디딥니다."""
        leg_up, fore, side = PHASES[self.phase]
        n, ticks, stance_s = self.n, self.lengths[self.phase], self.stance_s
        left = ticks - n                            # 이 단계에서 남은 횟수
        if last:
            yaw_rate = 0.0                          # 마지막 바퀴는 방향을 고치지 않고 발만 모읍니다.
        # 디딘 발이 제자리를 지날 때까지의 시간. 평소에는 딛는 시간의 절반입니다.
        ahead_s = sum(self.lengths[self.phase + 1:]) * DT if last else stance_s / 2
        for leg, foot in self.feet.items():
            hx, hy, hz = self.home[leg]
            if leg == leg_up:                       # 다음에 디딜 곳으로 들어서 옮깁니다.
                tx, ty = rotate(hx, hy, yaw_rate * ahead_s)
                tx += speed * ahead_s
                foot[0] += (tx - foot[0]) / left
                foot[1] += (ty - foot[1]) / left
                foot[2] = hz + self.a.lift * sin(pi * (n + 1) / ticks)
            else:                                   # 바닥을 밀며 뒤로 갑니다.
                x, y = rotate(foot[0], foot[1], -yaw_rate * DT)
                foot[:] = [x - speed * DT, y, hz]
        if leg_up is None:
            # 마지막 바퀴는 발을 모으느라 뒤가 좁아져서 몸통을 15mm 더 앞으로 보냅니다.
            goal = (self.a.shift_front + (15 if last else 0) if fore == "front" else -self.a.shift_back,
                    self.a.shift_side if side == "left" else -self.a.shift_side)
            if n == 0:
                self.body_from = tuple(self.body)
            s = (1 - cos(pi * (n + 1) / ticks)) / 2     # 천천히 출발하고 천천히 멈춰야 발이 안 끌립니다.
            self.body = [a + (b - a) * s for a, b in zip(self.body_from, goal)]
        self.n += 1
        if self.n == ticks:
            self.n = 0
            self.phase = (self.phase + 1) % len(PHASES)
            self.cycle += self.phase == 0
        return self.pose()

    def pose(self):
        return {leg: (x - self.body[0], y - self.body[1], z) for leg, (x, y, z) in self.feet.items()}


def glide(servos, start, end, seconds, sensor=None):
    """네 발끝을 start에서 end까지 천천히 옮깁니다."""
    last_ok.clear()
    n = round(seconds / DT)
    for i in range(1, n + 1):
        s = (1 - cos(pi * i / n)) / 2
        send(servos, pose_to_servos({leg: tuple(a + (b - a) * s for a, b in zip(start[leg], end[leg]))
                                     for leg in start}))
        if sensor:
            sensor.update()
        time.sleep(DT)


def run(servos, sensor, args):
    gait = EightPhaseGait(args)
    stand(servos)
    if sensor:
        input("바닥에 내려놓고 손을 뗀 뒤 엔터 (손을 가까이 두세요): ")
    glide(servos, stand_feet(), gait.pose(), 1.0)
    if sensor:
        sensor.reset()
    last_ok.clear()
    shown = -1
    due = time.monotonic()
    while gait.cycle < args.cycles:
        yaw = sensor.update() if sensor else 0.0
        if sensor and (sensor.misses > 25 or abs(yaw) > 45):
            print(f"방향 {yaw:+.0f}도: 너무 돌았거나 센서가 끊겨서 멈춥니다.")
            break
        yaw_rate = clamp(-args.kp * yaw, MAX_YAW_RATE)
        send(servos, pose_to_servos(gait.step(args.speed, yaw_rate, last=gait.cycle == args.cycles - 1)))
        if gait.cycle != shown and gait.cycle < args.cycles:
            shown = gait.cycle
            print(f"{shown + 1}바퀴째  방향 {yaw:+6.1f}도")
        due = max(due + DT, time.monotonic() - DT)
        time.sleep(max(0.0, due - time.monotonic()))
    glide(servos, gait.pose(), dict(gait.feet), 1.0, sensor)    # 발은 그대로 두고 몸통만 가운데로 옮깁니다.
    if sensor:
        print(f"도착  방향 {sensor.yaw:+6.1f}도")
    input("로봇을 손으로 받쳤으면 엔터 (힘이 풀립니다): ")


def parser():
    p = argparse.ArgumentParser(description="8단계 걸음")
    p.add_argument("--air", action="store_true", help="받침 위에서 시험 (센서 안 씀)")
    p.add_argument("--cycles", type=int, default=3, help="걷는 바퀴 수 (한 바퀴에 네 발이 한 번씩)")
    p.add_argument("--speed", type=float, default=15, help="앞으로 가는 속도 mm/s (음수면 뒤로)")
    p.add_argument("--lift", type=float, default=45, help="발 드는 높이 mm")
    p.add_argument("--swing", type=float, default=0.45, help="발 하나를 옮기는 시간 초")
    p.add_argument("--shift-time", type=float, default=0.7, help="몸통을 옮기는 시간 초")
    p.add_argument("--height", type=float, default=185, help="몸통 높이 mm")
    p.add_argument("--rear-up", type=float, default=0, help="뒤가 주저앉는 만큼 뒷다리를 더 뻗는 길이 mm")
    p.add_argument("--front-offset", type=float, default=15, help="앞발을 앞에 두는 거리 mm")
    p.add_argument("--shift-front", type=float, default=35, help="뒷발을 들 때 몸통을 앞으로 옮기는 거리 mm")
    p.add_argument("--shift-back", type=float, default=0, help="앞발을 들 때 몸통을 뒤로 옮기는 거리 mm")
    p.add_argument("--shift-side", type=float, default=25, help="몸통을 옆으로 옮기는 거리 mm")
    p.add_argument("--kp", type=float, default=2.0, help="1도 돌아갔을 때 되돌리는 속도 도/s")
    return p


def main():
    args = parser().parse_args()
    from smbus2 import SMBus
    from robot.servo import ServoController
    servos = None
    with SMBus(1) as bus:
        try:
            sensor = None if args.air else YawSensor(bus)
            servos = ServoController()
            input("로봇을 받침에 올리고 손을 뺐으면 엔터: ")
            run(servos, sensor, args)
        except KeyboardInterrupt:
            print("\n멈춥니다.")
        finally:
            if servos:
                servos.release_all()
                servos.close()


if __name__ == "__main__":
    main()
