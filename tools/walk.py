"""
tools/walk.py

트롯 걸음을 실제 서보로 실행하는 프로그램입니다.

  1. 서기 자세(서보 전부 0°)에서 시작합니다.
  2. 처음 2초 동안 걸음 폭을 0에서 목표 값까지 천천히 키웁니다. (갑자기 움직이지 않도록)
  3. Ctrl+C를 누르면 서기 자세로 돌아간 뒤 서보 힘을 풉니다.

실행 방법 (저장소 폴더에서):
    python3 tools/walk.py --dry-run          # 서보 없이 각도만 출력해 봅니다.
    python3 tools/walk.py --seconds 5        # 실제로 5초 걷습니다.
    python3 tools/walk.py --step -30         # 뒤로 걷습니다.

주의: 서보 12개를 함께 움직이므로 반드시 배터리와 UBEC 전원으로 실행합니다.
      파이 5V 핀으로는 서보 1개도 겨우 움직이므로 절대 이 프로그램을 실행하지 않습니다.
      처음에는 로봇을 받침대에 올려 다리가 허공에 뜬 상태로 시험합니다.
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robot.gait import TrotGait  # noqa: E402

RATE_HZ = 50      # 1초에 서보 명령을 보내는 횟수
RAMP_S = 2.0      # 걸음 폭을 키우는 시간 (초)


def main():
    p = argparse.ArgumentParser(description="SpotMicro 트롯 걸음")
    p.add_argument("--step", type=float, default=50, help="걸음 폭 mm (음수면 뒤로)")
    p.add_argument("--lift", type=float, default=28, help="발 드는 높이 mm")
    p.add_argument("--period", type=float, default=0.6, help="한 주기 시간 초")
    p.add_argument("--side", type=float, default=0, help="옆걸음 mm (+왼쪽)")
    p.add_argument("--seconds", type=float, default=10, help="걷는 시간 초")
    p.add_argument("--dry-run", action="store_true", help="서보 없이 각도만 출력")
    args = p.parse_args()

    gait = TrotGait(step_length=0, step_height=0, period=args.period)

    servos = None
    if not args.dry_run:
        from robot.servo import ServoController
        servos = ServoController()
        servos.center_all()   # 서기 자세
        time.sleep(1.0)

    start = time.monotonic()
    try:
        while True:
            t = time.monotonic() - start
            if t > args.seconds:
                break
            ramp = min(1.0, t / RAMP_S)
            gait.step_length = args.step * ramp
            gait.side_step = args.side * ramp
            gait.step_height = args.lift * ramp

            angles = gait.servo_angles(t)
            if servos:
                for name, deg in angles.items():
                    servos.set_angle(name, deg)
            elif int(t * RATE_HZ) % 10 == 0:   # 출력이 너무 많지 않게 0.2초마다
                print(f"{t:5.2f}s " + " ".join(f"{d:+4.0f}" for d in angles.values()))

            time.sleep(1 / RATE_HZ)
    except KeyboardInterrupt:
        print("\n멈춥니다.")
    finally:
        if servos:
            servos.center_all()   # 서기 자세로 돌아갑니다.
            time.sleep(0.5)
            servos.release_all()
            servos.close()


if __name__ == "__main__":
    main()
