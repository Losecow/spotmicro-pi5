"""
tools/calibrate_servo.py

서보모터의 중앙값을 하나씩 맞추고 설정 파일에 저장하는 도구입니다.

서보모터는 같은 제품이라도 1500µs를 보냈을 때 멈추는 위치가 조금씩 다릅니다.
이 도구로 서보를 원하는 중앙 위치에 맞춘 뒤, 그때의 펄스 폭을
config/servo_calibration.json의 center_us에 저장합니다.

실행 방법 (저장소 폴더에서):
    source ~/robot/bin/activate
    python tools/calibrate_servo.py

조작 방법:
    +  /  -     10µs씩 조정합니다.
    ++ /  --    50µs씩 조정합니다.
    숫자        그 펄스 폭으로 바로 보냅니다. (예: 1480)
    s           지금 값을 중앙값으로 저장하고 다음 서보로 넘어갑니다.
    n           저장하지 않고 다음 서보로 넘어갑니다.
    q           종료합니다.

주의: 파이 5V로는 서보를 한 번에 1개만 연결해서 보정합니다.
"""

import sys
from pathlib import Path

# 저장소 폴더를 import 경로에 추가합니다. (robot 패키지를 불러오기 위해)
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from robot.servo import ServoController  # noqa: E402

STEPS = {"+": 10, "-": -10, "++": 50, "--": -50}


def choose_servos(servos):
    """보정할 서보를 고릅니다. 엔터만 누르면 전체를 차례로 진행합니다."""
    names = sorted(servos.servos, key=lambda n: servos.servos[n]["index"])
    print("보정할 수 있는 서보:")
    for name in names:
        s = servos.servos[name]
        print(f"  {s['index']:2d}. {name:12s} 보드 {s['board']} 채널 {s['channel']:2d}  중앙값 {s['center_us']}µs")
    answer = input("번호를 입력하세요 (여러 개는 쉼표, 전체는 엔터): ").strip()
    if not answer:
        return names
    return [servos.name_of(int(x)) for x in answer.split(",")]


def calibrate_one(servos, name):
    """서보 하나를 보정합니다. 저장했으면 True, 아니면 False를 돌려줍니다."""
    s = servos.servos[name]
    pulse = s["center_us"]
    print(f"\n[{s['index']}번 {name}] 보드 {s['board']} 채널 {s['channel']}에 서보를 연결하세요.")
    servos.set_pulse(name, pulse)

    while True:
        cmd = input(f"  현재 {pulse}µs > ").strip()
        if cmd in STEPS:
            pulse += STEPS[cmd]
        elif cmd.isdigit():
            pulse = int(cmd)
        elif cmd == "s":
            servos.set_center(name, pulse)
            servos.save()
            print(f"  {name} 중앙값을 {pulse}µs로 저장했습니다.")
            servos.release(name)
            return True
        elif cmd == "n":
            servos.release(name)
            return False
        elif cmd == "q":
            raise KeyboardInterrupt
        else:
            print("  +, -, ++, --, 숫자, s, n, q 중 하나를 입력하세요.")
            continue
        pulse = servos.set_pulse(name, pulse)  # 500~2500 범위로 제한된 값이 돌아옵니다.


def main():
    servos = ServoController()
    try:
        for name in choose_servos(servos):
            calibrate_one(servos, name)
        print("\n보정을 마쳤습니다.")
    except KeyboardInterrupt:
        print("\n보정을 중단합니다.")
    finally:
        servos.release_all()
        servos.close()


if __name__ == "__main__":
    main()
