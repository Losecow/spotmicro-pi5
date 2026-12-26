"""서보 12개를 모두 서기 자세로 버틴 채, 하나씩 골라 중앙값을 미세 조정합니다."""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from robot.servo import ServoController  # noqa: E402

STEPS = {"+": 10, "-": -10, "++": 50, "--": -50}
HELP = "번호(0~11)=고르기, + -=0.5도, ++ --=3도, s=저장하고 끝, q=저장 안 하고 끝"


def main():
    servos = ServoController()
    names = sorted(servos.servos, key=lambda n: servos.servos[n]["index"])
    before = {n: servos.servos[n]["center_us"] for n in names}
    try:
        input("다리를 띄우고 손을 뺐으면 엔터: ")
        for name in names:
            servos.set_angle(name, 0)
            time.sleep(0.4)
        print(HELP)
        name = names[0]
        while True:
            now = servos.servos[name]["center_us"]
            cmd = input(f"[{servos.servos[name]['index']} {name}] {now}us > ").strip()
            if cmd.isdigit() and int(cmd) < len(names):
                name = names[int(cmd)]
            elif cmd in STEPS:
                servos.set_center(name, max(500, min(2500, now + STEPS[cmd])))
                servos.set_angle(name, 0)
            elif cmd == "s":
                servos.save()
                print("저장했습니다.")
                for n in names:
                    c = servos.servos[n]["center_us"]
                    if c != before[n]:
                        print(f"  {n:12s} {before[n]} -> {c}")
                break
            elif cmd == "q":
                print("저장하지 않았습니다.")
                break
            else:
                print(HELP)
        input("로봇을 받쳤으면 엔터 (힘이 풀립니다): ")
    except KeyboardInterrupt:
        print("\n중단했습니다.")
    finally:
        servos.release_all()
        servos.close()


if __name__ == "__main__":
    main()
