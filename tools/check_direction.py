"""서보가 도는 방향을 하나씩 확인하고 config/servo_calibration.json에 저장합니다."""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from robot.servo import ServoController  # noqa: E402

LEG = {"FL": "앞 왼쪽", "FR": "앞 오른쪽", "RL": "뒤 왼쪽", "RR": "뒤 오른쪽"}
JOINT = {"shoulder": "어깨", "upper": "허벅지", "lower": "무릎"}
GOAL = {"shoulder": "로봇의 왼쪽", "upper": "앞(머리 쪽)", "lower": "앞(머리 쪽)"}
TEST_DEG = 12


def swing(servos, name):
    """0도에서 TEST_DEG도까지 천천히 갔다가 돌아옵니다."""
    path = list(range(0, TEST_DEG + 1)) + [TEST_DEG] * 25 + list(range(TEST_DEG, -1, -1))
    for deg in path:
        servos.set_angle(name, deg)
        time.sleep(0.03)


def main():
    servos = ServoController()
    names = sorted(servos.servos, key=lambda n: servos.servos[n]["index"])
    try:
        input("다리를 띄우고 손을 뺐으면 엔터: ")
        for name in names:
            servos.set_angle(name, 0)
            time.sleep(0.4)
        for name in names:
            leg, joint = name.split("_")
            s = servos.servos[name]
            while True:
                print(f"\n[{s['index']}번] {LEG[leg]} {JOINT[joint]}")
                swing(servos, name)
                a = input(f"  발끝이 {GOAL[joint]}으로 갔다가 돌아왔나요? (y/n, r=다시, q=중단) ").strip().lower()
                if a == "y":
                    break
                if a == "n":
                    s["direction"] *= -1
                    print("  방향을 뒤집었습니다. 다시 움직여 볼게요.")
                if a == "q":
                    raise KeyboardInterrupt
        servos.save()
        print("\n저장했습니다.")
        for name in names:
            s = servos.servos[name]
            print(f"  {s['index']:2d} {name:12s} center={s['center_us']} direction={s['direction']:+d}")
    except KeyboardInterrupt:
        print("\n중단했습니다. 저장하지 않았습니다.")
    finally:
        servos.release_all()
        servos.close()


if __name__ == "__main__":
    main()
