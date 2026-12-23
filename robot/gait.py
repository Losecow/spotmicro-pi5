"""
robot/gait.py

트롯(trot) 걸음으로 네 발끝의 위치를 시간에 따라 만들어 내는 모듈입니다.

트롯은 대각선 다리 두 개가 짝을 지어 함께 움직이는 걸음입니다.
  짝 A: 앞 왼쪽(FL) + 뒤 오른쪽(RR)
  짝 B: 앞 오른쪽(FR) + 뒤 왼쪽(RL)
한 짝이 바닥을 밀며 뒤로 가는 동안(지지), 다른 짝은 발을 들어 앞으로 옮깁니다(스윙).
반 주기마다 두 짝이 역할을 바꿉니다.

발 하나의 한 주기
  0.0 ~ 0.5 지지: 발이 바닥에 붙은 채 앞(+S/2)에서 뒤(-S/2)로 일정한 속도로 움직입니다.
                  몸통 입장에서 발이 뒤로 가니, 로봇은 앞으로 나아갑니다.
  0.5 ~ 1.0 스윙: 발을 들어(최고 높이 H) 뒤에서 앞으로 옮깁니다.

이 계산은 3D 조립 뷰어의 '걷기 (트롯)' 동작과 같습니다.

사용 예:
    from robot.gait import TrotGait

    gait = TrotGait()
    angles = gait.servo_angles(t=0.25)   # 0.25초 때 서보 12개 각도(°)
"""

from math import pi, sin

from robot.kinematics import pose_to_servos, stand_feet

# 대각선 짝: 짝 A는 위상 0, 짝 B는 반 주기(0.5) 늦게 움직입니다.
PHASE_OFFSET = {"FL": 0.0, "RR": 0.0, "FR": 0.5, "RL": 0.5}


def ease(s):
    """0→1로 갈 때 처음과 끝을 부드럽게 만드는 곡선입니다. 발이 뚝 멈추지 않게 합니다."""
    return 4 * s ** 3 if s < 0.5 else 1 - (-2 * s + 2) ** 3 / 2


class TrotGait:
    def __init__(self, step_length=50.0, step_height=28.0, period=0.6, side_step=0.0, height=180.0):
        """
        step_length: 한 걸음에 발이 앞뒤로 움직이는 거리 (mm). 음수면 뒤로 걷습니다.
        step_height: 스윙할 때 발을 드는 높이 (mm)
        period:      한 주기 시간 (초). 반 주기마다 한 걸음입니다.
        side_step:   옆으로 걷는 거리 (mm). +면 왼쪽으로 갑니다.
        height:      몸통 중심 높이 (mm)
        """
        self.step_length = step_length
        self.step_height = step_height
        self.period = period
        self.side_step = side_step
        self.home = stand_feet(height)  # 서기 자세의 발끝 위치가 걸음의 중심입니다.

    @property
    def speed(self):
        """앞으로 가는 속도 (mm/s). 반 주기 동안 step_length만큼 갑니다."""
        return self.step_length / (self.period / 2)

    def foot(self, leg, t):
        """t초일 때 다리 하나의 발끝 위치 (몸통 기준, mm)를 돌려줍니다."""
        hx, hy, hz = self.home[leg]
        phase = (t / self.period + PHASE_OFFSET[leg]) % 1.0
        sx, sy = self.step_length, self.side_step

        if phase < 0.5:
            # 지지: 앞에서 뒤로 일정한 속도
            s = phase / 0.5
            k = 0.5 - s                   # +0.5 → -0.5
            lift = 0.0
        else:
            # 스윙: 뒤에서 앞으로, 발을 들어서
            s = (phase - 0.5) / 0.5
            k = -0.5 + ease(s)            # -0.5 → +0.5
            lift = self.step_height * sin(pi * s)
        return (hx + sx * k, hy + sy * k, hz + lift)

    def feet(self, t):
        """t초일 때 네 발끝의 위치를 돌려줍니다."""
        return {leg: self.foot(leg, t) for leg in self.home}

    def servo_angles(self, t):
        """t초일 때 서보 12개의 각도(°)를 돌려줍니다. ServoController.set_angle()에 그대로 넣습니다."""
        return pose_to_servos(self.feet(t))


if __name__ == "__main__":
    # 직접 실행하면 한 주기 동안의 서보 각도를 표로 보여줍니다.
    #   python3 -m robot.gait   (저장소 폴더에서)
    gait = TrotGait()
    names = list(gait.servo_angles(0))
    steps = 12

    print(f"트롯 걸음: 걸음 {gait.step_length:.0f} mm, 발 높이 {gait.step_height:.0f} mm, "
          f"주기 {gait.period} 초, 속도 {gait.speed / 10:.1f} cm/s\n")
    print("시간(s) " + " ".join(f"{n[:2]}{n[3]:>1}" for n in names))  # 예: FLs FLu FLl
    peak = {n: 0.0 for n in names}
    for i in range(steps):
        t = gait.period * i / steps
        a = gait.servo_angles(t)
        for n in names:
            peak[n] = max(peak[n], abs(a[n]))
        print(f"{t:6.2f}  " + " ".join(f"{a[n]:+4.0f}" for n in names))

    worst = max(peak.values())
    print(f"\n가장 크게 움직이는 서보: {max(peak, key=peak.get)} {worst:.1f}°")
    print("서보 범위(±60°) 안입니다." if worst < 60 else "주의: 서보 범위(±60°)를 넘습니다!")
