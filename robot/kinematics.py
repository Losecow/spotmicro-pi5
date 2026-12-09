"""
robot/kinematics.py

다리 하나의 역기구학(IK)과 순기구학(FK)을 계산하는 모듈입니다.

  역기구학: 발끝을 어디에 둘지(x, y, z) 정하면 → 관절 각도 3개를 구합니다.
  순기구학: 관절 각도 3개를 정하면 → 발끝이 어디에 가는지 구합니다.

로봇을 걷게 할 때는 "발을 어디에 둘지"를 먼저 정하고, 역기구학으로
서보 각도를 구해 서보에 보냅니다. 순기구학은 역기구학 결과가 맞는지
거꾸로 검산할 때 씁니다.

좌표계 (단위 mm, 각도 라디안)
  x: 로봇 앞쪽이 +
  y: 로봇 왼쪽이 +
  z: 위쪽이 +

관절 3개 (다리마다 같음)
  q1 어깨(shoulder): 다리 전체를 옆으로 벌리는 관절. x축 기준 회전.
                     0이면 다리가 수직으로 내려옵니다.
  q2 허벅지(upper):  허벅지가 수직에서 앞으로 기운 각도. +이면 앞으로.
  q3 정강이(lower):  허벅지 대비 정강이 각도. 0이면 다리가 일자로 펴집니다.

치수는 3D 조립 뷰어(SpotMicro 원본 STL + 실제 서보 축 위치)에서 측정했습니다.

사용 예:
    from robot.kinematics import leg_ik, leg_fk, STAND_FOOT

    q = leg_ik(*STAND_FOOT["FL"], side="FL")   # 서기 자세의 관절 각도
    print(leg_fk(q, side="FL"))                # 다시 발끝 위치로 (검산)
"""

from math import acos, atan2, cos, degrees, hypot, sin, sqrt

# ---------------------------------------------------------------
# 1. 다리 치수 (mm)
# ---------------------------------------------------------------
L0 = 48.3    # 어깨 회전축에서 다리 평면까지 옆으로 떨어진 거리
H = 20.4     # 어깨 회전축에서 허벅지 회전축까지 아래로 떨어진 거리
L1 = 111.3   # 허벅지 길이 (허벅지 축 → 무릎 축)
L2 = 115.0   # 정강이 길이 (무릎 축 → 발끝 공 중심)
FOOT_R = 19  # 발끝 공 중심에서 바닥까지 높이

# 다리별 정보: 몸통 중심에서 어깨 회전축(다리 좌표 원점)까지의 위치와 좌우 방향
#   side = +1 왼쪽 다리, -1 오른쪽 다리
LEGS = {
    "FL": {"origin": (83.9, 39.7, 10.0), "side": +1},   # 앞 왼쪽
    "FR": {"origin": (83.9, -39.7, 10.0), "side": -1},  # 앞 오른쪽
    "RL": {"origin": (-102.1, 39.7, 10.0), "side": +1}, # 뒤 왼쪽
    "RR": {"origin": (-102.1, -39.7, 10.0), "side": -1},# 뒤 오른쪽
}


def _side(side):
    """'FL' 같은 다리 이름이나 +1/-1을 받아 좌우 부호를 돌려줍니다."""
    return LEGS[side]["side"] if isinstance(side, str) else side


# ---------------------------------------------------------------
# 2. 순기구학: 관절 각도 → 발끝 위치
# ---------------------------------------------------------------
def leg_fk(q, side):
    """관절 각도 (q1, q2, q3)로 발끝 위치 (x, y, z)를 구합니다. 다리 좌표 기준입니다."""
    q1, q2, q3 = q
    s = _side(side)
    # (1) 다리 평면 안에서 계산합니다. 어깨를 아직 돌리지 않은 상태입니다.
    knee_x = L1 * sin(q2)
    knee_z = -H - L1 * cos(q2)
    foot_x = knee_x + L2 * sin(q2 + q3)
    foot_z = knee_z - L2 * cos(q2 + q3)
    # (2) 다리 평면은 옆으로 L0만큼 떨어져 있습니다.
    y0, z0 = s * L0, foot_z
    # (3) 어깨 관절이 x축 기준으로 q1만큼 돌립니다.
    y = y0 * cos(q1) - z0 * sin(q1)
    z = y0 * sin(q1) + z0 * cos(q1)
    return (foot_x, y, z)


# ---------------------------------------------------------------
# 3. 역기구학: 발끝 위치 → 관절 각도
# ---------------------------------------------------------------
def leg_ik(x, y, z, side):
    """발끝 위치 (x, y, z)에 닿는 관절 각도 (q1, q2, q3)를 구합니다. 다리 좌표 기준입니다.

    닿을 수 없는 위치를 주면 ValueError를 냅니다.
    """
    s = _side(side)

    # (1) 어깨 q1: 앞에서 본 그림(y-z 평면)에서 풉니다.
    #     발끝은 어깨축에서 r만큼 떨어져 있고, 다리 평면은 옆으로 L0 떨어져 있습니다.
    r2 = y * y + z * z
    if r2 <= L0 * L0:
        raise ValueError("발끝이 어깨에 너무 가깝습니다.")
    z_leg = -sqrt(r2 - L0 * L0)               # 다리 평면 안에서 본 발끝 높이 (아래라서 -)
    q1 = atan2(z, y) - atan2(z_leg, s * L0)
    q1 = atan2(sin(q1), cos(q1))              # -180° ~ 180°로 정리

    # (2) 허벅지 q2, 정강이 q3: 옆에서 본 그림(x-z 평면)에서 삼각형으로 풉니다.
    dx = x                                    # 허벅지 축 → 발끝 (앞뒤)
    dz = z_leg + H                            # 허벅지 축 → 발끝 (위아래)
    d = hypot(dx, dz)                         # 허벅지 축에서 발끝까지 거리
    if d > L1 + L2 or d < abs(L1 - L2):
        raise ValueError(f"발끝이 닿지 않는 위치입니다 (거리 {d:.1f} mm).")

    # 코사인 법칙: 허벅지(L1), 정강이(L2), 거리(d)로 만든 삼각형
    knee = acos((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2))  # 무릎 안쪽 각
    alpha = acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d))  # 허벅지와 '축→발끝' 선 사이 각
    toward_foot = atan2(dx, -dz)              # 축에서 발끝 방향 (수직에서 앞으로 +)

    # SpotMicro는 무릎이 뒤로 꺾입니다. 그래서 허벅지는 발끝 방향보다 뒤로(-) 기웁니다.
    q2 = toward_foot - alpha
    q3 = acos(-1) - knee                      # 일자로 펴졌을 때 0, 무릎을 굽히면 +
    return (q1, q2, q3)


# ---------------------------------------------------------------
# 4. 몸통 기준 좌표 ↔ 다리 기준 좌표
# ---------------------------------------------------------------
def body_to_leg(point, leg, roll=0.0, pitch=0.0, yaw=0.0):
    """몸통 중심 기준 좌표를 그 다리의 좌표로 바꿉니다.

    roll, pitch, yaw는 몸통의 기울기(라디안)입니다. 발은 바닥에 그대로 두고
    몸통만 기울이고 싶을 때 씁니다.
    """
    px, py, pz = point
    # 몸통 회전의 역변환 (yaw → pitch → roll 순서로 되돌립니다)
    cy, sy_ = cos(-yaw), sin(-yaw)
    px, py = cy * px - sy_ * py, sy_ * px + cy * py
    cp, sp = cos(-pitch), sin(-pitch)
    px, pz = cp * px + sp * pz, -sp * px + cp * pz
    cr, sr = cos(-roll), sin(-roll)
    py, pz = cr * py - sr * pz, sr * py + cr * pz
    ox, oy, oz = LEGS[leg]["origin"]
    return (px - ox, py - oy, pz - oz)


# ---------------------------------------------------------------
# 5. 서기 자세와 서보 각도
# ---------------------------------------------------------------
STAND_HEIGHT = 180.0  # 서기 자세에서 몸통 중심의 높이 (바닥 기준, mm)


def stand_feet(height=STAND_HEIGHT):
    """서기 자세에서 네 발끝의 위치를 몸통 중심 기준으로 돌려줍니다.

    발은 어깨 바로 아래, 다리 평면 위에 둡니다.
    """
    feet = {}
    for leg, info in LEGS.items():
        ox, oy, oz = info["origin"]
        feet[leg] = (ox + 9.1, oy + info["side"] * L0, FOOT_R - height)
    return feet


STAND_FOOT = {leg: body_to_leg(p, leg) for leg, p in stand_feet().items()}
STAND_Q = {leg: leg_ik(*STAND_FOOT[leg], side=leg) for leg in LEGS}

JOINTS = ("shoulder", "upper", "lower")


def servo_degrees(leg, q):
    """관절 각도를 서보 각도(°)로 바꿉니다.

    서보는 서기 자세에서 중앙(1500µs, 0°)이 되도록 조립한다고 정했습니다.
    그래서 서보 각도 = 지금 관절 각도 - 서기 자세 관절 각도 입니다.
    서보가 반대로 도는지는 config/servo_calibration.json의 direction이 맡습니다.

    돌려주는 값: {"FL_shoulder": 0.0, "FL_upper": 12.3, ...}
    """
    return {f"{leg}_{j}": degrees(a - a0) for j, a, a0 in zip(JOINTS, q, STAND_Q[leg])}


def pose_to_servos(feet_body, roll=0.0, pitch=0.0, yaw=0.0):
    """네 발끝 위치(몸통 기준)와 몸통 기울기로 서보 12개의 각도(°)를 구합니다.

    결과를 ServoController.set_angle()에 그대로 넣으면 됩니다.
    """
    out = {}
    for leg, p in feet_body.items():
        q = leg_ik(*body_to_leg(p, leg, roll, pitch, yaw), side=leg)
        out.update(servo_degrees(leg, q))
    return out


if __name__ == "__main__":
    # 직접 실행하면 서기 자세 각도와 검산 결과를 보여줍니다.
    #   python robot/kinematics.py
    print("서기 자세 관절 각도 (기하학적 각도, °)")
    for leg in LEGS:
        print(f"  {leg}: " + ", ".join(f"{degrees(a):7.2f}" for a in STAND_Q[leg]))

    print("\n검산: 서기 자세에서 몸통을 낮추고 기울였을 때")
    feet = stand_feet()
    angles = pose_to_servos({k: (x, y, z + 20) for k, (x, y, z) in feet.items()}, roll=0.1, pitch=0.05)
    for name, deg in angles.items():
        print(f"  {name:12s} {deg:+6.1f}°")

    worst = 0.0
    for leg in LEGS:
        for dx in (-40, 0, 40):
            for dy in (-20, 0, 20):
                for dz in (-30, 0, 30):
                    x, y, z = STAND_FOOT[leg]
                    target = (x + dx, y + dy, z + dz)
                    got = leg_fk(leg_ik(*target, side=leg), side=leg)
                    worst = max(worst, max(abs(a - b) for a, b in zip(target, got)))
    print(f"\nIK → FK 왕복 오차 최대 {worst:.6f} mm")
