"""
robot/motion.py

걷기, 제자리 돌기, 멈추기, 일어서기, 앉기, 기울이기를 이어서 하는 동작 모듈입니다.

이 모듈은 하드웨어를 쓰지 않습니다. 0.02초마다 step()을 부르면 서보 12개의 각도를 돌려주고,
서보에 보내는 일은 tools/remote.py가 맡습니다.

걸음 방식은 mike4192/spotMicro (MIT License, Copyright (c) 2020 mike4192)의 8단계 걸음을
이 로봇에 맞게 고친 것입니다. https://github.com/mike4192/spotMicro

넘어지지 않게 하는 방법
  1. 발을 들기 전에, 남은 세 발이 만드는 삼각형 안으로 몸통을 옮깁니다. (_body_goal)
  2. 발이 제자리에서 너무 멀어질 것 같으면 속도를 줄입니다. (_allowed_scale)
"""

from math import cos, hypot, pi, radians, sin

from robot.kinematics import FOOT_R, pose_to_servos, stand_feet

DT = 0.02              # 한 번 계산하는 간격 (초)
SWING_S = 0.45         # 발 하나를 옮기는 시간
SHIFT_S = 0.70         # 몸통을 옮기는 시간
SETTLE_S = 0.70        # 멈출 때 몸통을 가운데로 옮기는 시간
LIFT = 45.0            # 발 드는 높이 (mm)
FRONT_OFFSET = 15.0    # 앞발을 앞에 두는 거리
SHIFT_X = 35.0         # 뒷발을 들 때 몸통을 앞으로 옮기는 거리
SHIFT_Y = 25.0         # 몸통을 옆으로 옮기는 거리
MAX_OFFSET = 42.0      # 발이 제자리에서 벗어나도 되는 거리
MARGIN = 22.0          # 무게중심과 삼각형 변 사이에 두려는 거리
SAFE = 15.0            # 이보다 좁으면 그 발은 들지 않습니다.
MAX_BODY_X, MAX_BODY_Y = 72.0, 40.0   # 걷는 동안 몸통을 옮길 수 있는 한계
COG_X = (0.0, -30.0)   # 무게중심의 앞뒤 위치. 정확히 모르므로 양 끝을 모두 확인합니다.

HEIGHT = 185.0         # 서 있을 때 몸통 높이
LIE_HEIGHT = 118.0     # 엎드릴 때. 더 낮추면 오른쪽 뒤 정강이 서보가 한계를 넘습니다.
SIT = {"height": 160.0, "pitch": -20.0, "body": (-5.0, 0.0)}
SIT_LIMIT_S = 15.0     # 이 시간이 지나면 다시 일어섭니다. 서보가 뜨거워지는 것을 막습니다.

LEAN_ROLL, LEAN_PITCH = 12.0, 9.0     # 기울이기의 한계 (도)
LEAN_X, LEAN_Y = 25.0, 25.0           # 몸 옮기기의 한계 (mm)
LEAN_SPEED = 25.0                     # 기울이는 속도 (도/s)
MOVE_SPEED = 50.0                     # 몸을 옮기는 속도 (mm/s)

FORWARD_SPEED = 15.0   # 걷는 속도 (mm/s)
TURN_SPEED = 8.0       # 제자리에서 도는 속도 (도/s)

LEGS = ("FL", "FR", "RL", "RR")
ORDER = ("RR", "FR", "RL", "FL")      # 발을 드는 순서


def clamp(v, limit):
    return max(-limit, min(limit, v))


def rotate(x, y, deg):
    a = radians(deg)
    return x * cos(a) - y * sin(a), x * sin(a) + y * cos(a)


def ease(s):
    return (1 - cos(pi * min(1.0, max(0.0, s)))) / 2


def approach(now, goal, step):
    return now + clamp(goal - now, step)


def triangle_margin(points, x, y):
    """점 (x, y)에서 삼각형의 가장 가까운 변까지의 거리. 밖이면 음수입니다."""
    (ax, ay), (bx, by), (cx, cy) = points
    if (bx - ax) * (cy - ay) - (by - ay) * (cx - ax) < 0:
        (bx, by), (cx, cy) = (cx, cy), (bx, by)
    sides = ((ax, ay, bx, by), (bx, by, cx, cy), (cx, cy, ax, ay))
    return min(((x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)) / hypot(x2 - x1, y2 - y1)
               for x1, y1, x2, y2 in sides)


def incenter(points):
    a, b, c = points
    la, lb, lc = hypot(b[0] - c[0], b[1] - c[1]), hypot(a[0] - c[0], a[1] - c[1]), hypot(a[0] - b[0], a[1] - b[1])
    return tuple((la * a[i] + lb * b[i] + lc * c[i]) / (la + lb + lc) for i in (0, 1))


class Motion:
    """로봇의 자세와 상태를 가지고 있는 클래스입니다.

    state
      off     힘이 풀려 있음        glide   자세를 바꾸는 중
      stand   서 있음 (기울이기 가능)  walk    걷거나 도는 중
      settle  멈추는 중             gather  발을 제자리로 모으는 중
      sit     앉아 있음             frozen  비상 정지
    """

    def __init__(self):
        self.home = {leg: (x + (FRONT_OFFSET if leg[0] == "F" else 0.0), y)
                     for leg, (x, y, _) in stand_feet().items()}
        self.state = "off"
        self.feet = {leg: [x, y, 0.0] for leg, (x, y) in self.home.items()}   # x, y, 바닥에서 든 높이
        self.body = [0.0, 0.0]
        self.height, self.roll, self.pitch = LIE_HEIGHT, 0.0, 0.0
        self.v = self.w = 0.0          # 지금 실제로 쓰는 속도
        self._after = None             # 발을 모은 뒤 할 동작
        self._timer = 0.0
        self._last_good = None

    # ---------- 바깥에서 부르는 동작 ----------

    def rise(self):
        """엎드린 자세에서 천천히 일어섭니다."""
        if self.state == "off":
            self.__init__()
            self._glide(2.5, "stand", height=HEIGHT)
            return True
        return False

    def sit(self):
        if self.state == "stand":
            self._gather_then(self._start_sit)
            return True
        return False

    def lie(self):
        """엎드린 뒤 off 상태가 됩니다."""
        if self.state == "sit":
            self.stand_up()
            self._after = lambda: self._gather_then(self._start_lie)
            return True
        if self.state == "stand":
            self._gather_then(self._start_lie)
            return True
        return False

    def stand_up(self):
        """앉은 자세나 비상 정지에서 다시 섭니다."""
        if self.state in ("sit", "frozen"):
            self.v = self.w = 0.0
            self._after = None
            self._glide(1.5, "stand", height=HEIGHT, body=(0.0, 0.0), roll=0.0, pitch=0.0)
            return True
        return False

    def freeze(self):
        """비상 정지. 지금 자세 그대로 힘을 주고 있습니다."""
        if self.state not in ("off", "frozen"):
            self.state = "frozen"
            self._after = None
            return True
        return False

    def power_off(self):
        self.state = "off"

    # ---------- 0.02초마다 부르는 함수 ----------

    def step(self, v=0.0, w=0.0, lean=(0.0, 0.0), move=(0.0, 0.0)):
        """다음 자세를 계산해 서보 각도를 돌려줍니다. 힘이 풀린 상태면 None입니다.

        v: 앞으로 가는 속도 (mm/s, 뒤로는 음수)      w: 도는 속도 (도/s, 왼쪽이 +)
        lean: 기울이기 (앞 +, 오른쪽 +), 각각 -1~1    move: 몸 옮기기 (앞 +, 오른쪽 +), 각각 -1~1
        """
        if self.state == "off":
            return None
        if self.state == "glide":
            self._step_glide()
        elif self.state == "stand":
            self._step_stand(v, w, lean, move)
        elif self.state == "walk":
            self._step_walk(v, w)
        elif self.state == "settle":
            self._step_settle()
        elif self.state == "gather":
            self._step_walk(0.0, 0.0)
        elif self.state == "sit":
            self._timer -= DT
            if self._timer <= 0 or v or w:
                self.stand_up()
        try:
            self._last_good = self._servos()
        except ValueError:                      # 발이 닿지 않는 자세면 직전 자세로 버팁니다.
            self.state = "frozen"
        return self._last_good

    def _servos(self):
        bx, by = self.body
        feet = {leg: (x - bx, y - by, FOOT_R - self.height + up) for leg, (x, y, up) in self.feet.items()}
        return pose_to_servos(feet, radians(self.roll), radians(self.pitch))

    # ---------- 자세 바꾸기 ----------

    def _glide(self, seconds, then, **goal):
        """발은 바닥에 둔 채 몸통을 goal 자세로 천천히 옮깁니다. 들린 발은 그 자리에 내립니다."""
        self._from = {"height": self.height, "body": tuple(self.body), "roll": self.roll, "pitch": self.pitch,
                      "up": {leg: f[2] for leg, f in self.feet.items()}}
        self._goal = goal
        self._then = then
        self._t, self._seconds = 0.0, seconds
        self.state = "glide"

    def _step_glide(self):
        self._t += DT
        s = ease(self._t / self._seconds)
        for key in ("height", "roll", "pitch"):
            if key in self._goal:
                setattr(self, key, self._from[key] + (self._goal[key] - self._from[key]) * s)
        if "body" in self._goal:
            self.body = [a + (b - a) * s for a, b in zip(self._from["body"], self._goal["body"])]
        for leg, foot in self.feet.items():     # 들린 발을 먼저 내려놓습니다.
            foot[2] = self._from["up"][leg] * (1 - ease(self._t / 0.3))
        if self._t >= self._seconds:
            self.state = self._then
            if self.state == "sit":
                self._timer = SIT_LIMIT_S
            elif self.state == "stand":
                self._run_after()

    def _start_sit(self):
        self._glide(1.5, "sit", **SIT)

    def _start_lie(self):
        self._glide(2.0, "off", height=LIE_HEIGHT, body=(0.0, 0.0), roll=0.0, pitch=0.0)

    def _step_stand(self, v, w, lean, move):
        walking = bool(v or w)
        if any(lean) and self._scattered(12.0) and not walking:
            self._gather_then(None)
            return
        if walking:
            lean = move = (0.0, 0.0)
        self.pitch = approach(self.pitch, clamp(lean[0], 1) * LEAN_PITCH, LEAN_SPEED * DT)
        self.roll = approach(self.roll, clamp(lean[1], 1) * LEAN_ROLL, LEAN_SPEED * DT)
        self.body[0] = approach(self.body[0], clamp(move[0], 1) * LEAN_X, MOVE_SPEED * DT)
        self.body[1] = approach(self.body[1], -clamp(move[1], 1) * LEAN_Y, MOVE_SPEED * DT)
        if walking and abs(self.pitch) + abs(self.roll) < 0.5:
            self._start_walk(v, w)

    # ---------- 걷기 ----------

    def _start_walk(self, v, w):
        self.pitch = self.roll = 0.0
        self.v = self.w = 0.0
        self._scale = 1.0
        self._plan = list(ORDER)
        self._loop = True
        self.state = "walk"
        self._begin_shift(0, v, w)

    def _begin_shift(self, index, v=0.0, w=0.0):
        plan, size = self._plan, len(self._plan)
        turns = [i % size for i in range(index, index + size if self._loop else size)]
        goals = [(i, *self._body_goal(plan[i], v * self._scale, w * self._scale)) for i in turns]
        # 차례인 발을 들면 불안할 때는, 순서를 바꿔 안전한 발부터 듭니다.
        pick, _, self._body_to = next((g for g in goals if g[1] >= SAFE), max(goals, key=lambda g: g[1]))
        if not self._loop:
            plan[index], plan[pick] = plan[pick], plan[index]
            pick = index
        self._index, self._leg = pick, plan[pick]
        self._part, self._n = "shift", 0
        self._body_from = tuple(self.body)

    def _ticks(self):
        return round((SHIFT_S if self._part == "shift" else SWING_S) / DT)

    def _time_to_lift(self, leg):
        """이 발을 다시 들 때까지 남은 시간 (초)"""
        ahead = (self._plan.index(leg) - self._index) % len(self._plan)
        t = ahead * (SHIFT_S + SWING_S) - self._n * DT
        return t + SHIFT_S if self._part == "shift" else t

    def _carry(self, x, y, v, w, seconds):
        """몸통이 v, w로 움직이는 동안 바닥에 붙은 발이 몸통에서 보면 어디로 가는지 구합니다."""
        n = max(1, round(seconds / 0.2))
        dt = seconds / n
        for _ in range(n):
            x, y = rotate(x, y, -w * dt)
            x -= v * dt
        return x, y

    def _off(self, leg, x, y):
        return hypot(x - self.home[leg][0], y - self.home[leg][1])

    def _allowed_scale(self, v, w):
        """발이 MAX_OFFSET보다 멀어지지 않는 속도 비율(0~1)을 찾습니다."""
        for scale in (1.0, 0.75, 0.5, 0.25):
            for leg, (x, y, up) in self.feet.items():
                if up > 0 or (self._part == "swing" and leg == self._leg):
                    continue
                now = self._off(leg, x, y)
                then = self._off(leg, *self._carry(x, y, v * scale, w * scale, self._time_to_lift(leg)))
                if then > MAX_OFFSET and then > now + 0.5:
                    break
            else:
                return scale
        return 0.0

    def _landing(self, leg, v, w):
        """발을 디딜 곳. 딛는 동안 제자리를 가운데로 지나가게 반만큼 앞에 딛습니다."""
        half = (len(ORDER) * (SHIFT_S + SWING_S) - SWING_S) / 2
        hx, hy = self.home[leg]
        x, y = rotate(hx, hy, w * half)
        x += v * half
        far = self._off(leg, x, y)
        if far > MAX_OFFSET - 4:                      # 너무 멀면 제자리 쪽으로 당깁니다.
            k = (MAX_OFFSET - 4) / far
            x, y = hx + (x - hx) * k, hy + (y - hy) * k
        return x, y

    def _body_goal(self, leg, v, w):
        """leg를 들기 전에 몸통이 있어야 할 곳. 발을 들 때와 내릴 때의 삼각형을 모두 확인합니다."""
        stance = [self.feet[o][:2] for o in LEGS if o != leg]
        lifted = [self._carry(*p, v, w, SHIFT_S) for p in stance]
        landed = [self._carry(*p, v, w, SHIFT_S + SWING_S) for p in stance]
        points = [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2) for a, b in zip(lifted, landed)]
        base = (SHIFT_X if leg[0] == "R" else 0.0, SHIFT_Y if leg[1] == "R" else -SHIFT_Y)
        cx, cy = incenter(points)
        safe = (cx - sum(COG_X) / 2, cy)
        best = None
        for i in range(11):
            k = i / 10
            goal = [base[j] + (safe[j] - base[j]) * k for j in (0, 1)]
            goal = [clamp(goal[0], MAX_BODY_X), clamp(goal[1], MAX_BODY_Y)]
            m = min(triangle_margin(tri, goal[0] + c, goal[1]) for c in COG_X for tri in (lifted, landed))
            if best is None or m > best[0]:
                best = (m, goal)
            if m >= MARGIN:
                break
        return best

    def _step_walk(self, v, w):
        stopping = not (v or w)
        if self._part == "shift":
            if stopping and self._loop:
                self._begin_settle()
                return
            scale = 0.0 if stopping else self._allowed_scale(v, w)
            self._scale = min(scale, self._scale + 0.05)
            self.v = approach(self.v, v * self._scale, 60.0 * DT)
            self.w = approach(self.w, w * self._scale, 30.0 * DT)
        # 발을 든 동안에는 속도와 디딜 곳을 바꾸지 않습니다. 0.45초뿐이고, 바꾸면 다리가 튑니다.

        self._n += 1
        ticks = self._ticks()
        for leg, foot in self.feet.items():
            if self._part == "swing" and leg == self._leg:
                continue
            foot[0], foot[1] = rotate(foot[0], foot[1], -self.w * DT)
            foot[0] -= self.v * DT
        if self._part == "shift":
            s = ease(self._n / ticks)
            self.body = [a + (b - a) * s for a, b in zip(self._body_from, self._body_to)]
        else:
            foot = self.feet[self._leg]
            tx, ty = self._target
            left = ticks - self._n + 1
            foot[0] += (tx - foot[0]) / left
            foot[1] += (ty - foot[1]) / left
            foot[2] = LIFT * sin(pi * self._n / ticks)
        if self._n < ticks:
            return
        if self._part == "shift":
            self._part, self._n = "swing", 0
            self._target = self._landing(self._leg, v, w)
            return
        self.feet[self._leg][2] = 0.0
        if self._loop:
            if stopping:
                self._begin_settle()
            else:
                self._begin_shift(self._index + 1, v, w)
        elif self._index + 1 < len(self._plan):
            self._begin_shift(self._index + 1)
        else:
            self._begin_settle()

    def _begin_settle(self):
        """몸통을 가운데로 옮기며 멈춥니다. 발은 있던 곳에 둡니다."""
        self.v = self.w = 0.0
        self._body_from, self._n = tuple(self.body), 0
        cx = sum(f[0] - self.home[leg][0] for leg, f in self.feet.items()) / 4
        cy = sum(f[1] - self.home[leg][1] for leg, f in self.feet.items()) / 4
        for foot in self.feet.values():               # 네 발의 가운데를 새 기준으로 삼습니다.
            foot[0] -= cx
            foot[1] -= cy
        self._body_from = (self._body_from[0] - cx, self._body_from[1] - cy)
        self.body = list(self._body_from)
        self.state = "settle"

    def _step_settle(self):
        self._n += 1
        s = ease(self._n * DT / SETTLE_S)
        self.body = [a * (1 - s) for a in self._body_from]
        if self._n * DT >= SETTLE_S:
            self.body = [0.0, 0.0]
            self.state = "stand"
            self._run_after()

    def _run_after(self):
        after, self._after = self._after, None
        if after:
            after()

    # ---------- 발 모으기 ----------

    def _scattered(self, limit):
        return max(self._off(leg, f[0], f[1]) for leg, f in self.feet.items()) > limit

    def _gather_then(self, after):
        """발이 흩어져 있으면 하나씩 제자리로 옮긴 뒤 after를 합니다."""
        self._after = after
        if self._scattered(6.0):
            self._plan = [leg for leg in ORDER if self._off(leg, *self.feet[leg][:2]) > 6.0]
            self._loop = False
            self._scale = self.v = self.w = 0.0
            self.state = "gather"
            self._begin_shift(0)
        else:
            self._run_after()
