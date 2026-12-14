"""Draws docs/power_wiring.svg (run: python3 docs/make_power_wiring.py)."""

W, H = 1200, 760
FONT = "Apple SD Gothic Neo, Malgun Gothic, Noto Sans KR, sans-serif"
C = {"bat": "#d62828", "v6": "#f77f00", "v5": "#9d4edd", "v33": "#1d70b8", "i2c": "#2a9d8f",
     "gnd": "#222222", "sig": "#6c757d", "box": "#f6f7f9", "edge": "#9aa3ad"}

out = []


def box(x, y, w, h, title, sub="", fill=C["box"], edge=C["edge"]):
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" stroke="{edge}" stroke-width="1.5"/>')
    ty = y + (h / 2 - 8 if sub else h / 2 + 5)
    out.append(f'<text x="{x + w / 2}" y="{ty}" text-anchor="middle" font-size="16" font-weight="700">{title}</text>')
    if sub:
        for k, line in enumerate(sub.split("|")):
            out.append(f'<text x="{x + w / 2}" y="{ty + 20 + 16 * k}" text-anchor="middle" font-size="12.5" fill="#444">{line}</text>')


def wire(points, color, width=3, dash=None, label=None, lx=None, ly=None):
    d = "M " + " L ".join(f"{x} {y}" for x, y in points)
    da = f' stroke-dasharray="{dash}"' if dash else ""
    out.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" stroke-linejoin="round"{da}/>')
    if label:
        out.append(f'<text x="{lx}" y="{ly}" font-size="12" fill="{color}" font-weight="700">{label}</text>')


def dot(x, y, color):
    out.append(f'<circle cx="{x}" cy="{y}" r="4.5" fill="{color}"/>')


# ---------- boxes ----------
box(30, 300, 150, 90, "배터리", "2S LiPo 7.4V (만충 8.4V)|T 커넥터")
box(250, 270, 170, 150, "분배 기판", "만능기판 + 터미널블록|+ 1개 → 3갈래|GND 1개 → 3갈래|(GND는 여기서 한 점)")
box(500, 60, 170, 80, "UBEC 1", "10A · 점퍼 6V|서보 전원 (앞다리)")
box(500, 300, 170, 80, "UBEC 2", "10A · 점퍼 6V|서보 전원 (뒷다리)")
box(500, 540, 170, 80, "5V 레귤레이터", "Pololu D24V50F5|5V 5A · 파이 전원")
box(760, 50, 190, 100, "PCA9685 #1", "주소 0x40|V+ 단자 ← 6V|채널 0~5")
box(760, 290, 190, 100, "PCA9685 #2", "주소 0x41 (A0 납땜)|V+ 단자 ← 6V|채널 0~5")
box(760, 520, 190, 130, "라즈베리파이 5", "2·4번 핀 ← 5V|6번 핀 ← GND|1번 3.3V · 3번 SDA|5번 SCL · 9번 GND")
box(1010, 50, 172, 100, "앞다리 서보", "0 FL 어깨 · 1 FL 허벅지|2 FL 정강이 · 3 FR 어깨|4 FR 허벅지 · 5 FR 정강이")
box(1010, 290, 172, 100, "뒷다리 서보", "6 RL 어깨 · 7 RL 허벅지|8 RL 정강이 · 9 RR 어깨|10 RR 허벅지 · 11 RR 정강이")
box(1010, 560, 172, 70, "BNO055", "주소 0x28 · VIN ← 3.3V")

# ---------- battery → distribution ----------
wire([(180, 335), (250, 335)], C["bat"], 6, label="+", lx=208, ly=324)
wire([(180, 360), (250, 360)], C["gnd"], 6, label="GND", lx=198, ly=382)

# ---------- distribution → regulators (+ solid, GND thin black) ----------
for yb in (90, 330, 570):
    wire([(420, 300 if yb < 300 else (330 if yb == 330 else 390)), (460, 300 if yb < 300 else (330 if yb == 330 else 390)), (460, yb), (500, yb)], C["bat"], 3.5)
    wire([(420, 312 if yb < 300 else (350 if yb == 330 else 402)), (448, 312 if yb < 300 else (350 if yb == 330 else 402)), (448, yb + 22), (500, yb + 22)], C["gnd"], 2.5)
out.append(f'<text x="428" y="255" font-size="12" fill="{C["bat"]}" font-weight="700">7.4V</text>')

# ---------- regulators → loads ----------
wire([(670, 90), (760, 90)], C["v6"], 4, label="6V", lx=705, ly=82)
wire([(670, 112), (760, 112)], C["gnd"], 2.5)
wire([(670, 330), (760, 330)], C["v6"], 4, label="6V", lx=705, ly=322)
wire([(670, 352), (760, 352)], C["gnd"], 2.5)
wire([(670, 570), (760, 570)], C["v5"], 4, label="5V", lx=705, ly=562)
wire([(670, 592), (760, 592)], C["gnd"], 2.5)

# ---------- PCA → servos (3-pin servo plugs) ----------
wire([(950, 100), (1010, 100)], C["sig"], 9, label="서보 플러그 6개", lx=952, ly=170)
wire([(950, 340), (1010, 340)], C["sig"], 9, label="서보 플러그 6개", lx=952, ly=410)

# ---------- I2C chain: Pi → PCA2 → PCA1, Pi → BNO055 (one shared bus) ----------
wire([(855, 520), (855, 390)], C["i2c"], 3, dash="8 5")
wire([(855, 290), (855, 150)], C["i2c"], 3, dash="8 5")
wire([(950, 610), (1010, 610)], C["i2c"], 3, dash="8 5")
out.append(f'<text x="864" y="462" font-size="12" fill="{C["i2c"]}" font-weight="700">I2C 4가닥</text>')
out.append(f'<text x="864" y="478" font-size="12" fill="{C["i2c"]}">3.3V·SDA·SCL·GND</text>')
out.append(f'<text x="864" y="228" font-size="12" fill="{C["i2c"]}" font-weight="700">I2C 4가닥만 (V+ 빼고)</text>')

# ---------- legend ----------
lg = [(C["bat"], "배터리 + 7.4V", 6, None), (C["v6"], "서보 전원 6V", 4, None), (C["v5"], "파이 전원 5V", 4, None),
      (C["gnd"], "GND (모두 한 점에서 연결)", 3, None), (C["i2c"], "I2C 신호 (3.3V)", 3, "8 5"), (C["sig"], "서보 3핀 플러그", 9, None)]
for k, (col, name, w_, da) in enumerate(lg):
    x0, y0 = 30 + (k % 3) * 250, 690 + (k // 3) * 30
    wire([(x0, y0), (x0 + 40, y0)], col, w_, dash=da)
    out.append(f'<text x="{x0 + 50}" y="{y0 + 5}" font-size="13">{name}</text>')

out.append(f'<text x="30" y="36" font-size="20" font-weight="700">SpotMicro (라즈베리파이 5) 전원·신호 배선도</text>')
out.append(f'<text x="30" y="58" font-size="13" fill="#555">서보 전원과 파이 전원을 나누고, GND만 한 점에서 모읍니다. 파이 5V 핀으로 서보를 돌리지 않습니다.</text>')

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
       f'font-family="{FONT}"><rect width="{W}" height="{H}" fill="#ffffff"/>' + "".join(out) + "</svg>")
open(__file__.replace("make_power_wiring.py", "power_wiring.svg"), "w", encoding="utf-8").write(svg)
print("wrote power_wiring.svg")
