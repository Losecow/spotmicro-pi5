"""
robot/servo.py

PCA9685 서보 드라이버로 서보모터 여러 개를 이름과 각도로 제어하는 모듈입니다.

servo_test.py에서는 채널 번호와 펄스 폭(µs)을 직접 다뤘습니다.
로봇 다리에는 서보가 12개 들어가므로, 이 모듈에서는 다음을 정리합니다.

  1. 서보마다 이름과 번호를 붙입니다. 예: 0번 "FL_shoulder" (앞 왼쪽 다리의 어깨)
     코드에서는 이름과 번호 중 편한 쪽으로 부를 수 있습니다.
  2. 펄스 폭 대신 각도로 움직입니다. 0°가 중앙이고 +/-로 돌아갑니다.
  3. 서보마다 다른 중앙값과 회전 방향을 설정 파일에 저장합니다.

설정 파일: config/servo_calibration.json

사용 예:
    from robot.servo import ServoController

    servos = ServoController()
    servos.set_angle("FL_shoulder", 10)   # 이름으로: 중앙에서 +10°
    servos.set_angle(0, 10)               # 번호로: 위와 같은 서보
    servos.center_all()                   # 전부 중앙으로
    servos.release_all()                  # 힘 풀기
    servos.close()
"""

import json
import time
from pathlib import Path

from smbus2 import SMBus

# 설정 파일 위치 (저장소 기준 config/servo_calibration.json)
DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "config" / "servo_calibration.json"

# 서보에 보내도 안전한 펄스 폭 범위입니다 (servo_test.py에서 확인한 값).
PULSE_MIN_US = 500
PULSE_MAX_US = 2500


class PCA9685:
    """PCA9685 보드 1장을 다루는 클래스입니다."""

    MODE1 = 0x00
    PRESCALE = 0xFE
    LED0_ON_L = 0x06
    OSC_HZ = 25_000_000  # PCA9685 내부 발진기 주파수

    def __init__(self, bus, address=0x40, freq=50):
        self.bus = bus
        self.address = address
        self.set_freq(freq)

    def set_freq(self, freq):
        """PWM 주파수를 설정합니다. 서보모터는 50Hz(20ms 주기)를 씁니다."""
        prescale = round(self.OSC_HZ / (4096 * freq)) - 1
        self.bus.write_byte_data(self.address, self.MODE1, 0x10)       # 잠자기 모드
        self.bus.write_byte_data(self.address, self.PRESCALE, prescale)
        self.bus.write_byte_data(self.address, self.MODE1, 0x20)       # 깨우기 + 자동 증가
        time.sleep(0.005)
        self.period_us = 1_000_000 / freq

    def set_pulse(self, channel, pulse_us):
        """채널에 펄스 폭(µs)을 출력합니다."""
        off = int(pulse_us / self.period_us * 4096)
        reg = self.LED0_ON_L + 4 * channel
        self.bus.write_i2c_block_data(self.address, reg, [0, 0, off & 0xFF, off >> 8])

    def release(self, channel):
        """채널 출력을 끕니다. 서보모터의 힘이 풀립니다."""
        reg = self.LED0_ON_L + 4 * channel
        self.bus.write_i2c_block_data(self.address, reg, [0, 0, 0, 0x10])


class ServoController:
    """설정 파일에 적힌 서보들을 이름으로 제어하는 클래스입니다."""

    def __init__(self, config_path=DEFAULT_CONFIG, bus_number=1):
        self.config_path = Path(config_path)
        with open(self.config_path, encoding="utf-8") as f:
            self.config = json.load(f)
        self.us_per_deg = self.config["us_per_deg"]
        self.servos = self.config["servos"]
        # 번호 → 이름 찾기표 (예: 4 → "FR_upper")
        self.names_by_index = {s["index"]: name for name, s in self.servos.items()}
        self.bus = SMBus(bus_number)
        self.boards = {}  # 주소별 PCA9685 객체 (처음 쓸 때 만듭니다)

    # ---------- 내부 도구 ----------

    def _board(self, address):
        """주소에 해당하는 보드를 돌려줍니다. 연결 안 된 보드는 쓸 때 오류가 납니다."""
        if address not in self.boards:
            self.boards[address] = PCA9685(self.bus, address)
        return self.boards[address]

    def name_of(self, servo):
        """번호나 이름을 받아 서보 이름을 돌려줍니다."""
        if isinstance(servo, int):
            if servo not in self.names_by_index:
                raise KeyError(f"설정 파일에 없는 서보 번호입니다: {servo}")
            return self.names_by_index[servo]
        if servo not in self.servos:
            raise KeyError(f"설정 파일에 없는 서보입니다: {servo}")
        return servo

    def _servo(self, servo):
        return self.servos[self.name_of(servo)]

    # ---------- 움직이기 ----------

    def set_pulse(self, name, pulse_us):
        """서보에 펄스 폭(µs)을 직접 보냅니다. 보정 작업에 씁니다."""
        s = self._servo(name)
        pulse_us = max(PULSE_MIN_US, min(PULSE_MAX_US, pulse_us))
        self._board(int(s["board"], 16)).set_pulse(s["channel"], pulse_us)
        return pulse_us

    def angle_to_pulse(self, name, deg):
        """각도(°)를 펄스 폭(µs)으로 바꿉니다. 0°는 그 서보의 중앙값입니다."""
        s = self._servo(name)
        deg = max(s["min_deg"], min(s["max_deg"], deg))  # 관절 가동 범위 제한
        return s["center_us"] + s["direction"] * deg * self.us_per_deg

    def set_angle(self, name, deg):
        """서보를 중앙 기준 deg도로 움직입니다."""
        return self.set_pulse(name, self.angle_to_pulse(name, deg))

    def center_all(self):
        """모든 서보를 중앙(0°)으로 보냅니다."""
        for name in self.servos:
            self.set_angle(name, 0)

    def release(self, name):
        s = self._servo(name)
        self._board(int(s["board"], 16)).release(s["channel"])

    def release_all(self):
        """연결된 보드의 모든 서보 힘을 풉니다."""
        for name in self.servos:
            try:
                self.release(name)
            except OSError:
                pass  # 아직 연결되지 않은 보드는 건너뜁니다.

    # ---------- 보정값 저장 ----------

    def set_center(self, name, center_us):
        """서보의 중앙값을 바꿉니다. save()를 불러야 파일에 남습니다."""
        self._servo(name)["center_us"] = int(center_us)

    def save(self):
        with open(self.config_path, "w", encoding="utf-8") as f:
            json.dump(self.config, f, indent=2, ensure_ascii=False)
            f.write("\n")

    def close(self):
        self.bus.close()
