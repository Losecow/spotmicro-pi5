"""
servo_test.py
PCA9685 서보 드라이버로 서보모터 1개를 움직여 보는 예제입니다.

[연결]
  라즈베리파이 1번 핀(3.3V) -> PCA9685 VCC
  라즈베리파이 3번 핀(SDA)  -> PCA9685 SDA
  라즈베리파이 5번 핀(SCL)  -> PCA9685 SCL
  라즈베리파이 6번 핀(GND)  -> PCA9685 GND
  UBEC 출력(6V)             -> PCA9685 초록 단자 (빨강 V+, 검정 GND)
  서보모터 -> PCA9685 0번 채널 (주황-노랑, 빨강-빨강, 갈색-검정)

  ※ UBEC가 없으면 라즈베리파이 4번 핀(5V)을 V+에 이어 서보 1개만 시험할 수 있습니다.
    UBEC를 쓸 때는 4번 핀을 V+에 잇지 않습니다.

[실행]
  source ~/robot/bin/activate
  python3 servo_test.py          # 0x40 보드 (뒷다리)
  python3 servo_test.py 0x41     # 0x41 보드 (앞다리)

[사용 방법]
  펄스 폭(µs)을 숫자로 입력하면 서보가 해당 위치로 움직입니다.
  1500은 가운데 위치이며, q를 입력하면 서보의 힘을 풀고 프로그램을 종료합니다.
"""

import sys
import time
from smbus2 import SMBus

ADDR = int(sys.argv[1], 16) if len(sys.argv) > 1 else 0x40   # PCA9685의 I2C 주소
CH = 0               # 서보를 연결한 채널 번호 (0~15)
MIN_US = 500         # 입력할 수 있는 최소 펄스 폭 (µs)
MAX_US = 2500        # 입력할 수 있는 최대 펄스 폭 (µs)

# PCA9685 레지스터 주소
MODE1 = 0x00
PRESCALE = 0xFE
LED0_ON_L = 0x06     # 0번 채널의 시작 주소 (채널마다 4바이트씩 증가)

bus = SMBus(1)       # 라즈베리파이의 I2C 1번 버스


def init(freq=50):
    """PWM 주파수를 설정합니다. 서보모터는 일반적으로 50Hz(주기 20ms)를 사용합니다."""
    prescale = round(25_000_000 / (4096 * freq)) - 1
    bus.write_byte_data(ADDR, MODE1, 0x10)       # 주파수 변경 전 슬립 모드로 전환
    bus.write_byte_data(ADDR, PRESCALE, prescale)
    bus.write_byte_data(ADDR, MODE1, 0x20)       # 슬립 해제, 레지스터 자동 증가 설정
    time.sleep(0.01)
    return 25_000_000 / (4096 * (prescale + 1))  # 실제로 설정된 주파수 반환


PERIOD_US = 1e6 / init()   # PWM 한 주기의 길이 (µs)


def pulse(us):
    """지정한 펄스 폭(µs)의 신호를 서보모터에 출력합니다."""
    off = int(us / PERIOD_US * 4096)             # µs 값을 0~4095 단계로 변환
    bus.write_i2c_block_data(ADDR, LED0_ON_L + 4 * CH, [0, 0, off & 0xFF, off >> 8])


def release():
    """신호 출력을 멈추어 서보모터의 힘을 풉니다."""
    bus.write_i2c_block_data(ADDR, LED0_ON_L + 4 * CH, [0, 0, 0, 0x10])


if __name__ == "__main__":
    print("펄스 폭(µs)을 입력하면 서보가 해당 위치로 움직입니다.")
    print("1500은 가운데 위치이며, q를 입력하면 종료합니다.")
    try:
        while True:
            s = input("펄스 폭(µs) > ").strip()
            if s == "q":
                break
            if not s.isdigit():
                print("숫자 또는 q를 입력하세요.")
                continue
            us = max(MIN_US, min(MAX_US, int(s)))
            pulse(us)
            print(f"{us} µs 출력")
    finally:
        release()
        print("서보모터의 힘을 풀고 프로그램을 종료합니다.")
