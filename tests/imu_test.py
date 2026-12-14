"""
tests/imu_test.py

BNO055 9축 IMU 센서가 잘 연결되었는지 확인하고, 몸통 기울기를 실시간으로 보여주는 테스트 프로그램입니다.

BNO055는 센서 안에서 가속도계, 자이로, 지자기 값을 합쳐 기울기 각도를 직접 계산해 줍니다.
이 프로그램은 지자기를 쓰지 않는 IMU 모드(IMUPLUS)를 씁니다.
로봇 안에서는 UBEC와 서보 모터가 자기장을 만들어 지자기 값이 흔들리기 때문입니다.
균형 잡기에 필요한 롤(좌우 기울기)과 피치(앞뒤 기울기)는 지자기 없이도 정확합니다.

배선 (라즈베리파이 5 ↔ BNO055)
    파이 1번 핀 (3.3V)  → VIN
    파이 3번 핀 (SDA)   → SDA
    파이 5번 핀 (SCL)   → SCL
    파이 6번 핀 (GND)   → GND
    PCA9685와 같은 I2C 선에 함께 물려도 됩니다. 주소가 다르기 때문입니다.

실행 방법:
    sudo i2cdetect -y 1          # 28 또는 29가 보이면 연결된 것입니다.
    source ~/robot/bin/activate
    python tests/imu_test.py

화면 보는 법:
    롤(roll)   : 로봇을 오른쪽으로 기울이면 +, 왼쪽으로 기울이면 -
    피치(pitch): 앞을 들면 +, 앞을 숙이면 -   (센서를 붙인 방향에 따라 부호가 바뀔 수 있습니다)
    보정 상태  : 0~3. 자이로(G)와 가속도(A)가 3에 가까울수록 값이 정확합니다.
                 센서를 잠시 가만히 두면 G가 3이 되고,
                 여러 방향으로 천천히 기울였다가 멈추기를 반복하면 A가 올라갑니다.

Ctrl+C를 누르면 종료합니다.
"""

import time

from smbus2 import SMBus

BUS = 1
ADDRESSES = (0x28, 0x29)  # ADR 핀이 LOW면 0x28, HIGH면 0x29

# BNO055 레지스터 주소 (데이터시트 4.2절)
CHIP_ID = 0x00         # 항상 0xA0
EUL_DATA = 0x1A        # 오일러 각도: 방위, 롤, 피치 (각 2바이트)
GRV_DATA = 0x2E        # 중력 벡터 x, y, z (각 2바이트)
TEMP = 0x34            # 온도 (°C)
CALIB_STAT = 0x35      # 보정 상태
SYS_STATUS = 0x39      # 시스템 상태
SYS_ERR = 0x3A         # 시스템 오류
OPR_MODE = 0x3D        # 동작 모드
PWR_MODE = 0x3E        # 전원 모드
SYS_TRIGGER = 0x3F     # 리셋 등
UNIT_SEL = 0x3B        # 단위 선택

MODE_CONFIG = 0x00     # 설정 모드 (설정을 바꿀 때 반드시 이 모드여야 합니다)
MODE_IMUPLUS = 0x08    # 가속도 + 자이로만으로 각도를 계산하는 모드 (지자기 사용 안 함)


def to_signed(lo, hi):
    """2바이트(리틀 엔디언)를 부호 있는 정수로 바꿉니다."""
    v = lo | (hi << 8)
    return v - 65536 if v > 32767 else v


def find_sensor(bus):
    """0x28, 0x29 중 BNO055가 응답하는 주소를 찾습니다."""
    for addr in ADDRESSES:
        try:
            if bus.read_byte_data(addr, CHIP_ID) == 0xA0:
                return addr
        except OSError:
            pass
    return None


def set_mode(bus, addr, mode):
    bus.write_byte_data(addr, OPR_MODE, mode)
    time.sleep(0.03)  # 모드 전환에는 최대 19 ms가 걸립니다.


def init(bus, addr):
    """센서를 리셋하고 IMU 모드로 시작합니다."""
    set_mode(bus, addr, MODE_CONFIG)
    bus.write_byte_data(addr, SYS_TRIGGER, 0x20)   # 리셋
    time.sleep(0.7)                                 # 리셋 후 다시 켜질 때까지 기다립니다.
    for _ in range(40):                             # 최대 2초 더 기다립니다.
        if find_sensor(bus) == addr:
            break
        time.sleep(0.05)
    else:
        raise OSError("리셋 후 BNO055가 다시 응답하지 않습니다.")
    bus.write_byte_data(addr, PWR_MODE, 0x00)       # 보통 전원 모드
    bus.write_byte_data(addr, UNIT_SEL, 0x00)       # 각도는 도(°), 온도는 섭씨
    bus.write_byte_data(addr, SYS_TRIGGER, 0x00)    # 내부 발진기 사용
    set_mode(bus, addr, MODE_IMUPLUS)


def read_euler(bus, addr):
    """방위, 롤, 피치를 도(°) 단위로 읽습니다. 1° = 16."""
    d = bus.read_i2c_block_data(addr, EUL_DATA, 6)
    heading = to_signed(d[0], d[1]) / 16
    roll = to_signed(d[2], d[3]) / 16
    pitch = to_signed(d[4], d[5]) / 16
    return heading, roll, pitch


def read_gravity(bus, addr):
    """중력 방향을 m/s² 단위로 읽습니다. 1 m/s² = 100."""
    d = bus.read_i2c_block_data(addr, GRV_DATA, 6)
    return tuple(to_signed(d[i], d[i + 1]) / 100 for i in (0, 2, 4))


def read_calib(bus, addr):
    """보정 상태를 (시스템, 자이로, 가속도, 지자기) 순서로 읽습니다. 각각 0~3."""
    c = bus.read_byte_data(addr, CALIB_STAT)
    return (c >> 6) & 3, (c >> 4) & 3, (c >> 2) & 3, c & 3


def main():
    with SMBus(BUS) as bus:
        addr = find_sensor(bus)
        if addr is None:
            print("BNO055를 찾지 못했습니다. 배선과 'sudo i2cdetect -y 1' 결과를 확인하세요.")
            return
        print(f"BNO055를 0x{addr:02X} 주소에서 찾았습니다. IMU 모드로 시작합니다.")
        init(bus, addr)

        status = bus.read_byte_data(addr, SYS_STATUS)
        if status == 1:
            print(f"센서 오류가 있습니다. 오류 코드: {bus.read_byte_data(addr, SYS_ERR)}")
            return

        print("온도: %d°C" % bus.read_byte_data(addr, TEMP))
        print("센서를 기울여 보세요. Ctrl+C를 누르면 종료합니다.\n")
        try:
            while True:
                _, roll, pitch = read_euler(bus, addr)
                gx, gy, gz = read_gravity(bus, addr)
                _, g, a, _ = read_calib(bus, addr)
                print(f"\r롤 {roll:+7.1f}°   피치 {pitch:+7.1f}°   "
                      f"중력 ({gx:+5.2f}, {gy:+5.2f}, {gz:+5.2f})   보정 G{g} A{a}   ",
                      end="", flush=True)
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\n테스트를 종료합니다.")
        except OSError as e:
            # 파이 I2C 속도가 빠르면 BNO055가 가끔 응답을 놓칩니다.
            print(f"\nI2C 통신 오류: {e}")
            print("/boot/firmware/config.txt에 'dtparam=i2c_arm_baudrate=50000'을 넣고 재부팅해 보세요.")


if __name__ == "__main__":
    main()
