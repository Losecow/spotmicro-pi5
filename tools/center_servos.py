"""
tools/center_servos.py

PCA9685 보드에 꽂은 서보를 한꺼번에 중앙(1500µs)으로 돌립니다.
혼을 붙이기 전에 서보를 모두 중앙에 놓을 때 씁니다.

서보가 한꺼번에 움직이기 시작하면 순간 전류가 크게 튑니다.
그래서 채널마다 조금씩 시간 차를 두고 하나씩 출발시킵니다.

사용 예:
    python3 tools/center_servos.py                      # 0x40 보드 0~15번 채널 전부
    python3 tools/center_servos.py --channels 0-7       # 0~7번만
    python3 tools/center_servos.py --board 0x41         # 두 번째 보드
    python3 tools/center_servos.py --dry-run            # 서보 없이 동작만 확인

끝나면 Enter를 누르세요. 힘을 풀고 종료합니다.
힘이 풀려도 서보는 그 자리에 멈춰 있습니다. 축을 손으로 돌리지만 마세요.
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def parse_channels(text):
    """'0-15' 또는 '0,2,5-7' 같은 문자열을 채널 번호 목록으로 바꿉니다."""
    channels = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            channels.extend(range(int(a), int(b) + 1))
        else:
            channels.append(int(part))
    for ch in channels:
        if not 0 <= ch <= 15:
            raise SystemExit(f"채널 번호는 0~15만 됩니다: {ch}")
    return channels


class FakeBus:
    """--dry-run 때 쓰는 가짜 I2C 버스입니다. 아무것도 보내지 않습니다."""

    def write_byte_data(self, *args):
        pass

    def write_i2c_block_data(self, *args):
        pass

    def close(self):
        pass


def main():
    p = argparse.ArgumentParser(description="서보를 한꺼번에 중앙으로 돌립니다.")
    p.add_argument("--board", default="0x40", help="PCA9685 주소 (기본 0x40)")
    p.add_argument("--channels", default="0-15", help="채널 범위 (기본 0-15)")
    p.add_argument("--pulse", type=int, default=1500, help="중앙 펄스 폭 µs (기본 1500)")
    p.add_argument("--gap", type=float, default=0.3, help="서보끼리 출발 시간 차, 초 (기본 0.3)")
    p.add_argument("--dry-run", action="store_true", help="서보 없이 동작만 확인")
    args = p.parse_args()

    if not 1000 <= args.pulse <= 2000:
        raise SystemExit("중앙 펄스는 1000~2000µs 사이로만 넣을 수 있습니다.")

    address = int(args.board, 16)
    channels = parse_channels(args.channels)

    from robot.servo import PCA9685

    if args.dry_run:
        bus = FakeBus()
    else:
        from smbus2 import SMBus
        bus = SMBus(1)

    try:
        pca = PCA9685(bus, address)
    except OSError:
        bus.close()
        raise SystemExit(f"0x{address:02X} 보드를 찾지 못했습니다. i2cdetect -y 1 로 주소를 확인하세요.")

    print(f"보드 0x{address:02X}, 채널 {channels} → {args.pulse}µs")
    try:
        for ch in channels:
            pca.set_pulse(ch, args.pulse)
            print(f"  {ch:2d}번 중앙")
            time.sleep(args.gap)
        print("\n전부 중앙입니다. 서보 혼 방향을 확인하고 Enter를 누르면 힘을 풉니다.")
        input()
    except KeyboardInterrupt:
        print()
    finally:
        for ch in channels:
            pca.release(ch)
        bus.close()
        print("힘을 풀었습니다. 이제 서보를 뽑아도 됩니다.")


if __name__ == "__main__":
    main()
