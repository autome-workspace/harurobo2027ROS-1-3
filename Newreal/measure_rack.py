"""Read-only MAS-CAN endpoint measurement. Never commands motion."""
import argparse
import json
from pathlib import Path
import select
from statistics import median
from time import monotonic

from pump_rack_node import CAN_FRAME, SLCAN_INTERFACE, decode_feedback, open_slcan_socket


def stable(values):
    if len(values) < 5:
        raise ValueError('有効な受信データ不足')
    origin = values[0]
    offsets = [((v-origin+2**23) % 2**24)-2**23 for v in values]
    if max(offsets)-min(offsets) > 64:
        raise ValueError('位置が安定していません')
    return (origin+round(median(offsets))) % 2**24


def capture(interface, cid):
    # Open after Enter so the buffer has no frames from the preceding motion.
    samples = []
    with open_slcan_socket(interface) as bus:
        end = monotonic()+1.
        while monotonic() < end:
            if not select.select([bus], [], [], max(0., end-monotonic()))[0]:
                break
            key, dlc, data = CAN_FRAME.unpack(bus.recv(CAN_FRAME.size))
            if key != cid:
                continue
            fb = decode_feedback(key, dlc, data)
            if not fb or 'pos_raw' not in fb or fb['status'] & 0x2f:
                raise ValueError('CAN異常または計測無効')
            samples.append(fb['pos_raw'])
    return stable(samples)


def endpoint(interface, cid, label):
    while True:
        input(f'{label}に合わせて停止し、Enterで1秒間計測 > ')
        try:
            count = capture(interface, cid)
            print(label, count)
            return count
        except ValueError as error:
            print(error, '再計測してください。中断はCtrl+C。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', default=SLCAN_INTERFACE)
    parser.add_argument('--output', type=Path, default=Path('rack.json'))
    args = parser.parse_args()
    if args.output.exists():
        parser.error('既存ファイルは上書きしません。--output で別名を指定してください。')
    print('受信専用。自動回収を停止し、手動で各位置に合わせてください。')
    result = {}
    for name, cid, stroke, low, high, plus in [
            ('supply', 0x322, .420, '昇降下端', '昇降上端', '上'),
            ('reach', 0x323, .335, '前後収納端', '前後伸長端', '左')]:
        zero = endpoint(args.interface, cid, low)
        end = endpoint(args.interface, cid, high)
        span = ((end-zero+2**23) % 2**24)-2**23
        if abs(span) < 1024 or span == -2**23:
            raise SystemExit('両端の差が小さすぎるか不明です。保存しません。')
        print(f'{name}: {span} counts / {stroke*1000:.0f} mm')
        answer = input(f'原点から終点への手動操作は十字キー「{plus}」ですか？ (y/n) ').strip().lower()
        if answer not in ('y','n'):
            raise SystemExit('方向未確認のため保存しません。')
        result[name] = dict(zero=zero, end=end, stroke=stroke,
                            direction=1 if answer=='y' else -1, speed=1)
        home = endpoint(args.interface, cid, low+'（再確認）')
        if abs(((home-zero+2**23) % 2**24)-2**23) > abs(span)*.003/stroke:
            raise SystemExit('原点の再現誤差が3 mmを超えています。保存しません。')
    with args.output.open('x', encoding='utf-8') as dst:
        json.dump(result, dst, indent=2)
    print('保存完了', args.output)


if __name__ == '__main__':
    main()
