"""只读采样CH7，输出含现有底盘校准的新JSON，不发送CAN或ROS指令。"""
import argparse
import json
from pathlib import Path

from .rc_calibrate import Receiver, capture, save_result
from .rc_normalize import ChannelMap


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/rc485')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--base', type=Path, required=True, help='现有底盘calibration.json')
    parser.add_argument('--output', type=Path, required=True, help='新校准文件；不能覆盖已有文件')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('输出已存在，请指定新文件名')
    if args.baud <= 0:
        parser.error('波特率须为正数')
    document = json.loads(args.base.read_text(encoding='utf-8'))
    if document.get('schema_version') != 1 or not isinstance(document.get('channels'), dict):
        parser.error('基础校准文件格式不正确')
    points = {}
    try:
        with Receiver(args.port, args.baud) as receiver:
            for label, name in [('upper', '上挡'), ('middle', '中挡'), ('lower', '下挡')]:
                input(f'将CH7置于{name}，保持不动，按回车采样2秒：')
                points[label] = capture(receiver, 7, 2, 20)
                print(label, points[label])
        medians = {label: sample['median'] for label, sample in points.items()}
        ordered = sorted(medians.values())
        if min(b-a for a,b in zip(ordered, ordered[1:])) < 40:
            raise ValueError('CH7三挡数值重复或过近，未保存；请核对拨杆编号')
        mapping = ChannelMap('switch', medians)
        for label, value in medians.items():
            if mapping.evaluate(value)[1] != label:
                raise ValueError('CH7挡位校验失败')
        document['channels']['7'] = {'ready': True, 'samples': points}
        document.setdefault('intended_mapping', {})['CH7'] = {
            'upper': '正向单次相对定位(+1)', 'middle': '取消使能(0)',
            'lower': '反向单次相对定位(-1)'}
        save_result(args.output, document)
        print(f'已保存：{args.output}；未修改基础校准文件。')
    except (KeyboardInterrupt, EOFError):
        print('采样取消，未保存。')
        return 1
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f'采样失败：{exc}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
