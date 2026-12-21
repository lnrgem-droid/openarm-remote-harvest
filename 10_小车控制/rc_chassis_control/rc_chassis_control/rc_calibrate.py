#!/usr/bin/env python3
"""只接收 RS485 遥控帧；监视通道、引导采样并保存校准记录。"""

import argparse
from collections import deque
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import statistics
import threading
import time


NAMES = {3: '右摇杆上下／油门', 4: '左摇杆左右／方向',
         5: 'SWC／运动模式', 8: 'SWG／速度档位',
         9: 'SWB／控制来源', 10: 'SWA／继电器'}
DEFAULT_CHANNELS = [3, 4, 5, 8, 9, 10]
MAPPING = {
    'CH3': '油门', 'CH4': '方向',
    'CH5': {'upper': '驻车 gear=1', 'middle': '四转四驱 gear=6', 'lower': '横移 gear=8'},
    'CH8': {'upper': '低速', 'middle': '中速', 'lower': '高速'},
    'CH9': {'upper': '遥控输入', 'lower': '外部指令输入'},
    'CH10': {'upper': '继电器吸合', 'lower': '继电器释放'},
}


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


@dataclass(frozen=True)
class Frame:
    channels: tuple
    flags: int
    timestamp: float

    @property
    def link_lost(self):
        return bool(self.flags & 4)

    @property
    def healthy(self):
        return not bool(self.flags & 12)


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.valid_frames = 0
        self.bad_frames = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= 2:
            start = self.buffer.find(b'\x55\xaa')
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == b'\x55' else b''
                break
            del self.buffer[:start]
            if len(self.buffer) < 38:
                break
            raw = bytes(self.buffer[:38])
            channels = tuple(int.from_bytes(raw[2+i*2:4+i*2], 'big') for i in range(16))
            if (raw[37] == 0 and max(channels) <= 2047
                    and crc16(raw[:35]) == int.from_bytes(raw[35:37], 'little')):
                flags = raw[34]
                frames.append(Frame(channels + (flags & 1, (flags >> 1) & 1),
                                    flags, time.monotonic()))
                self.valid_frames += 1
                del self.buffer[:38]
            else:
                self.bad_frames += 1
                del self.buffer[:1]
        return frames


def summarize(values, stability):
    if len(values) < 10:
        raise ValueError('有效样本不足 10 帧；检查遥控器电源、连接或增加采样时间。')
    ordered = sorted(values)
    p05 = ordered[math.floor((len(ordered)-1)*0.05)]
    p95 = ordered[math.ceil((len(ordered)-1)*0.95)]
    if p95 - p05 > stability:
        raise ValueError(f'数值不稳定：P05={p05}，P95={p95}；保持摇杆／拨杆不动后重试。')
    return {'count': len(values), 'median': statistics.median(values),
            'min': ordered[0], 'max': ordered[-1], 'p05': p05, 'p95': p95}


def analyze_channel(channel, points, stability):
    result = {'samples': points, 'ready': False}
    gap = 1 if channel >= 17 else max(10, stability * 2)
    if channel in (3, 4):
        ends = ('forward', 'backward') if channel == 3 else ('left', 'right')
        needed = ('rest',) + ends
        if not all(name in points for name in needed):
            result['warning'] = '缺少松手位置或端点采样，不能用于控制。'
            return result
        rest, first, second = (points[name]['median'] for name in needed)
        low, high = sorted((first, second))
        result.update(min=low, max=high, rest=rest, endpoint_order=list(ends),
                      rest_at_endpoint=min(abs(rest-low), abs(rest-high)) < gap)
        if high - low < gap:
            result['warning'] = '两端数值过近，请核对通道映射并重新采样。'
        elif result['rest_at_endpoint'] or not low < rest < high:
            result['warning'] = (f'松手位置靠近端点或不在两端之间；{ends[0]}/{ends[1]} '
                                 '不能直接采用回中式双向油门／方向映射，需确认回中机构或操作规则。')
        else:
            result['ready'] = True
            result['suggested_deadzone'] = max(10, points['rest']['p95'] - points['rest']['p05'] + 5)
    else:
        required = ('upper', 'middle', 'lower') if channel in (5, 8) else ('upper', 'lower')
        if not all(name in points for name in required):
            result['warning'] = '未采齐挡位，不能用于控制。'
            return result
        ordered = sorted((sample['median'], label) for label, sample in points.items())
        if any(b[0]-a[0] < gap for a, b in zip(ordered, ordered[1:])):
            result['warning'] = '不同挡位数值重复或过近；可能是挡位未变、通道不对或该通道未使用。'
        else:
            result['ready'] = True
            result['value_order'] = [label for _, label in ordered]
            result['thresholds'] = [(a[0]+b[0])/2 for a, b in zip(ordered, ordered[1:])]
    return result


class Receiver:
    def __init__(self, port, baud):
        # 延迟导入，离线解析测试和 --help 不依赖串口库。
        import serial
        self.serial = serial.Serial(port=None, baudrate=baud, bytesize=8, parity='N',
                                    stopbits=1, timeout=0.1, exclusive=True,
                                    rtscts=False, dsrdtr=False)
        self.serial.dtr = False
        self.serial.rts = False
        self.serial.port = port
        self.parser = Parser()
        self.frames = deque(maxlen=5000)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.error = None
        self.thread = None
        self.bytes_received = 0

    def __enter__(self):
        self.serial.open()
        try:
            self.serial.reset_input_buffer()
            self.thread = threading.Thread(target=self._read, daemon=True)
            self.thread.start()
        except BaseException:
            self.serial.close()
            raise
        return self

    def _read(self):
        try:
            while not self.stop.is_set():
                data = self.serial.read(512)
                with self.lock:
                    self.bytes_received += len(data)
                    self.frames.extend(self.parser.feed(data))
        except Exception as exc:
            self.error = str(exc)

    def snapshot(self):
        with self.lock:
            return list(self.frames)

    def stats(self):
        with self.lock:
            return {'bytes': self.bytes_received, 'valid_frames': self.parser.valid_frames,
                    'bad_candidates': self.parser.bad_frames}

    def check(self):
        if self.error:
            raise RuntimeError(f'串口读取失败：{self.error}')

    def __exit__(self, *args):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=1)
        self.serial.close()


def monitor(receiver, channels, seconds):
    started = time.monotonic()
    ranges = [[None, None] for _ in range(18)]
    last_stamp = started
    while not seconds or time.monotonic()-started < seconds:
        receiver.check()
        frames = receiver.snapshot()
        for frame in frames:
            if frame.timestamp > last_stamp and frame.healthy:
                for observed, value in zip(ranges, frame.channels):
                    observed[0] = value if observed[0] is None else min(observed[0], value)
                    observed[1] = value if observed[1] is None else max(observed[1], value)
        if frames:
            last_stamp = frames[-1].timestamp
        latest = frames[-1] if frames else None
        if latest and time.monotonic()-latest.timestamp <= 0.3 and latest.healthy:
            text = '  '.join(f'CH{ch}={latest.channels[ch-1]:4d}' for ch in channels)
            print(f'在线  {text}  CRC错误候选={receiver.stats()["bad_candidates"]}', flush=True)
        else:
            print('无有效遥控信号／数据超过300ms未更新／失联或错误标志；旧值不用于显示。', flush=True)
        time.sleep(0.2)
    print('本次健康帧的观察范围（不等于完成校准）：')
    for ch in channels:
        low, high = ranges[ch-1]
        if low is not None:
            print(f'  CH{ch}: min={low} max={high}')
    print('统计：', receiver.stats())


def capture(receiver, channel, seconds, stability):
    start = time.monotonic()
    while time.monotonic()-start < seconds:
        receiver.check()
        frames = receiver.snapshot()
        if frames and time.monotonic()-frames[-1].timestamp > 0.3:
            raise ValueError('接收超时，请检查遥控器电源和串口。')
        if any(not f.healthy for f in frames if f.timestamp >= start):
            raise ValueError('采样期间出现失联／错误标志，请恢复信号后重试。')
        time.sleep(0.05)
    frames = [f for f in receiver.snapshot() if f.timestamp >= start]
    if not frames or time.monotonic()-frames[-1].timestamp > 0.3:
        raise ValueError('没有持续的新鲜遥控帧，请检查接收器和接线。')
    if any(not f.healthy for f in frames):
        raise ValueError('采样期间存在失联／错误帧。')
    return summarize([f.channels[channel-1] for f in frames], 0 if channel >= 17 else stability)


def positions(channel):
    if channel == 3:
        return [('rest', '松开油门，放在你希望停车的位置'),
                ('forward', '右摇杆向前推到底并保持'), ('backward', '右摇杆向后拉到底并保持')]
    if channel == 4:
        return [('rest', '松开方向摇杆，让它回到中位'),
                ('left', '左摇杆向左推到底并保持'), ('right', '左摇杆向右推到底并保持')]
    if channel in (9, 10) or channel >= 17:
        return [('upper', '置于上挡并保持'), ('lower', '置于下挡并保持')]
    return [('upper', '置于上挡／一个端点并保持'), ('middle', '置于中挡／中位并保持（没有则跳过）'),
            ('lower', '置于下挡／另一个端点并保持')]


def save_result(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    temporary.replace(path)


def calibrate(receiver, args):
    data = {'schema_version': 1, 'created_at': datetime.now().astimezone().isoformat(),
            'port': args.port, 'baud': args.baud, 'format': '8N1', 'read_only': True,
            'intended_mapping': MAPPING, 'channels': {}, 'session_finished': False}
    try:
        for channel in args.channels:
            print(f'\n=== CH{channel} {NAMES.get(channel, "未分配通道，请确认对应操作件")} ===')
            if channel == 10:
                print('注意：SWA 会让现有 STM32 程序切换继电器，请确认负载可安全切换。')
            points = {}
            for label, instruction in positions(channel):
                while True:
                    answer = input(f'{instruction}。回车采样；s跳过此位置，n跳过此通道，q保存退出：').strip().lower()
                    if answer == 'q':
                        if points:
                            data['channels'][str(channel)] = analyze_channel(channel, points, args.stability)
                        return
                    if answer in ('s', 'n'):
                        break
                    if answer:
                        print('请输入回车、s、n或q。')
                        continue
                    print(f'采样 {args.sample_seconds:g} 秒，请保持位置不动……', flush=True)
                    try:
                        point = capture(receiver, channel, args.sample_seconds, args.stability)
                    except ValueError as exc:
                        print(f'本次未记录：{exc}')
                        continue
                    points[label] = point
                    data['channels'][str(channel)] = analyze_channel(channel, points, args.stability)
                    data['receiver_stats'] = receiver.stats()
                    save_result(args.output, data)
                    print(f'记录 {label}: 中位数={point["median"]}，范围={point["min"]}～{point["max"]}，帧数={point["count"]}')
                    break
                if answer == 'n':
                    break
            result = analyze_channel(channel, points, args.stability)
            data['channels'][str(channel)] = result
            if result.get('warning'):
                print('需复核：', result['warning'])
            else:
                print('该通道各位置可区分。')
            data['receiver_stats'] = receiver.stats()
            save_result(args.output, data)
        data['session_finished'] = True
    except (KeyboardInterrupt, EOFError):
        print('\n采集结束，保留已完成的通道记录。')
    finally:
        data['receiver_stats'] = receiver.stats()
        data['all_requested_channels_ready'] = (
            data['session_finished'] and len(data['channels']) == len(args.channels)
            and all(ch['ready'] for ch in data['channels'].values()))
        if data['channels']:
            save_result(args.output, data)
            print(f'结果已保存：{args.output}')
            print('仅为采样记录；ready=false 的通道须复核，尚未自动用于底盘控制。')
        else:
            print('未完成任何通道采样，没有生成校准文件。')


def parse_channels(value):
    try:
        channels = list(dict.fromkeys(int(item) for item in value.split(',')))
    except ValueError as exc:
        raise argparse.ArgumentTypeError('使用逗号分隔通道号，例如3,4,5,8,9,10') from exc
    if not channels or any(ch < 1 or ch > 18 for ch in channels):
        raise argparse.ArgumentTypeError('通道号须在1～18之间。')
    return channels


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/rc485', help='默认/dev/rc485，也可指定/dev/ttyUSB0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--monitor', action='store_true', help='只显示实时数据，不引导采样')
    parser.add_argument('--seconds', type=float, default=0, help='监视时长，0表示持续到Ctrl+C')
    parser.add_argument('--channels', type=parse_channels, default=DEFAULT_CHANNELS,
                        help='逗号分隔通道，默认3,4,5,8,9,10')
    parser.add_argument('--all', action='store_true', help='测试全部18个通道；未使用的位置可跳过')
    parser.add_argument('--sample-seconds', type=float, default=2)
    parser.add_argument('--stability', type=int, default=20, help='允许的P95-P05抖动，默认20')
    parser.add_argument('--output', type=Path,
                        default=Path(__file__).resolve().parent / datetime.now().strftime('rc_calibration_%Y%m%d_%H%M%S.json'))
    args = parser.parse_args()
    if args.all:
        args.channels = [3, 4, 5, 8, 9, 10] + [ch for ch in range(1, 19) if ch not in DEFAULT_CHANNELS]
    if args.seconds < 0 or not 0.2 <= args.sample_seconds <= 30 or args.stability < 0 or args.baud <= 0:
        parser.error('seconds须>=0，sample-seconds须在0.2～30之间，stability须>=0，baud须>0。')
    if not args.monitor and args.output.exists():
        parser.error(f'结果文件已存在，为避免覆盖请指定新的 --output：{args.output}')
    print(f'只读模式：{args.port}，{args.baud}，8N1；不发送串口数据、ROS消息或CAN指令。')
    try:
        with Receiver(args.port, args.baud) as receiver:
            if args.monitor:
                monitor(receiver, args.channels, args.seconds)
            else:
                calibrate(receiver, args)
    except KeyboardInterrupt:
        print('\n监视已停止，串口已关闭。')
    except ModuleNotFoundError as exc:
        if exc.name != 'serial':
            raise
        parser.exit(1, '缺少pyserial，请执行 python3 -m pip install pyserial\n')
    except (OSError, RuntimeError) as exc:
        parser.exit(1, f'失败：{exc}\n检查端口、权限和占用；同一串口只运行一个接收程序。\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
