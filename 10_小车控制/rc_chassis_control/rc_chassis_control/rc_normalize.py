#!/usr/bin/env python3
"""根据已保存的校准JSON实时归一化通道；只读取，不发送控制指令。"""
import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time
from .rc_calibrate import Receiver, NAMES, MAPPING, parse_channels

POSITION_NAMES = {'upper': '上挡', 'middle': '中挡', 'lower': '下挡',
                  'transition': '切换中/异常', 'axis': '连续量'}

def finite_number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('校准值必须是有限数值')
    return float(value)

def normalize_axis(raw, rest, positive, negative, deadzone):
    raw, rest, positive, negative, deadzone = map(
        finite_number, (raw, rest, positive, negative, deadzone))
    if not min(positive, negative) < rest < max(positive, negative):
        raise ValueError('停车/中位必须在两端之间')
    positive_span = abs(positive-rest)
    negative_span = abs(negative-rest)
    if deadzone < 0 or deadzone >= min(positive_span, negative_span):
        raise ValueError('死区必须非负且小于任一侧的有效行程')
    offset = raw-rest
    if abs(offset) <= deadzone:
        return 0.0
    positive_side = offset * (positive-rest) > 0
    span = positive_span if positive_side else negative_span
    amount = min(1.0, max(0.0, (abs(offset)-deadzone)/(span-deadzone)))
    return amount if positive_side else -amount

def normalize_switch(raw, points, tolerance):
    raw = finite_number(raw)
    if not {'upper', 'lower'}.issubset(points) or not set(points).issubset({'upper','middle','lower'}):
        raise ValueError('拨杆需要上/下挡，可包含中挡')
    points = {label: finite_number(value) for label,value in points.items()}
    ordered = sorted(points.values())
    min_gap = min(b-a for a,b in zip(ordered, ordered[1:]))
    if min_gap <= 0:
        raise ValueError('各挡位校准值不能相同')
    tolerance = finite_number(tolerance)
    if tolerance < 0:
        raise ValueError('挡位容差不能为负')
    # 不让相邻挡位的接收区间重叠；数字通道也适用。
    effective = min(tolerance, min_gap*.45)
    label = min(points, key=lambda name: abs(raw-points[name]))
    if abs(raw-points[label]) > effective:
        return None, 'transition'
    return {'upper': -1, 'middle': 0, 'lower': 1}[label], label

@dataclass
class ChannelMap:
    kind: str
    points: dict
    deadzone: float = 0
    tolerance: float = 80

    def evaluate(self, raw):
        if self.kind == 'axis':
            return normalize_axis(raw, self.points['rest'], self.points['positive'],
                                  self.points['negative'], self.deadzone), 'axis'
        return normalize_switch(raw, self.points, self.tolerance)

def build_maps(document, deadzone, throttle_deadzone, steering_deadzone, tolerance,
               throttle_channel=3, steering_channel=4):
    if document.get('schema_version') != 1 or not isinstance(document.get('channels'), dict):
        raise ValueError('JSON不是版本1的通道校准记录')
    maps, warnings = {}, []
    if not document.get('session_finished', False):
        warnings.append('采集流程未全部结束；仅使用各自ready=true且采样完整的通道。')
    for key, record in document['channels'].items():
        try:
            channel = int(key)
            if not 1 <= channel <= 18 or not isinstance(record, dict):
                raise ValueError('通道号或记录不合法')
            if record.get('ready') is not True:
                warnings.append(f'CH{channel}: 未完成有效校准')
                continue
            samples = record.get('samples', {})
            if not isinstance(samples, dict):
                raise ValueError('samples格式不合法')
            points = {label: finite_number(sample['median']) for label,sample in samples.items()}
            limit = 1 if channel >= 17 else 2047
            if any(not 0 <= value <= limit for value in points.values()):
                raise ValueError('校准数值超出通道范围')
            if channel in (3,4):
                positive, negative = ('forward','backward') if channel == 3 else ('left','right')
                axis = {'rest': points['rest'], 'positive': points[positive], 'negative': points[negative]}
                zone = throttle_deadzone if channel == throttle_channel else steering_deadzone if channel == steering_channel else deadzone
                mapping = ChannelMap('axis', axis, zone)
                mapping.evaluate(axis['rest'])
            elif 'rest' in points and {'positive','negative'}.issubset(points):
                zone = throttle_deadzone if channel == throttle_channel else steering_deadzone if channel == steering_channel else deadzone
                mapping = ChannelMap('axis', points, zone)
                mapping.evaluate(points['rest'])
            else:
                if channel in (5,8) and 'middle' not in points:
                    raise ValueError('三挡拨杆缺少中挡采样')
                mapping = ChannelMap('switch', points, tolerance=tolerance)
                mapping.evaluate(next(iter(points.values())))
            maps[channel] = mapping
        except (ValueError, KeyError, TypeError, AttributeError, StopIteration) as exc:
            warnings.append(f'CH{key}: 不使用该记录：{exc}')
    return maps, warnings

def choose_calibration(path):
    if path:
        return path.expanduser().resolve()
    files = list(Path(__file__).resolve().parent.glob('rc_calibration_*.json'))
    if not files:
        raise ValueError('没有校准JSON，请用 --calibration 指定文件')
    return max(files, key=lambda file: file.stat().st_mtime)

def make_rows(channels, maps, frame, fresh, descriptions):
    rows = []
    for channel in channels:
        raw = frame.channels[channel-1] if fresh else None
        mapping = maps.get(channel)
        if not mapping:
            normalized, state, description = None, '未校准', ''
        elif not fresh:
            normalized = 0.0 if mapping.kind == 'axis' else None
            state, description = '信号无效', ''
        else:
            normalized, label = mapping.evaluate(raw)
            state = POSITION_NAMES[label]
            meaning = descriptions.get(f'CH{channel}', MAPPING.get(f'CH{channel}', ''))
            description = meaning.get(label, '') if isinstance(meaning,dict) else str(meaning)
        rows.append({'channel':channel, 'raw':raw, 'normalized':normalized,
                     'state':state, 'description':description})
    return rows

def run(receiver, maps, document, args):
    start = time.monotonic()
    clear = sys.stdout.isatty() and not args.no_clear
    descriptions = document.get('intended_mapping', {})
    if not isinstance(descriptions,dict):
        descriptions = {}
    while args.seconds == 0 or time.monotonic()-start < args.seconds:
        tick = time.monotonic()
        receiver.check()
        frames = receiver.snapshot()
        latest = frames[-1] if frames else None
        fresh = bool(latest and latest.healthy and tick-latest.timestamp <= args.timeout)
        rows = make_rows(args.channels, maps, latest, fresh, descriptions)
        axes = {row['channel']:row['normalized'] for row in rows}
        throttle = axes.get(3)
        steering = axes.get(4)
        stats = receiver.stats()
        text = [f'实时归一化 {datetime.now().strftime("%H:%M:%S")}  {"在线" if fresh else "信号无效"}',
                '只读显示：无ROS发布、无CAN/串口数据发送。',
                f'校准文件：{args.calibration.name}',
                f'油门死区={args.throttle_deadzone:g} 方向死区={args.steering_deadzone:g}（原始计数）',
                '正方向：油门向前 +1；方向向左 +1。三挡：上 -1，中 0，下 +1。',
                f'油门={throttle:+.3f}' if throttle is not None else '油门=未校准/未选择',
                f'方向={steering:+.3f}' if steering is not None else '方向=未校准/未选择',
                '通道  原始值  归一化       状态          功能']
        for row in rows:
            raw = '--' if row['raw'] is None else str(row['raw'])
            normalized = '--' if row['normalized'] is None else f'{row["normalized"]:+.3f}'
            text.append(f'CH{row["channel"]:<2}  {raw:>6}  {normalized:>7}   {row["state"]:<10} {row["description"]}')
        text.append(f'有效帧={stats["valid_frames"]}  错误帧候选={stats["bad_candidates"]}')
        if not fresh:
            text.append('信号超过超时或报告失联/错误：连续量显示0，拨杆状态失效，不沿用旧值。')
        print(('\033[2J\033[H' if clear else '') + '\n'.join(text), flush=True)
        time.sleep(max(0, 1/args.hz-(time.monotonic()-tick)))
    print('监视结束；串口将关闭。统计：', receiver.stats())

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', type=Path, help='默认使用脚本目录最新的rc_calibration_*.json')
    parser.add_argument('--port', help='默认使用JSON记录的串口')
    parser.add_argument('--baud', type=int, help='默认使用JSON记录的波特率')
    parser.add_argument('--deadzone', type=float, default=20, help='连续通道死区半宽，原始计数；默认20')
    parser.add_argument('--throttle-deadzone', type=float, help='单独设置CH3死区半宽')
    parser.add_argument('--steering-deadzone', type=float, help='单独设置CH4死区半宽')
    parser.add_argument('--switch-tolerance', type=float, default=80, help='距挡位实测值的允许误差，默认80')
    parser.add_argument('--channels', type=parse_channels, default=list(range(1,19)))
    parser.add_argument('--hz', type=float, default=5, help='显示刷新频率，默认5Hz')
    parser.add_argument('--timeout', type=float, default=.3, help='无新数据超时秒数，默认0.3')
    parser.add_argument('--seconds', type=float, default=0, help='0表示持续运行直到Ctrl+C')
    parser.add_argument('--no-clear', action='store_true', help='追加打印，适合记录日志')
    args = parser.parse_args()
    if args.throttle_deadzone is None:
        args.throttle_deadzone = args.deadzone
    if args.steering_deadzone is None:
        args.steering_deadzone = args.deadzone
    numbers = [args.deadzone,args.throttle_deadzone,args.steering_deadzone,args.switch_tolerance,
               args.hz,args.timeout,args.seconds]
    if any(not math.isfinite(value) for value in numbers):
        parser.error('参数必须是有限数值')
    if min(numbers[:4]) < 0 or not 0 < args.hz <= 50 or args.timeout <= 0 or args.seconds < 0:
        parser.error('死区/容差/时长须非负，刷新频率须在0～50之间，超时须大于0')
    try:
        args.calibration = choose_calibration(args.calibration)
        document = json.loads(args.calibration.read_text(encoding='utf-8'))
        if not isinstance(document,dict):
            raise ValueError('JSON根节点必须为对象')
        maps,warnings = build_maps(document,args.deadzone,args.throttle_deadzone,
                                  args.steering_deadzone,args.switch_tolerance)
        for warning in warnings:
            print('校准提示：'+warning)
        # 用户显式设置死区过大时不悄悄丢弃油门或方向。
        if not {3,4}.issubset(maps):
            raise ValueError('CH3或CH4缺少有效校准，或死区超出行程；请先修正，不能显示可靠的油门/方向')
        args.port = args.port or document.get('port','/dev/rc485')
        args.baud = args.baud or document.get('baud',115200)
        if not isinstance(args.port,str) or not isinstance(args.baud,int) or args.baud <= 0:
            raise ValueError('串口路径或波特率不合法')
        print('可用校准通道：'+','.join(f'CH{ch}' for ch in sorted(maps)))
        with Receiver(args.port,args.baud) as receiver:
            run(receiver,maps,document,args)
    except KeyboardInterrupt:
        print('\n已停止，串口已关闭。')
    except ModuleNotFoundError as exc:
        if exc.name != 'serial':
            raise
        parser.exit(1,'缺少pyserial：python3 -m pip install pyserial\n')
    except (OSError,ValueError,RuntimeError) as exc:
        parser.exit(1,f'失败：{exc}\n确认JSON、参数、串口权限，且没有其他程序占用串口。\n')
    return 0

if __name__ == '__main__':
    raise SystemExit(main())

