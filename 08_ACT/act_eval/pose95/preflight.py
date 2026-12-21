"""No IPC, motion token or actuator access. The draft is only a diagnostic snapshot."""
import hashlib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from geometry import finite, Scene

DIGEST = '51b461cec284579cb9a972fcd1fd672a23abd9aaea02cc3b4e708881a355f25c'


def describe(positions=None):
    data = (HERE/'review_fixture.json').read_bytes()
    if hashlib.sha256(data).hexdigest() != DIGEST:
        raise ValueError('本地复核资料摘要不匹配，请重新核验。')
    draft = json.loads(data)
    scene = Scene(draft['scene'])
    q = finite(draft['archived'] if positions is None else positions, (16,)).copy()
    q[[7,15]] /= .044
    if any(x < 0 or x > 1 for x in q[[7,15]]):
        raise ValueError('夹爪读数超界')
    limits = draft['limits']
    lines = ['离线历史姿态，未使用实机当前值' if positions is None else '点击时的双臂反馈快照',
             '使用本机待验收场景 ' + draft['site_sha256'][:12] + '。本次检查不发指令。']
    if limits['clearance_margin_m'] == 0:
        lines.append(f"只读复算 · 停距 {1000*limits['stop_distance_m']:.0f} mm，额外余量为零，不能用于实机放行。")
    # Separate fine mesh diagnostics from the existing production sphere checks.
    from pose95.wrist_diagnostic import evaluate, lines as wrist_lines
    try:
        review = evaluate(q, draft, DIGEST)
        lines.extend(["", *wrist_lines(review)])
    except (ValueError, OSError) as exc:
        lines.append("腕部网格未核实，" + str(exc))
    for label, goal in [('静止起点',q[8:15]), ('第 95 条实测',draft['measured']),
                        ('第 95 条指令',draft['command'])]:
        row = scene.workspace_review(q, goal, limits)
        if label == '静止起点' and row['empty_axes']:
            lines.append('扣除停车余量后无可用空间的轴为 ' + row['empty_axes'])
        lines.append('\n' + label + (' · 工作区越界 ' + row['outside_axes'] if row['outside_axes'] else ' · 工作区内'))
        try:
            scene.sweep(q, goal, limits)
        except ValueError as exc:
            lines.append(str(exc))
        else:
            lines.append('球形包络未发现冲突')
    lines.append('\n仅供定位。未检查实装附件、停机表现或验收记录，不能授权回位。')
    return '\n'.join(lines)
