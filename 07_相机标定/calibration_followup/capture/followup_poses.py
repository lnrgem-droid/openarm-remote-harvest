"""Capture sequences agreed in the calib_02 follow-up task sheet."""
from pathlib import Path

ZERO_LABELS = tuple(
    (f"{prefix}{index:02d}", role)
    for prefix, role in (("L", "left_wrist"), ("R", "right_wrist"))
    for index in range(1, 6)
)
MODES = ("zero-before", "zero-after", "daily", "tool", "mount")


def followup_plan(mode):
    if mode == "mount":
        return "task1_wrist", [
            (label, {"target_camera": role, "usage": "gripper_occlusion",
                     "instruction": f"装好夹爪，在 {label} 预览里确认视野遮挡"})
            for label, role in (("左腕", "left_wrist"), ("右腕", "right_wrist"))
        ]
    if mode == "tool":
        signs = (
            ("L", "left", 8, "左夹爪闭合，距胸前相机约 40–60 cm，让窄片末端和根部清楚入镜"),
            ("R", "right", 6, "让右手四根棒的末端都在胸前图像里"),
        )
        return "task5_tool", [
            (f"{prefix}{index:02d}", {
                "target_camera": "chest",
                "usage": "tool_geometry",
                "subject_arm": side,
                "instruction": hint + ("；换一个腕部朝向" if index > 1 else ""),
            })
            for prefix, side, count, hint in signs
            for index in range(1, count + 1)
        ]
    groups = {"zero-before": "task2_before", "zero-after": "task2_after", "daily": "task2_daily"}
    poses = ZERO_LABELS if mode != "daily" else tuple(
        (label, role) for label, role in ZERO_LABELS if label[-1] in "12"
    )
    return groups[mode], [
        (label, {
            "target_camera": role,
            "board_cameras": ["chest", role],
            "usage": "mount_self_check" if mode == "daily" else "zero_recheck",
            "phase": mode,
            "instruction": f"参照 calib_01 的 {label} 摆姿态，胸前和当前腕部同时看清板",
        })
        for label, role in poses
    ]


def boot_id():
    path = Path("/proc/sys/kernel/random/boot_id")
    return path.read_text(encoding="ascii").strip() if path.is_file() else None
