"""Keep the external filesystem pinned until the last file has been closed."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import shutil
import tempfile

import cv2

PHOTO_DISK = Path("/dev/disk/by-uuid/EXAMPLE-DISK")
PHOTO_DIRECTORY = "成熟度拍摄"
PHOTO_DISK_ERROR = "请连接并挂载 Jetson 外接硬盘「DATA_DISK」，确认硬盘可写"


def disk_mount(device):
    # Match the filesystem identity, including when the desktop appends a
    # number to the mount point. An empty /media directory is not a mount.
    try:
        disk = device.stat().st_rdev
        device_id = f"{os.major(disk)}:{os.minor(disk)}"
        for line in Path("/proc/self/mountinfo").read_text().splitlines():
            fields = line.split()
            if fields[2] == device_id and fields[3] == "/" and "rw" in fields[5].split(","):
                mount = Path(re.sub(r"\\([0-7]{3})", lambda match: chr(int(match[1], 8)), fields[4]))
                if mount.stat().st_dev == disk and os.access(mount, os.W_OK):
                    return mount, disk
    except OSError:
        pass
    raise RuntimeError(PHOTO_DISK_ERROR)


@contextmanager
def output_directory(override):
    if override is not None:
        override.mkdir(parents=True, exist_ok=True)
        yield override, override
        return

    mount, disk = disk_mount(PHOTO_DISK)
    try:
        fd = os.open(mount, os.O_RDONLY | os.O_DIRECTORY)
    except OSError as exc:
        raise RuntimeError(PHOTO_DISK_ERROR) from exc
    try:
        if os.fstat(fd).st_dev != disk:
            raise RuntimeError(PHOTO_DISK_ERROR)
        # Pin the mount during the entire write so unplugging cannot redirect
        # the sample into an identically named directory on the internal drive.
        parent = Path(f"/proc/self/fd/{fd}") / PHOTO_DIRECTORY
        parent.mkdir(exist_ok=True)
        if parent.is_symlink() or parent.stat().st_dev != disk:
            raise RuntimeError("「成熟度拍摄」目录不在DATA_DISK硬盘上")
        yield parent, mount / PHOTO_DIRECTORY
    finally:
        os.close(fd)


def write_bytes(path, payload):
    with path.open("xb") as out:
        out.write(payload)
        out.flush()
        os.fsync(out.fileno())


def stick_folder(number):
    return f"菌棒_{number:04d}"


def checked_folder(parent, number, *, new=False):
    folder = parent / stick_folder(number)
    if new:
        folder.mkdir()
    if folder.is_symlink() or not folder.is_dir() or folder.stat().st_dev != parent.stat().st_dev:
        raise RuntimeError("菌棒文件夹异常，请检查采集硬盘")
    return folder


def current_stick(output):
    """Resume the highest numbered stick. Ignore older ungrouped photos and unfinished writes."""
    with output_directory(output) as (parent, _):
        ids = (int(m[1]) for p in parent.iterdir()
               if (m := re.fullmatch(r"菌棒_([0-9]{4,})", p.name)) and p.name == stick_folder(int(m[1])))
        number = max(ids, default=0)
        if not number:
            return {"id": 1, "groups": 0}
        folder = checked_folder(parent, number)
        groups = (int(m[1]) for p in folder.iterdir()
                  if (m := re.match(r"第([0-9]+)组_", p.name)) and p.is_dir())
        return {"id": number, "groups": max(groups, default=0)}


def advance_stick(output, current):
    number = current["id"] + 1
    with output_directory(output) as (parent, _):
        # Creating the destination also remembers a switch before the first shot.
        checked_folder(parent, number, new=True)
    return {"id": number, "groups": 0}


def save_group(output, stick, name, metadata, views):
    """Publish the group only after every image and both measured arms are on disk."""
    number, index = stick["id"], stick["groups"] + 1
    metadata.update(stick_id=number, group_index=index)
    name = f"第{index:03d}组_{name}"
    with output_directory(output) as (parent, display):
        stage = Path(tempfile.mkdtemp(prefix=".writing-", dir=parent))
        try:
            for role, pictures in views:
                for kind, picture in pictures.items():
                    filename = f"{role}_{kind}.png"
                    ok, png = cv2.imencode(".png", picture, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                    if not ok:
                        raise OSError("图像编码失败 " + filename)
                    write_bytes(stage / filename, png)
                    metadata["cameras"][role][kind + "_snapshot"] = filename
            payload = json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
            write_bytes(stage / "joints.json", payload.encode())
            folder = checked_folder(parent, number, new=not (parent / stick_folder(number)).exists())
            stage.rename(folder / name)
        finally:
            if stage.exists():
                shutil.rmtree(stage)
    return display / folder.name / name
