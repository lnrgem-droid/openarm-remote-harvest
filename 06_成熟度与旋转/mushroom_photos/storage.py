"""Keep the external filesystem pinned until the last file has been closed."""
from contextlib import contextmanager
import os
from pathlib import Path
import re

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
