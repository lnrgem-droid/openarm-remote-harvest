"""Lossless, independently seekable Zstandard frames of little-endian uint16 depth."""
import argparse
import ctypes as C
import json
from pathlib import Path


_lib = C.CDLL("libzstd.so.1")
_lib.ZSTD_compressBound.argtypes = [C.c_size_t]
_lib.ZSTD_compressBound.restype = C.c_size_t
_lib.ZSTD_compress.argtypes = [C.c_void_p, C.c_size_t, C.c_void_p, C.c_size_t, C.c_int]
_lib.ZSTD_compress.restype = C.c_size_t
_lib.ZSTD_decompress.argtypes = [C.c_void_p, C.c_size_t, C.c_void_p, C.c_size_t]
_lib.ZSTD_decompress.restype = C.c_size_t
_lib.ZSTD_isError.argtypes = [C.c_size_t]
_lib.ZSTD_isError.restype = C.c_uint


def compress(depth):
    if not depth.flags.c_contiguous:
        depth = depth.copy()
    destination = C.create_string_buffer(_lib.ZSTD_compressBound(depth.nbytes))
    size = _lib.ZSTD_compress(destination, len(destination), depth.ctypes.data, depth.nbytes, 1)
    if _lib.ZSTD_isError(size):
        raise OSError("深度数据无损压缩失败")
    return C.string_at(destination, size)


def read_depth(session, record):
    import numpy as np

    width, height = record["width"], record["height"]
    if (width, height) != (640, 480):
        raise ValueError("深度图分辨率不符合此录像格式")
    with (session / record["depth_file"]).open("rb") as stream:
        stream.seek(record["depth_offset_bytes"])
        source = stream.read(record["depth_nbytes"])
    destination = C.create_string_buffer(width * height * 2)
    size = _lib.ZSTD_decompress(destination, len(destination), source, len(source))
    if _lib.ZSTD_isError(size) or size != len(destination):
        raise OSError("深度记录大小错误或已损坏")
    return np.frombuffer(destination, dtype="<u2").reshape(height, width)


def main():
    import cv2

    parser = argparse.ArgumentParser(description="从成熟度录像导出指定视频帧的 16 位毫米深度 PNG")
    parser.add_argument("session", type=Path)
    parser.add_argument("camera", choices=("left_wrist", "right_wrist", "chest"))
    parser.add_argument("frame", type=int)
    parser.add_argument("png", type=Path)
    args = parser.parse_args()
    if args.frame < 0 or args.png.suffix.lower() != ".png" or args.png.exists():
        parser.error("需要非负帧号和一个新的 .png 路径")
    with (args.session / "frames.jsonl").open(encoding="utf-8") as stream:
        for index, line in enumerate(stream):
            if index == args.frame:
                row = json.loads(line)
                if row["frame_index"] != args.frame:
                    raise ValueError("录像帧索引不连续")
                if not cv2.imwrite(str(args.png), read_depth(args.session, row["cameras"][args.camera])):
                    raise OSError("深度 PNG 写入失败")
                return
    parser.error("录像中没有这个帧号")


if __name__ == "__main__":
    main()
