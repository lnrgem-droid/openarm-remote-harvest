"""Post-process one stationary, rigidly mounted chest RGB-D stream. No ROS or actuator access."""
import json
from pathlib import Path
import cv2
import numpy as np
from depth_codec import read_depth


def calibration(meta):
    camera = meta["cameras"]["chest"]
    if camera["serial"] != "CHEST_SERIAL_EXAMPLE" or (meta["width"], meta["height"]) != (640, 480):
        raise ValueError("没有匹配这台胸前相机的内参")
    # Jetson openarm_calibration/calib_02/intrinsics/97479fad9cc4.json, color 640 x 480.
    return (np.array([[367.781006, 0., 316.766479], [0., 367.731201, 242.087463], [0., 0., 1.]]),
            np.array([-.0321694091, .0356936231, .0001115149, -.0002134312, -.0125141488]))


def motion(a, b, depth, K, dist):
    points = cv2.goodFeaturesToTrack(a, 210, .008, 8, blockSize=5)
    if points is None or len(points) < 18:
        return None
    options = dict(winSize=(17, 17), maxLevel=3,
                   criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 16, .03))
    tracked, good, err = cv2.calcOpticalFlowPyrLK(a, b, points, None, **options)
    reverse, back, _ = cv2.calcOpticalFlowPyrLK(b, a, tracked, None, **options)
    p = points[:, 0] * 2 + .5
    q = tracked[:, 0] * 2 + .5
    keep = (good[:, 0].astype(bool) & back[:, 0].astype(bool) & (err[:, 0] < 32)
            & (np.linalg.norm(reverse[:, 0] - points[:, 0], axis=1) < .85)
            & (q[:, 0] > 4) & (q[:, 1] > 4) & (q[:, 0] < 636) & (q[:, 1] < 476))
    p, q = p[keep], q[keep]
    if len(p) < 15:
        return None
    x, y = p.astype(np.int32).T
    z = depth[y, x] * .001
    usable = (z > .12) & (z < 3.5)
    p, q, z = p[usable], q[usable], z[usable]
    if len(p) < 12:
        return None
    xy = cv2.undistortPoints(p[:, None], K, dist)[:, 0]
    xyz = np.column_stack((xy, np.ones(len(z)))) * z[:, None]
    ok, rv, tv, inliers = cv2.solvePnPRansac(xyz, q, K, dist, iterationsCount=80,
        reprojectionError=2.4, confidence=.995, flags=cv2.SOLVEPNP_EPNP)
    if not ok or len(inliers) < max(12, .45 * len(z)):
        return None
    i = inliers.ravel()
    if np.ptp(p[i, 0]) < 110 or np.ptp(p[i, 1]) < 70:
        return None
    rv, tv = cv2.solvePnPRefineLM(xyz[i], q[i], K, dist, rv, tv)
    delta = (-cv2.Rodrigues(rv)[0].T @ tv).ravel()
    flow = np.median((p[i] - q[i]) * z[i, None] / np.diag(K)[:2], axis=0)
    return dict(delta=delta.tolist(), rot=rv.ravel().tolist(), n=len(i), flow=flow.tolist())


def samples(path, meta, stride=6):
    K, dist = calibration(meta)
    video = cv2.VideoCapture(str(path / meta["cameras"]["chest"]["rgb_video"]),
                             cv2.CAP_FFMPEG, [cv2.CAP_PROP_FORMAT, -1])
    if not video.isOpened():
        raise OSError("打不开胸前视频")
    last = None
    last_index = -stride
    try:
        with (path / "frames.jsonl").open() as f:
            for i, line in enumerate(f):
                if not video.grab():
                    raise ValueError("录像帧数不匹配")
                if i - last_index < stride and i + 1 != meta["video_frames"]:
                    continue
                row = json.loads(line)
                if row["repeated_from"] is not None:
                    continue
                ok, packet = video.retrieve()
                if not ok:
                    raise ValueError("无法读取 MJPEG 视频帧")
                gray = cv2.imdecode(packet, cv2.IMREAD_REDUCED_GRAYSCALE_2)
                if gray is None or gray.shape != (240, 320):
                    raise ValueError("图像尺寸错误")
                camera = row["cameras"]["chest"]
                item = dict(index=i, ns=row["chest_host_monotonic_ns"])
                if last is not None:
                    item["motion"] = motion(last, gray, read_depth(path, previous), K, dist)
                yield item
                previous, last, last_index = camera, gray, i
    finally:
        video.release()
    if i + 1 != meta["video_frames"]:
        raise ValueError("时间索引不完整")
