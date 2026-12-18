"""Read a single synchronized measurement bundle, then exit. No control topics."""
import base64
import json
import os
import select
import signal
import sys
import time

import cv2
import numpy as np

if __package__:
    from .capture import capture_views
    from .kinematics import ArmKinematics


def write_reply(output, fields):
    # The status channel shares this SSH connection. Pace large JPEG replies
    # in 32 KiB slices so telemetry can be delivered between them.
    line = json.dumps(fields, allow_nan=False, separators=(",", ":")) + "\n"
    chunk = 32 * 1024
    for offset in range(0, len(line), chunk):
        if offset:
            time.sleep(.015)
        output.write(line[offset:offset+chunk])
        output.flush()


def _rigid_transform(values):
    raw = np.asarray(values, dtype=object)
    if raw.shape != (4, 4) or any(type(v) not in (float, int) for v in raw.flat):
        raise ValueError
    t = raw.astype(np.float64)
    r = t[:3, :3]
    if (not np.isfinite(t).all() or not np.array_equal(t[3], [0, 0, 0, 1])
            or np.linalg.norm(t[:3, 3]) > 3
            or not np.allclose(r.T @ r, np.eye(3), rtol=0, atol=1e-6)
            or np.linalg.det(r) < 0):
        raise ValueError
    return t


def camera_transforms(config, parents):
    """Map OpenCV optical coordinates to base_link at the instant of exposure."""
    try:
        cameras = {}
        for side in ("left", "right"):
            head, wrist = "head_"+side, "wrist_"+side
            mount = _rigid_transform(config["head_extrinsics"][head]["T_torso4_camera"])
            hand = _rigid_transform(config["wrist_handeye"][wrist]["T_gripper_camera"])
            cameras[head] = _rigid_transform(parents["torso_link4"]) @ mount
            cameras[wrist] = _rigid_transform(parents[side+"_gripper_link"]) @ hand

        stereo = config["head_stereo"]
        relative = _rigid_transform(stereo["T_head_left_head_right"])
        baseline = stereo["baseline_m"]
        if (type(baseline) not in (float, int) or not .08 <= baseline <= .16
                or relative[0, 3] < .95*baseline or relative[2, 2] < .95
                or abs(np.linalg.norm(relative[:3, 3])-baseline) > 1e-6
                or not np.allclose(cameras["head_left"] @ relative, cameras["head_right"],
                                   rtol=0, atol=1e-6)):
            raise ValueError
        return {key: t.tolist() for key, t in cameras.items()}
    except (ValueError, KeyError, TypeError, OverflowError) as exc:
        raise ValueError("相机外参或双目基线无效") from exc


def serve(source, output, cancelled=None):
    try:
        config = json.loads(source.readline(16384))
        model = ArmKinematics()
        if model.reason:
            raise ValueError(model.reason)
        sizes = {name: lens["image_size"] for name, lens in config["intrinsics"].items()}
        colors, joints, captured_at, skew_ms = capture_views(sizes, cancelled)
        parents = model.camera_parents(joints)
        cameras = camera_transforms(config, parents)
        origins = {side: parents[side+"_gripper_link"][:3, 3].tolist() for side in ("left", "right")}
        jpeg = {}
        for name in cameras:
            if cancelled and cancelled():
                return
            if list(colors[name].shape[1::-1]) != sizes[name]:
                raise ValueError("相机分辨率与标定不一致")
            ok, encoded = cv2.imencode(".jpg", colors[name], [cv2.IMWRITE_JPEG_QUALITY, 92])
            if not ok or len(encoded) > 3*1024*1024:
                raise ValueError("测量画面编码失败")
            jpeg[name] = base64.b64encode(encoded).decode("ascii")
        result = dict(jpeg=jpeg, joints=joints, cameras=cameras, capturedAt=captured_at,
                      skewMs=skew_ms, **origins)
    except ValueError as exc:
        result = {"error": str(exc) or "无法采集测量画面"}
    except (ImportError, OSError):
        result = {"error": "测量依赖不可用，请检查机器人端 ROS、OpenCV 和 PyAV"}
    except (KeyError, TypeError, RuntimeError, cv2.error):
        result = {"error": "四路采集失败，请检查标定和相机状态"}
    write_reply(output, result)


if __name__ == "__main__":
    # The desktop owns the bundle once received. There is no click listener.
    signal.alarm(30)
    cv2.setNumThreads(1)
    with os.fdopen(os.dup(1), "w", encoding="utf-8") as channel:
        os.dup2(2, 1)
        serve(sys.stdin, channel, lambda: bool(select.select([0], [], [], 0)[0]))
