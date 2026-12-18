"""One immutable four-camera capture per channel. No control topics or data files."""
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
    from .stereo import PointMatcher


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


def serve(source, output, cancelled=None):
    def reply(**fields):
        write_reply(output, fields)

    try:
        config = json.loads(source.readline(16384))
        model = ArmKinematics()
        if model.reason:
            raise ValueError(model.reason)
        sizes = {name: lens["image_size"] for name, lens in config["intrinsics"].items()}
        colors, joints = capture_views(sizes, cancelled)
        parents = model.camera_parents(joints)
        gray = {name: cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) for name, image in colors.items()}
        matcher = PointMatcher(config, gray, parents)
        origins = {side: parents[side+"_gripper_link"][:3, 3].tolist() for side in ("left", "right")}
        jpeg = {}
        for name in sizes:
            ok, encoded = cv2.imencode(".jpg", colors[name], [cv2.IMWRITE_JPEG_QUALITY, 90])
            if not ok or len(encoded) > 3*1024*1024:
                raise ValueError("测量画面编码失败")
            jpeg[name] = base64.b64encode(encoded).decode("ascii")
        reply(jpeg=jpeg, joints=joints, **origins)
        del colors, jpeg, encoded
    except ValueError as exc:
        reply(error=str(exc) or "无法采集测量画面")
        return
    except (ImportError, OSError):
        reply(error="测量依赖不可用，请检查机器人端 ROS、OpenCV 和 PyAV")
        return
    except (KeyError, TypeError, RuntimeError, cv2.error):
        reply(error="四路采集失败，请检查标定和相机状态")
        return

    # The host closes stdin on expiry or a view/session change. No recapture
    # here: every click in this channel refers to the exact images sent above.
    while line := source.readline(256):
        try:
            camera, u, v = json.loads(line)
            if not isinstance(camera, str) or camera not in sizes:
                raise ValueError("请选择有效的相机画面")
            target = matcher.point(camera, u, v)
            if target.shape != (3,) or not np.isfinite(target).all():
                raise ValueError("无法定位选点")
            reply(target=target.tolist())
        except ValueError as exc:
            reply(error=str(exc) or "无法定位，请换一个点")
        except (TypeError, ArithmeticError, cv2.error):
            reply(error="匹配失败，请换一个点")


if __name__ == "__main__":
    # Bound a stranded process even if a client disappears during acquisition.
    signal.alarm(150)
    cv2.setNumThreads(1)
    with os.fdopen(os.dup(1), "w", encoding="utf-8") as channel:
        os.dup2(2, 1)
        # Only one config line is legal before the first image. EOF (or
        # unexpected extra input) aborts acquisition on view/session changes.
        serve(sys.stdin, channel, lambda: bool(select.select([0], [], [], 0)[0]))
