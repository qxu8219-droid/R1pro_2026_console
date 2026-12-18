"""One read-only ROS camera over SSH. JSONL camera selection in, base64 JPEG lines out."""

import base64
import json
import os
import shutil
import signal
import subprocess
import sys
from time import monotonic


TOPICS = {
    "head_left": "/hdas/camera_head/left_raw/image_raw_color/compressed",
    "head_right": "/hdas/camera_head/right_raw/image_raw_color/compressed",
    "wrist_left": "/hdas/camera_wrist_left/color/image_raw/compressed",
    "wrist_right": "/hdas/camera_wrist_right/color/image_raw/compressed",
}
LIMIT = 2 * 1024 * 1024
SOI, EOI = b"\xff\xd8", b"\xff\xd9"


def codecs(grid=False):
    # Keep all reference frames in the H.264 decoder. Only subsample the output.
    gst = shutil.which("gst-launch-1.0")
    if gst and os.uname().machine == "aarch64":
        yield [gst, "-q", "fdsrc", "fd=0", "!", "h264parse", "!",
               "nvv4l2decoder", f"drop-frame-interval={15 if grid else 5}", "!", "nvvidconv", "!",
               "video/x-raw,format=I420,width=800,pixel-aspect-ratio=1/1", "!",
               "jpegenc", "quality=72", "!", "fdsink", "fd=1", "sync=false"]
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg:
        yield [ffmpeg, "-nostdin", "-loglevel", "error", "-threads", "1",
               "-flags", "low_delay", "-probesize", "2048", "-analyzeduration", "0",
               "-f", "h264", "-i", "pipe:0", "-filter_threads", "1",
               "-vf", f"fps={2 if grid else 6},scale=800:-2:flags=fast_bilinear",
               "-threads", "1", "-c:v", "mjpeg",
               "-q:v", "5", "-f", "image2pipe", "pipe:1"]


class Decoder:
    """Nonblocking pipes keep EOF, camera switches and disconnects responsive."""

    def __init__(self, grid=False):
        self.options = list(codecs(grid))
        self.proc = None
        self.encoded = bytearray()
        self.decoded = bytearray()
        self.last_frame = 0

    def close(self):
        proc, self.proc = self.proc, None
        if proc:
            proc.stdin.close()
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=.25)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            proc.stdout.close()
        self.encoded.clear()
        self.decoded.clear()

    def start(self):
        while self.options:
            try:
                self.proc = subprocess.Popen(
                    self.options.pop(0), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL, bufsize=0)
            except OSError:
                continue
            os.set_blocking(self.proc.stdin.fileno(), False)
            os.set_blocking(self.proc.stdout.fileno(), False)
            self.last_frame = monotonic()
            return
        # Stay subscribed so a switch to a JPEG camera still works.
        print("No working H.264 decoder (Jetson GStreamer or FFmpeg)", file=sys.stderr)

    def push(self, data):
        if not self.proc and self.options:
            self.start()
        if not self.proc:
            return
        if len(self.encoded) + len(data) > LIMIT:
            self.close()
            return
        self.encoded.extend(data)

    def poll(self):
        if not self.proc:
            return None
        if self.proc.poll() is not None or monotonic() - self.last_frame > 6:
            self.close()
            return None
        try:
            if self.encoded:
                count = self.proc.stdin.write(self.encoded)
                if count:
                    del self.encoded[:count]
            chunk = self.proc.stdout.read(256 * 1024)
        except OSError:
            self.close()
            return None
        if not chunk:
            return None
        self.decoded.extend(chunk)
        # Both encoders emit concatenated JPEGs. A pipe read can split any
        # marker or include several frames. Preserve a trailing partial frame.
        latest = None
        while True:
            start = self.decoded.find(SOI)
            if start < 0:
                del self.decoded[:-1]
                break
            end = self.decoded.find(EOI, start + 2)
            if end < 0:
                if len(self.decoded) > LIMIT:
                    self.close()
                break
            latest = bytes(self.decoded[start:end + 2])
            del self.decoded[:end + 2]
            self.last_frame = monotonic()
        return latest


class Preview:
    def __init__(self, output, grid=False):
        self.grid = grid
        self.output = output
        self.decoder = None
        self.frame = None
        self.pending = b""
        self.sent = -1.

    def reset(self):
        if self.decoder:
            self.decoder.close()
            self.decoder = None
        self.frame = None

    def receive(self, msg):
        if not 4 <= len(msg.data) <= LIMIT:
            return
        data = bytes(msg.data)
        if data.startswith(SOI):
            if data.endswith(EOI):
                if self.decoder:
                    self.reset()
                self.frame = data
        elif data.startswith((b"\0\0\1", b"\0\0\0\1")) or "264" in msg.format:
            if not self.decoder:
                self.decoder = Decoder(self.grid)
            self.decoder.push(data)

    def flush(self):
        if self.decoder:
            self.frame = self.decoder.poll() or self.frame
        now = monotonic()
        if self.pending and now - self.sent > 1:
            # Don't replay a stale queue if the SSH reader stops draining.
            raise BrokenPipeError
        if not self.pending and self.frame and now - self.sent >= 1 / (2 if self.grid else 6):
            self.pending = memoryview(base64.b64encode(self.frame) + b"\n")
            self.sent = now
            self.frame = None
        if self.pending:
            try:
                self.pending = self.pending[os.write(self.output, self.pending):]
            except BlockingIOError:
                pass


def main():
    # Keep library diagnostics off the framing channel, including native logs.
    output = os.dup(1)
    os.dup2(2, 1)
    os.set_blocking(output, False)
    os.set_blocking(0, False)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CompressedImage

    preview = Preview(output)
    node = subscription = selected = None
    commands = b""
    rclpy.init(args=["--ros-args", "--disable-external-lib-logs", "--disable-stdout-logs"],
               signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node("console_camera_" + str(os.getpid()),
                                 enable_rosout=False, start_parameter_services=False)
        while not stopping and rclpy.ok():
            try:
                data = os.read(0, 4096)
                if not data:
                    break
                commands += data
            except BlockingIOError:
                pass
            while b"\n" in commands:
                line, commands = commands.split(b"\n", 1)
                try:
                    request = json.loads(line)
                    camera = request["id"]
                except (ValueError, TypeError, KeyError, RecursionError):
                    continue
                if camera == selected or (camera is not None and
                                          (not isinstance(camera, str) or camera not in TOPICS)):
                    continue
                if subscription:
                    node.destroy_subscription(subscription)
                    subscription = None
                preview.reset()
                preview = Preview(output, grid=request.get("grid") is True)
                selected = camera
                if camera:
                    subscription = node.create_subscription(
                        CompressedImage, TOPICS[camera], preview.receive, qos_profile_sensor_data)
            if len(commands) > 4096:
                break
            preview.flush()
            writing = preview.pending or (preview.decoder and preview.decoder.encoded)
            rclpy.spin_once(node, timeout_sec=.003 if writing else .02)
    except BrokenPipeError:
        pass
    finally:
        preview.reset()
        os.close(output)
        if node:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
