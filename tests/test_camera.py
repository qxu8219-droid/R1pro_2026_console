"""Offline preview rate checks. Do not launch codecs, ROS or a device connection."""
import base64
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from bridge.camera import Preview, codecs


class PreviewTest(unittest.TestCase):
    def test_regular_and_grid_rate_limits(self):
        for grid, expected in ((False, [0, 1, 2, 3]), (True, [0, 3])):
            frames = []
            preview = Preview(1, grid=grid)

            def send(fd, data):
                frames.append(base64.b64decode(data)[2])
                return len(data)

            with patch('bridge.camera.os.write', send), patch(
                    'bridge.camera.monotonic', side_effect=[0., .18, .36, .54]):
                for n in range(4):
                    preview.receive(SimpleNamespace(data=b'\xff\xd8'+bytes([n])+b'\xff\xd9'))
                    preview.flush()
            self.assertEqual(frames, expected)

    def test_grid_decodes_fewer_frames_for_h264_on_both_backends(self):
        with patch('bridge.camera.os.uname', return_value=SimpleNamespace(machine='aarch64'), create=True), patch(
                'bridge.camera.shutil.which', side_effect=lambda name: name):
            gst, ffmpeg = codecs(grid=True)
            self.assertIn('drop-frame-interval=15', gst)
            self.assertIn('fps=2,', ffmpeg[ffmpeg.index('-vf')+1])
            gst, ffmpeg = codecs()
            self.assertIn('drop-frame-interval=5', gst)
            self.assertIn('fps=6,', ffmpeg[ffmpeg.index('-vf')+1])
