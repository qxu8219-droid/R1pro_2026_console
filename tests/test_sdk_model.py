"""No device files or vendor assets. Both variants below are synthetic."""
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from bridge.kinematics import ArmKinematics
from bridge.model import stream_model
from bridge.sdk_model import read_sdk_model, SDKModelError


class SDKModelTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        home = Path(tmp.name)
        self.hardware = home / "hardware.json"
        root = home / "galaxea/sdk/r1pro_urdf/share/r1pro_urdf"
        self.models = root / "urdf"
        self.models.mkdir(parents=True)
        meshes = root / "meshes"
        meshes.mkdir()
        for ecu, name in (("E3", "r1pro_2026.urdf"), ("E4", "r1pro.urdf")):
            xml = (f'<robot name="sample"><link name="{ecu}"><visual><geometry>'
                   f'<mesh filename="{ecu}.STL"/></geometry></visual></link></robot>')
            (self.models / name).write_text(xml, encoding="utf-8")
            (meshes / (ecu + ".STL")).write_bytes(ecu.encode())
        for context in (patch("pathlib.Path.home", return_value=home),
                        patch("bridge.sdk_model._SDK_HARDWARE", self.hardware)):
            context.start()
            self.addCleanup(context.stop)

    def select(self, ecu):
        self.hardware.write_text(json.dumps({"R1-PRO": {"ECU": ecu}}), encoding="utf-8")

    def test_both_viewer_and_solver_use_selected_variant(self):
        for ecu, name in (("E3", "r1pro_2026.urdf"), ("E4", "r1pro.urdf")):
            with self.subTest(ecu=ecu):
                self.select(ecu)
                source, xml = read_sdk_model()
                self.assertEqual(source, self.models / name)
                self.assertIn(f'name="{ecu}"', xml)
                with patch("bridge.kinematics._ik_xml.fromstring", side_effect=ValueError) as parse:
                    ArmKinematics()
                    parse.assert_called_once_with(xml)
                output = io.TextIOWrapper(io.BytesIO(), encoding="utf-8")
                with patch("sys.stdout", output), patch("time.sleep"):
                    stream_model()
                header, data = output.buffer.getvalue().split(b"\n", 1)
                self.assertEqual(json.loads(header), {"urdf": xml, "sizes": {ecu + ".STL": 2}})
                self.assertEqual(data, ecu.encode())
                output.close()

    def assert_unavailable(self):
        with self.assertRaises(SDKModelError):
            read_sdk_model()
        with self.assertRaises(SDKModelError):
            stream_model()
        solver = ArmKinematics()
        self.assertTrue(solver.reason)
        self.assertEqual(solver.limits, {})
        with self.assertRaises(ValueError):
            solver.solve("left", [0.] * 7, "x", 1, [0.] * 4)

    def test_unknown_or_ambiguous_hardware_never_falls_back(self):
        self.assert_unavailable()
        for raw in (
            b"{", b"[]", b'{"R1-PRO":{}}', b'{"R1-LITE":{"ECU":"E3"}}',
            b'{"R1-PRO":{"ECU":"E3","ECU":"E4"}}', b'{"R1-PRO":{"ECU":"E4"}}' + b" " * 70000,
        ):
            self.hardware.write_bytes(raw)
            self.assert_unavailable()
        for ecu in ("E5", "", "e3", "../r1pro", None, 4, [], {}):
            self.select(ecu)
            self.assert_unavailable()

    def test_matching_file_is_required(self):
        self.select("E4")
        selected = self.models / "r1pro.urdf"
        for raw in (b"x" * 262145, b"<!DOCTYPE robot><robot/>", b"\0", b"\xff"):
            selected.write_bytes(raw)
            self.assert_unavailable()
        selected.unlink()
        self.assert_unavailable()


if __name__ == "__main__":
    unittest.main()
