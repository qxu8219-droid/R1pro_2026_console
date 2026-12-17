"""Stream just this SDK's URDF and referenced STL files to the SSH client."""
import json
import pathlib
import re
import sys
import time
import xml.etree.ElementTree as ET

root = pathlib.Path.home() / "galaxea/sdk/r1pro_urdf/share/r1pro_urdf"
xml = (root / "urdf/r1pro_2026.urdf").read_text()
assert len(xml) <= 300000
meshes = {}
for mesh in ET.fromstring(xml).findall("./link/visual/geometry/mesh"):
    name = pathlib.PurePosixPath(mesh.attrib["filename"]).name
    if not re.fullmatch(r"[a-zA-Z_0-9]+\.STL", name):
        raise ValueError("Unsupported mesh")
    path = root / "meshes" / name
    if path.is_symlink() or not path.is_file():
        raise ValueError("Missing mesh")
    meshes[name] = path.stat().st_size
if len(meshes) > 80 or sum(meshes.values()) > 48 * 1024**2 or max(meshes.values()) > 16 * 1024**2:
    raise ValueError("Model exceeds size limits")
print(json.dumps(dict(urdf=xml, sizes=meshes)), flush=True)
for name in meshes:
    # Leave room for the separate telemetry channel on the same SSH connection.
    with (root / "meshes" / name).open("rb") as mesh:
        while chunk := mesh.read(65536):
            sys.stdout.buffer.write(chunk)
            time.sleep(.009)
