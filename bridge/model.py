"""Stream just this SDK's URDF and referenced STL files to the SSH client."""
import json
import pathlib
import re
import sys
import time
import xml.etree.ElementTree as ET

if __package__:
    from .sdk_model import read_sdk_model


def stream_model():
    source, xml = read_sdk_model()
    mesh_dir = source.parent.parent / "meshes"
    meshes = {}
    for mesh in ET.fromstring(xml).findall("./link/visual/geometry/mesh"):
        name = pathlib.PurePosixPath(mesh.attrib["filename"]).name
        if not re.fullmatch(r"[a-zA-Z_0-9]+\.STL", name):
            raise ValueError("Unsupported mesh")
        path = mesh_dir / name
        if path.is_symlink() or not path.is_file():
            raise ValueError("Missing mesh")
        meshes[name] = path.stat().st_size
    if not meshes or len(meshes) > 80 or sum(meshes.values()) > 48 * 1024**2 or max(meshes.values()) > 16 * 1024**2:
        raise ValueError("Missing model or model exceeds size limits")
    print(json.dumps(dict(urdf=xml, sizes=meshes)), flush=True)
    for name in meshes:
        # Leave room for the separate telemetry channel on the same SSH connection.
        with (mesh_dir / name).open("rb") as mesh:
            while chunk := mesh.read(65536):
                sys.stdout.buffer.write(chunk)
                time.sleep(.009)


if __name__ == "__main__":
    stream_model()
