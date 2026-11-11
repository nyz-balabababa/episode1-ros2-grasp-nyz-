"""Import the manufacturer's actual URDF; never substitute a different robot.

The archive has no redistribution license. Keep its assets outside version control.
Only members required by the URDF are extracted (no archive path traversal).
"""
import argparse
import hashlib
import json
from pathlib import Path
import urllib.request
import zipfile
import xml.etree.ElementTree as ET

URL = "https://enpeicv.com/files/ros2/student_ros.zip"


def import_archive(archive, destination):
    destination = Path(destination).resolve()
    destination.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(archive) as z:
        candidates = [n for n in z.namelist() if n.endswith("/episode1_urdf_1113.urdf")]
        if len(candidates) != 1:
            raise ValueError("Expected exactly one manufacturer Episode1 URDF")
        raw = z.read(candidates[0])
        root = ET.fromstring(raw)
        records = {}
        for mesh in root.findall(".//mesh"):
            original = mesh.attrib["filename"]
            relative = original.split("episode1_urdf_1113/", 1)[-1]
            matches = [n for n in z.namelist() if n.endswith("/episode1_urdf_1113/" + relative)]
            if len(matches) != 1:
                raise ValueError(f"Missing or ambiguous mesh: {original}")
            content = z.read(matches[0])
            # visual/collision may share names; preserve the subdirectory.
            output = destination / relative
            if not output.resolve().is_relative_to(destination):
                raise ValueError("Unsafe asset path")
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_bytes(content)
            records[relative] = hashlib.sha256(content).hexdigest()
            mesh.set("filename", relative)
        ET.indent(root)
        ET.ElementTree(root).write(destination / "episode1.urdf", encoding="utf-8", xml_declaration=True)
        manifest = {"source": URL, "archive_sha256": hashlib.sha256(Path(archive).read_bytes()).hexdigest(),
                    "original_urdf_sha256": hashlib.sha256(raw).hexdigest(), "meshes": records,
                    "license": "No redistribution license found; download from manufacturer",
                    "limitations": ["Factory URDF has no gripper", "Factory effort/velocity limits are zero",
                                    "Simulation actuator/contact settings are assumptions, not hardware calibration"]}
        (destination / "provenance.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return destination / "episode1.urdf"


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    archive = args.archive
    if archive is None:
        args.output.mkdir(parents=True, exist_ok=True)
        archive = args.output / "student_ros.zip"
        urllib.request.urlretrieve(URL, archive)
    print(import_archive(archive, args.output))


if __name__ == "__main__":
    main()
