"""Extract material-coloured visual meshes from TowerCatch's CadQuery GLB export.

The authoring assembly stores each arm and the booster in its own moving frame.
Keep those frames and metres, omitting the outer glTF Y-up presentation rotation.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
import struct

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation


def _transform(node: dict) -> np.ndarray:
    if "matrix" in node:
        return np.asarray(node["matrix"]).reshape(4, 4).T
    result = np.eye(4)
    rotation = Rotation.from_quat(node.get("rotation", [0, 0, 0, 1]))
    result[:3, :3] = rotation.as_matrix() * node.get("scale", [1, 1, 1])
    result[:3, 3] = node.get("translation", [0, 0, 0])
    return result


def _binary_stl(path: Path, triangles: np.ndarray) -> None:
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    keep = lengths > 0
    records = np.zeros(
        keep.sum(),
        dtype=[("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")],
    )
    records["normal"] = normals[keep] / lengths[keep, None]
    records["vertices"] = triangles[keep]
    with path.open("wb") as stream:
        stream.write(b"TowerCatch CAD".ljust(80, b"\0"))
        stream.write(struct.pack("<I", len(records)))
        records.tofile(stream)


def export_demo_meshes(
    glb: Path, directory: Path, *, split_rail_carriages: bool = False
) -> list[dict]:
    """Return body-local binary STLs and sRGB colours, grouped by module and material."""
    glb, directory = Path(glb), Path(directory).resolve()
    if not glb.exists():
        raise FileNotFoundError(f"{glb} is missing. Generate the CAD assembly with cad/assembly.py.")
    raw = glb.read_bytes()
    sha256 = hashlib.sha256(raw).hexdigest()
    source = directory / ("source_compliant.json" if split_rail_carriages else "source.json")
    if source.is_file():
        try:
            cached = json.loads(source.read_text(encoding="utf-8"))
            if cached["sha256"] == sha256 and isinstance(cached["meshes"], list):
                meshes = [
                    {"body": entry["body"], "file": str(directory / entry["file"]), "rgb": entry["rgb"]}
                    for entry in cached["meshes"]
                ]
                if all(Path(mesh["file"]).is_file() for mesh in meshes):
                    return meshes
        except (OSError, ValueError, KeyError, TypeError):
            pass  # Rebuild caches with missing or malformed metadata.
    if struct.unpack_from("<4sII", raw) != (b"glTF", 2, len(raw)):
        raise ValueError(f"Expected a glTF 2.0 binary CAD assembly: {glb}")
    metadata_size, kind = struct.unpack_from("<I4s", raw, 12)
    if kind != b"JSON":
        raise ValueError("Missing glTF JSON chunk")
    doc = json.loads(raw[20 : 20 + metadata_size])
    binary = memoryview(raw)[28 + metadata_size :]

    def accessor(index: int) -> np.ndarray:
        item = doc["accessors"][index]
        view = doc["bufferViews"][item["bufferView"]]
        dtype = np.dtype({5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}[item["componentType"]])
        width = {"SCALAR": 1, "VEC3": 3}[item["type"]]
        return np.ndarray(
            (item["count"], width),
            dtype=dtype,
            buffer=binary,
            offset=view.get("byteOffset", 0) + item.get("byteOffset", 0),
            strides=(view.get("byteStride", width * dtype.itemsize), dtype.itemsize),
        )

    def collect(node: dict, parent: np.ndarray, by_material: dict) -> None:
        placement = parent @ _transform(node)
        if "mesh" in node:
            for primitive in doc["meshes"][node["mesh"]]["primitives"]:
                if primitive.get("mode", 4) != 4:
                    raise ValueError("CAD visual meshes must be triangulated")
                xyz = accessor(primitive["attributes"]["POSITION"])
                faces = accessor(primitive["indices"]).reshape(-1, 3)
                triangles = (xyz @ placement[:3, :3].T + placement[:3, 3])[faces]
                by_material.setdefault(primitive["material"], []).append(triangles)
        for child in node.get("children", []):
            collect(doc["nodes"][child], placement, by_material)

    modules = {
        "tower": "tower",
        "carriage": "carriage",
        "left_arm": "left",
        "right_arm": "right",
        "booster": "rocket",
    }
    directory.mkdir(parents=True, exist_ok=True)
    # Arm STL names are shared by both modes, so only one metadata cache can be valid.
    other_source = directory / ("source.json" if split_rail_carriages else "source_compliant.json")
    other_source.unlink(missing_ok=True)
    meshes = []
    for name, body in modules.items():
        (module,) = (node for node in doc["nodes"] if node.get("name") == name)
        body_groups = {body: {}}
        moving_names = {
            f"{body}_{part}" for part in ("bearing_rail", "entry_guide_ramp", "exit_guide_ramp")
        } if split_rail_carriages and body in ("left", "right") else set()
        # The placement of the top-level module belongs to MuJoCo's rigid body.
        for child in module["children"]:
            node = doc["nodes"][child]
            target = f"rail_{body}" if node.get("name") in moving_names else body
            collect(node, np.eye(4), body_groups.setdefault(target, {}))
        if not body_groups[body]:
            raise ValueError(f"No CAD faces for {body}")
        for target, groups in body_groups.items():
            for material, pieces in sorted(groups.items()):
                path = directory / f"{target}_{material}.stl"
                _binary_stl(path, np.concatenate(pieces))
                color = doc["materials"][material]["pbrMetallicRoughness"]["baseColorFactor"][:3]
                linear = np.array(color)
                srgb = np.where(linear <= 0.0031308, linear * 12.92, 1.055 * linear ** (1 / 2.4) - 0.055)
                meshes.append({"body": target, "file": str(path), "rgb": srgb.tolist()})
    source.write_text(
        json.dumps(
            {
                "source": glb.name,
                "sha256": sha256,
                "mesh_count": len(meshes),
                "frames": "TowerCatch CAD, metres, Z up, moving modules in body-local coordinates",
                "meshes": [
                    {"body": mesh["body"], "file": Path(mesh["file"]).name, "rgb": mesh["rgb"]}
                    for mesh in meshes
                ],
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    return meshes


def write_concrete_apron_png(path: Path) -> Path:
    """Write a tileable concrete apron with mineral aggregate and expansion joints."""
    rng = np.random.default_rng(37)
    size = 512
    coarse = rng.normal(0, 5, (16, 16))
    cells, fraction = np.divmod(np.arange(size), size // len(coarse))
    t = fraction / (size // len(coarse))
    blend = t**2 * (3 - 2 * t)
    next_cells = (cells + 1) % len(coarse)
    rows = (1 - blend[:, None]) * coarse[cells] + blend[:, None] * coarse[next_cells]
    mottling = (1 - blend) * rows[:, cells] + blend * rows[:, next_cells]

    grain = rng.normal(0, 2.2, (size, size))
    aggregate = rng.random((size, size))
    grain[aggregate < 0.045] -= 19  # Dark basalt
    grain[aggregate > 0.965] += 17  # Pale quartz

    seam = np.zeros(size)
    seam[[0, 1, 2, 255, 256, 257]] = -22
    seam[[3, 254, 258, 511]] = 8
    joints = np.where((seam[:, None] < 0) | (seam < 0), -22, np.maximum(seam[:, None], seam))
    pixels = np.array([148, 152, 154]) + (mottling + grain + joints)[..., None]

    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.uint8(np.clip(pixels, 0, 255))).save(path, format="PNG")
    return path
