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


def export_demo_meshes(glb: Path, directory: Path) -> list[dict]:
    """Return body-local binary STLs and sRGB colours, grouped by module and material."""
    glb, directory = Path(glb), Path(directory).resolve()
    if not glb.exists():
        raise FileNotFoundError(f"{glb} is missing. Generate the CAD assembly with cad/assembly.py.")
    raw = glb.read_bytes()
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
    meshes = []
    for name, body in modules.items():
        (module,) = (node for node in doc["nodes"] if node.get("name") == name)
        groups = {}
        # The placement of the top-level module belongs to MuJoCo's rigid body.
        for child in module["children"]:
            collect(doc["nodes"][child], np.eye(4), groups)
        if not groups:
            raise ValueError(f"No CAD faces for {body}")
        for material, pieces in sorted(groups.items()):
            path = directory / f"{body}_{material}.stl"
            _binary_stl(path, np.concatenate(pieces))
            color = doc["materials"][material]["pbrMetallicRoughness"]["baseColorFactor"][:3]
            linear = np.array(color)
            srgb = np.where(linear <= 0.0031308, linear * 12.92, 1.055 * linear ** (1 / 2.4) - 0.055)
            meshes.append({"body": body, "file": str(path), "rgb": srgb.tolist()})
    (directory / "source.json").write_text(
        json.dumps(
            {
                "source": glb.name,
                "sha256": hashlib.sha256(raw).hexdigest(),
                "mesh_count": len(meshes),
                "frames": "TowerCatch CAD, metres, Z up, moving modules in body-local coordinates",
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    return meshes
