"""What the simulated cameras look at: a field, its AprilTags, fuel and robots.

Everything is a :class:`Mesh`, colored triangles in WPILib 2027's field frame
(meters, the origin at the center of the field on the floor, +X toward the
blue alliance wall, +Z up). A robot's mesh is in the robot's own frame: +X its
front, +Y its left.

There are two of the field and two of the robot:

- :func:`simple_field` and :func:`simple_robot`: plain boxes, made here, so
  there's a picture with no download.
- :func:`load_model`: FIRST's CAD of the 2026 field and KitBot, as
  AdvantageScope shows them. They're too big to keep in this repo, so they're
  downloaded once (13 MB for both) into ``cache/``, which git ignores.

Only numpy is needed here; :mod:`sim_cameras` does the drawing.
"""

from __future__ import annotations

import hashlib
import io
import json
import logging
import math
import urllib.request
import zipfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
CACHE = HERE / "cache"
MODELS_URL = "https://github.com/Mechanical-Advantage/AdvantageScopeAssets/releases/download/archive-v1/"
FIELD_MODEL = "Field3d_2026FRCFieldV2.zip"
ROBOT_MODEL = "Robot_2026FRCKitBotV2.zip"
MODEL_SHA256 = {
    FIELD_MODEL: "4d5f90415f34d218a75df0a9d6098f331d647949c61196313e5ce5f308122fa4",
    ROBOT_MODEL: "4372672d8781ec37030a69d341d3c02d840d393ea061bc12b7acd03f012aa312",
}
"""Each download's checksum: a file that doesn't match isn't used."""

SMALLEST_PART_M = 0.15
"""CAD parts smaller than this (rivets, nuts, bearings) are left out: half the triangles, and too small to see."""
MODEL_FUEL = "GE-26900: Fuel"
"""The field model's fuel. The fuel in the middle is left out, as the test robots drive there."""
MIDDLE_M = 3.0

FIELD_LENGTH_M = 16.541
FIELD_WIDTH_M = 8.069
FUEL_RADIUS_M = 0.075

CARPET = (62, 62, 66, 255)
GRAY = (150, 150, 155, 255)
RED = (200, 20, 20, 255)
BLUE = (20, 50, 200, 255)
ORANGE = (245, 155, 15, 255)
WHITE = (255, 255, 255, 255)
BLACK = (0, 0, 0, 255)

TAG_SIZE_M = 6.5 * 0.0254
"""An FRC AprilTag's black square, side to side (8 of its little squares)."""
# The 36h11 family's patterns, from AprilRobotics/apriltag (fields/LICENSE-AprilTag.md).
TAG_CODES = [
    0xD7E00984B,
    0xDDA664CA7,
    0xDC4A1C821,
    0xE17B470E9,
    0xEF91D01B1,
    0xF429CDD73,
    0x05DA29225,
    0x1106CBA43,
    0x223BED79D,
    0x21F51213C,
    0x33EB19CA6,
    0x3F76EB0F8,
    0x469A97414,
    0x45DCFE0B0,
    0x4A6465F72,
    0x51801DB96,
    0x5EB946B4E,
    0x68A7CC2EC,
    0x6F0BA2652,
    0x78765559D,
    0x87B83D129,
    0x86CC4A5C5,
    0x8B64DF90F,
    0x9C577B611,
    0xA3810F2F5,
    0xAF4D75B83,
    0xB59A03FEF,
    0xBB1096F85,
    0xD1B92FC76,
    0xD0DD509D2,
    0xE2CFDA160,
    0x2FF497C63,
    0x47240671B,
]
"""Each tag's 36 bits, by ID from 0 (this field's tags are 1 to 32)."""
TAG_BITS = [
    (1, 1),
    (2, 1),
    (3, 1),
    (4, 1),
    (5, 1),
    (2, 2),
    (3, 2),
    (4, 2),
    (3, 3),
    (6, 1),
    (6, 2),
    (6, 3),
    (6, 4),
    (6, 5),
    (5, 2),
    (5, 3),
    (5, 4),
    (4, 3),
    (6, 6),
    (5, 6),
    (4, 6),
    (3, 6),
    (2, 6),
    (5, 5),
    (4, 5),
    (3, 5),
    (4, 4),
    (1, 6),
    (1, 5),
    (1, 4),
    (1, 3),
    (1, 2),
    (2, 5),
    (2, 4),
    (2, 3),
    (3, 4),
]
"""Where each bit goes in the tag's 8 by 8 black square: columns from the left, rows from the top."""

VERTEX = np.dtype([("position", "<f4", 3), ("color", "u1", 4)])


@dataclass
class Mesh:
    """Colored triangles.

    Attributes:
        vertices: the corners, each a position (meters) and a color (red,
            green, blue and opacity, 0 to 255), as :data:`VERTEX`.
        triangles: three corner numbers for each triangle, one after another.
        see_through: how many corner numbers at the end of ``triangles`` are
            see-through parts', to draw last.
    """

    vertices: np.ndarray
    triangles: np.ndarray
    see_through: int = 0


def join(meshes: list[Mesh]) -> Mesh:
    """One mesh from several, their see-through parts at the end.

    >>> both = join([box((0, 0, 0), (1, 1, 1), RED), box((2, 0, 0), (1, 1, 1), BLUE)])
    >>> len(both.vertices), len(both.triangles) // 3
    (16, 24)
    """
    solid, clear, start = [], [], 0
    for mesh in meshes:
        numbers = mesh.triangles + np.uint32(start)
        split = len(numbers) - mesh.see_through
        solid.append(numbers[:split])
        clear.append(numbers[split:])
        start += len(mesh.vertices)
    return Mesh(
        np.concatenate([mesh.vertices for mesh in meshes]),
        np.concatenate(solid + clear),
        sum(len(numbers) for numbers in clear),
    )


def _mesh(positions: np.ndarray, triangles: np.ndarray, color: tuple[int, int, int, int]) -> Mesh:
    vertices = np.empty(len(positions), VERTEX)
    vertices["position"] = positions
    vertices["color"] = color
    triangles = np.asarray(triangles, np.uint32).reshape(-1)
    return Mesh(vertices, triangles, len(triangles) if color[3] < 250 else 0)


def box(center, size, color) -> Mesh:
    """A box: its center and its size along X, Y and Z (meters)."""
    corners = np.array([(x, y, z) for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)])
    sides = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    triangles = [corner for a, b, c, d in sides for corner in (a, b, c, a, c, d)]
    return _mesh(corners * size + center, triangles, color)


def ball(center, radius: float = FUEL_RADIUS_M, color=ORANGE) -> Mesh:
    """A ball: its center and radius (meters)."""
    rings, slices = 8, 12
    down = np.linspace(0, math.pi, rings + 1)[:, None]
    around = np.linspace(0, math.tau, slices, endpoint=False)[None, :]
    x, y = np.sin(down) * np.cos(around), np.sin(down) * np.sin(around)
    points = np.stack([x, y, np.broadcast_to(np.cos(down), x.shape)], -1).reshape(-1, 3)
    triangles = []
    for ring in range(rings):
        for i in range(slices):
            a, b = ring * slices + i, ring * slices + (i + 1) % slices
            triangles += [a, b, b + slices, a, b + slices, a + slices]
    return _mesh(points * radius + center, triangles, color)


def tag_picture(tag_id: int) -> np.ndarray:
    """An AprilTag's 10 by 10 little squares, True where white, from its top left.

    >>> picture = tag_picture(1)
    >>> bool(picture[0].all()), bool(picture[1, 1:9].any())  # a white edge round a black one
    (True, False)
    """
    picture = np.ones((10, 10), bool)
    picture[1:9, 1:9] = False
    for i, (column, row) in enumerate(TAG_BITS):
        picture[row + 1, column + 1] = bool(TAG_CODES[tag_id] >> (35 - i) & 1)
    return picture


def tag_places(
    field_file: Path = HERE / "fields" / "2026-rebuilt-welded.json",
) -> list[tuple[int, np.ndarray, np.ndarray]]:
    """Every AprilTag in a WPILib field file: its id, which way it's turned (3 by 3) and its middle (meters)."""
    places = []
    for tag in json.loads(field_file.read_text())["field-tags"]:
        where, q = tag["pose"]["translation"], tag["pose"]["rotation"]["quaternion"]
        middle = np.array([where["x"], where["y"], where["z"]])
        places.append((tag["ID"], _turned(q["X"], q["Y"], q["Z"], q["W"]), middle))
    return places


def load_tags() -> Mesh:
    """Every AprilTag, drawn in its place on the field."""
    tags = []
    for tag_id, turn, middle in tag_places():
        picture = tag_picture(tag_id)
        edges = (np.arange(11) - 5) * TAG_SIZE_M / 8
        for white in (True, False):
            rows, columns = np.nonzero(picture == white)
            # A tag faces its own +X: seen from the front, its +Y is to the right and its +Z up.
            # It's drawn 1 cm in front of its place, so the panel it's on doesn't cover it.
            corners = [
                np.stack([np.full(len(rows), 0.01), edges[columns + across], -edges[rows + down]], -1)
                for across, down in ((0, 0), (1, 0), (1, 1), (0, 1))
            ]
            points = np.stack(corners, 1).reshape(-1, 3) @ turn.T + middle
            squares = np.arange(len(rows))[:, None] * 4 + np.array([0, 1, 2, 0, 2, 3])
            tags.append(_mesh(points, squares, WHITE if white else BLACK))
    return join(tags)


def simple_field() -> Mesh:
    """A plain field: carpet, walls and the two hubs, as boxes."""
    length, width = FIELD_LENGTH_M, FIELD_WIDTH_M
    parts = [box((0, 0, -0.01), (length, width, 0.02), CARPET), box((0, 0, 0), (0.05, width, 0.01), WHITE)]
    for side in (-1, 1):
        alliance = BLUE if side > 0 else RED
        parts += [
            box((0, side * width / 2, 0.25), (length, 0.05, 0.5), GRAY),
            box((side * length / 2, 0, 1.0), (0.05, width, 2.0), GRAY),
            box((side * (length / 2 - 0.05), 0, 1.0), (0.05, width, 0.15), alliance),
            box((side * 3.64, 0, 0.9), (1.19, 1.19, 1.8), alliance),
        ]
    return join(parts)


def simple_robot() -> Mesh:
    """A plain robot: bumpers and a box on top, with a white front."""
    return join(
        [
            box((0, 0, 0.12), (0.85, 0.75, 0.13), BLUE),
            box((0, 0, 0.35), (0.6, 0.55, 0.4), GRAY),
            box((0.3, 0, 0.4), (0.02, 0.4, 0.1), WHITE),
        ]
    )


def load_model(name: str) -> Mesh:
    """The CAD model in the download ``name`` (:data:`FIELD_MODEL` or :data:`ROBOT_MODEL`), downloaded if it isn't yet.

    Raises:
        OSError: it couldn't be downloaded.
        ValueError: the download isn't the file expected.
    """
    files = zipfile.ZipFile(io.BytesIO(_download(name)))
    config = json.loads(files.read("config.json"))
    turn = np.eye(3)
    for step in config["rotations"]:
        turn = _turned_about(step["axis"], math.radians(step["degrees"])) @ turn
    middle = MIDDLE_M if name == FIELD_MODEL else 0.0
    return read_glb(files.read("model.glb"), turn, np.array(config.get("position", (0, 0, 0))), middle)


def _download(name: str) -> bytes:
    """The file's bytes, from ``cache/`` or else the internet (then kept in ``cache/``)."""
    kept = CACHE / name
    if kept.is_file():
        data = kept.read_bytes()
        if hashlib.sha256(data).hexdigest() == MODEL_SHA256[name]:
            return data
    logging.info("DashTest cameras: downloading %s (once)", name)
    with urllib.request.urlopen(MODELS_URL + name, timeout=30) as answer:
        data = answer.read()
    if hashlib.sha256(data).hexdigest() != MODEL_SHA256[name]:
        raise ValueError(f"{name} isn't the file expected (its checksum is different)")
    CACHE.mkdir(exist_ok=True)
    unfinished = kept.with_suffix(".part")
    unfinished.write_bytes(data)
    unfinished.replace(kept)
    return data


def read_glb(data: bytes, turn: np.ndarray, move: np.ndarray, empty_middle_m: float = 0.0) -> Mesh:
    """The parts of a GLB file (binary glTF 2.0), each in its material's plain color.

    It reads what CAD exports use: triangles, one color per material, no
    pictures. Parts under :data:`SMALLEST_PART_M` are left out.

    Args:
        data: the file.
        turn: how to turn the file's axes into ours (3 by 3).
        move: how far to move it after that (meters).
        empty_middle_m: leave out the model's fuel nearer the middle than this, along X.
    """
    json_length = int.from_bytes(data[12:16], "little")
    file = json.loads(data[20 : 20 + json_length])
    numbers = memoryview(data)[28 + json_length :]
    parts: list[Mesh] = []

    def array(index: int) -> np.ndarray:
        accessor = file["accessors"][index]
        view = file["bufferViews"][accessor["bufferView"]]
        kind = np.dtype({5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}[accessor["componentType"]])
        width = {"SCALAR": 1, "VEC3": 3}[accessor["type"]]
        step = view.get("byteStride", kind.itemsize * width)
        start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
        return np.ndarray((accessor["count"], width), kind, numbers, start, (step, kind.itemsize))

    def add(number: int, placed: np.ndarray) -> None:
        node = file["nodes"][number]
        placed = placed @ _placed(node)
        for part in file["meshes"][node["mesh"]]["primitives"] if "mesh" in node else []:
            points = array(part["attributes"]["POSITION"]) @ placed[:3, :3].T + placed[:3, 3]
            points = points @ turn.T + move
            low, high = points.min(0), points.max(0)
            if np.linalg.norm(high - low) < SMALLEST_PART_M:
                continue
            if node.get("name") == MODEL_FUEL and abs(low[0] + high[0]) / 2 < empty_middle_m:
                continue
            material = file["materials"][part["material"]] if "material" in part else {}
            color = material.get("pbrMetallicRoughness", {}).get("baseColorFactor", (0.6, 0.6, 0.6, 1.0))
            parts.append(_mesh(points, array(part["indices"]), tuple(round(255 * c) for c in color)))
        for child in node.get("children", []):
            add(child, placed)

    for number in file["scenes"][file.get("scene", 0)]["nodes"]:
        add(number, np.eye(4))
    return join(parts)


def _placed(node: dict) -> np.ndarray:
    """A glTF node's place in its parent, as a 4 by 4 matrix."""
    if "matrix" in node:
        return np.array(node["matrix"]).reshape(4, 4).T
    place = np.eye(4)
    place[:3, :3] = _turned(*node.get("rotation", (0, 0, 0, 1))) * node.get("scale", (1, 1, 1))
    place[:3, 3] = node.get("translation", (0, 0, 0))
    return place


def _turned(x: float, y: float, z: float, w: float) -> np.ndarray:
    """A quaternion as a 3 by 3 matrix."""
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _turned_about(axis: str, angle: float) -> np.ndarray:
    """A turn about ``x``, ``y`` or ``z`` (radians) as a 3 by 3 matrix."""
    part = math.sin(angle / 2)
    return _turned(*(part if name == axis else 0.0 for name in "xyz"), math.cos(angle / 2))
