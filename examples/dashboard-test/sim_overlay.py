"""Drawing on the pretend cameras' pictures (simulation only): text, and boxes round AprilTags.

A vision program such as PhotonVision streams its camera's picture with what it
found drawn on it. :class:`TagFinder` plays that. It doesn't search the picture:
it knows where every tag is, so it looks there, and boxes a tag only if its black
and white squares can be made out. One that's hidden, edge-on or too far away
isn't boxed, as with a real one.

Pictures are rows from the top, each pixel blue, green, red.
"""

from __future__ import annotations

import numpy as np

import field_scene

BOX_COLOR = (60, 230, 60)
TEXT_COLOR = (0, 220, 255)
_ALIKE = 0.8
"""How well a tag's squares must match the picture, from 0 (not at all) to 1 (exactly)."""
_SMALLEST_PX = 10
"""A tag whose sides are shorter than one pixel a square can't be read."""

_CHARACTERS = {
    "0": "###|# #|# #|# #|###",
    "1": " # |## | # | # |###",
    "2": "###|  #|###|#  |###",
    "3": "###|  #|###|  #|###",
    "4": "# #|# #|###|  #|  #",
    "5": "###|#  |###|  #|###",
    "6": "###|#  |###|# #|###",
    "7": "###|  #|  #|  #|  #",
    "8": "###|# #|###|# #|###",
    "9": "###|# #|###|  #|###",
    ".": "   |   |   |   | # ",
}


def write(
    picture: np.ndarray, text: str, x: int = 0, y: int = 0, color: tuple[int, int, int] = (255, 255, 255)
) -> None:
    """Write digits and dots on black, the text's top left corner ``x`` pixels across and ``y`` down."""
    letters = [np.array([[dot == "#" for dot in row] + [False] for row in _CHARACTERS[c].split("|")]) for c in text]
    dots = np.pad(np.concatenate(letters, axis=1), ((1, 1), (1, 0)))
    dot = max(picture.shape[0] // 120, 1)
    x, y = max(x, 0), max(y, 0)
    big = np.kron(dots, np.ones((dot, dot), bool))[: max(picture.shape[0] - y, 0), : max(picture.shape[1] - x, 0)]
    picture[y : y + big.shape[0], x : x + big.shape[1]] = np.where(big[..., None], color, 0)


class TagFinder:
    """Finds the field's AprilTags in a camera's picture."""

    def __init__(self) -> None:
        places = field_scene.tag_places()
        self._ids = [tag_id for tag_id, _, _ in places]
        self._squares = np.array([field_scene.tag_picture(tag_id) for tag_id in self._ids], bool)
        half = field_scene.TAG_SIZE_M / 2
        middles = (np.arange(10) - 4.5) * field_scene.TAG_SIZE_M / 8
        # On a tag, seen from its front: +Y is to the right, +Z up. It's drawn 1 cm out.
        corners = np.array(
            [(0.01, across, up) for across, up in ((-half, half), (half, half), (half, -half), (-half, -half))]
        )
        squares = np.array([(0.01, across, -down) for down in middles for across in middles])
        points = np.concatenate([corners, squares])
        self._points = np.array([points @ turn.T + where for _, turn, where in places])

    def find(self, picture: np.ndarray, view: np.ndarray) -> dict[int, np.ndarray]:
        """The tags that can be made out, by id: each one's four corners (pixels across and down).

        Args:
            picture: what the camera sees.
            view: the 4 by 4 matrix from the field to the picture (``sim_cameras.view_matrix``).
        """
        height, width = picture.shape[:2]
        seen = np.concatenate([self._points, np.ones((*self._points.shape[:2], 1))], axis=2) @ view.T
        found = {}
        for tag_id, squares, points in zip(self._ids, self._squares, seen, strict=True):
            if points[:, 3].min() <= 0.05:
                continue  # behind the camera
            spots = (points[:, :2] / points[:, 3:] * (0.5, -0.5) + 0.5) * (width, height)
            if spots.min() < 0 or (spots >= (width, height)).any():
                continue  # partly outside the picture
            corners = spots[:4]
            if np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1).min() < _SMALLEST_PX:
                continue
            across, down = spots[4:].astype(int).T
            light = picture[down, across].mean(axis=1)
            if light.std() > 10 and np.corrcoef(light, squares.ravel())[0, 1] > _ALIKE:
                found[tag_id] = corners
        return found


def box_tags(picture: np.ndarray, tags: dict[int, np.ndarray]) -> None:
    """Draw a box round each of ``tags`` (from :meth:`TagFinder.find`) with its id above it."""
    for tag_id, corners in tags.items():
        for start, end in zip(corners, np.roll(corners, -1, axis=0), strict=True):
            _line(picture, start, end)
        left, top = corners.min(axis=0).astype(int)
        text, dot = str(tag_id), max(picture.shape[0] // 120, 1)
        room = picture.shape[1] - (4 * len(text) + 1) * dot  # so it isn't cut off on the right
        write(picture, text, min(left, room), top - 9 * dot, TEXT_COLOR)


def _line(picture: np.ndarray, start: np.ndarray, end: np.ndarray) -> None:
    """A line two pixels thick."""
    steps = int(np.abs(end - start).max()) + 2
    across, down = np.linspace(start, end, steps).astype(int).T
    for right in (0, 1):
        for below in (0, 1):
            picture[
                np.clip(down + below, 0, picture.shape[0] - 1), np.clip(across + right, 0, picture.shape[1] - 1)
            ] = BOX_COLOR
