"""Pretend robot cameras for testing a dashboard's camera widget (simulation only).

Two cameras ride on the robot that follows ``OrbitPose`` and show what they'd
see: the 2026 field with its AprilTags, the ``Fuel`` on it and the other
robots of ``Fleet``, drawn by the graphics card (:mod:`field_scene` is what's
drawn). The seconds in the corner are the robot's clock, so a dashboard's
delay can be read off against ``/DashTest/Seconds``.

- ``Front Camera``: 640 by 480, a wide view for a driver.
- ``Back Camera``: 320 by 240, Robot-2026's ``Back_Camera``, one of the two
  whose tags are in ``SeenTags``.
- ``Vision Camera``: ``Front Camera`` with a box round each AprilTag it can
  make out, and its id (:mod:`sim_overlay`), as PhotonVision's stream has.
- ``Front Camera (WebRTC)``: the same pictures as ``Front Camera``, sent as
  H.264 video over WebRTC (:mod:`sim_webrtc`), to compare the two.

WPILib's camera server (``cscore``) streams the first three, just as on a robot: motion
JPEG over HTTP from port 1181 (front), 1182 (back) and 1183 (vision), listed in
NetworkTables under ``/CameraPublisher/<name>/``. A web browser shows them
too: http://localhost:1181.

Nothing is drawn or downloaded until something watches. The field starts as
plain boxes and turns into the real one when its CAD models have loaded (13
MB, downloaded the first time). With no graphics card to draw with, the
cameras show color bars and the clock. Without the package ``aiortc`` there's
no WebRTC camera. Without the packages ``robotpy-cscore``
and ``moderngl`` (in ``requirements.txt``) the robot runs with no cameras.
"""

from __future__ import annotations

import logging
import math
import os
import sys
import threading
import time
from dataclasses import dataclass

import ntcore
from wpimath import Pose2d, Translation2d

from dashboard_test_topics import CAMERAS

try:
    import cscore
    import moderngl
    import numpy as np

    import field_scene
    import sim_overlay
except ImportError as error:
    MISSING: ImportError | None = error
else:
    MISSING = None

try:
    import sim_webrtc
except ImportError as error:
    NO_WEBRTC: ImportError | None = error
else:
    NO_WEBRTC = None

FRAMES_PER_S = 30
IDLE_S = 0.1
"""How often to look for a watcher while nothing watches."""


@dataclass(frozen=True)
class Camera:
    """A camera on the robot.

    Attributes:
        name: its name on the dashboard.
        width: its picture's width (pixels).
        height: its picture's height (pixels).
        forward_m: how far it is in front of the robot's center.
        left_m: how far it is left of the robot's center.
        up_m: how far it is above the floor.
        yaw_deg: which way it faces: 0 is the robot's front, counterclockwise.
        pitch_deg: how far it looks up.
        fov_deg: how wide it sees, side to side.
    """

    name: str
    width: int
    height: int
    forward_m: float
    left_m: float
    up_m: float
    yaw_deg: float
    pitch_deg: float
    fov_deg: float

    def eye(self, robot: Pose2d) -> tuple[float, float, float]:
        """Where the camera is on the field (meters) with the robot at ``robot``.

        >>> x, y, z = FRONT.eye(Pose2d(1.0, 2.0, 0.0))
        >>> round(x, 2), round(y, 2), z
        (1.35, 2.0, 0.5)
        """
        spot = robot.translation() + Translation2d(self.forward_m, self.left_m).rotate_by(robot.rotation())
        return spot.x, spot.y, self.up_m


FRONT = Camera("Front Camera", 640, 480, 0.35, 0.0, 0.5, 25.0, 0.0, 90.0)
"""Turned a little left, into the circle the robots drive, so the one ahead is in view."""


VISION = "Vision Camera"
"""The front camera's picture with the AprilTags in it boxed."""


def _back() -> Camera:
    """Robot-2026's Back_Camera, from the list ``SeenTags`` uses (it doesn't give a height or tilt)."""
    _name, forward_in, left_in, yaw, fov = next(camera for camera in CAMERAS if camera[0] == "Back_Camera")
    return Camera("Back Camera", 320, 240, forward_in * 0.0254, left_in * 0.0254, 0.4, yaw, 12.0, fov)


BACK = _back()


@dataclass(frozen=True)
class Moment:
    """Where everything is at one time: what the cameras draw."""

    seconds: float
    robot: Pose2d
    others: tuple[Pose2d, ...]


class SimCameras:
    """Streams the pretend cameras; call :meth:`periodic` every loop."""

    def __init__(self, fuel: list[Translation2d]) -> None:
        self._fuel = fuel
        self._moment: Moment | None = None

    @classmethod
    def start(cls, fuel: list[Translation2d]) -> SimCameras:
        """Start streaming, on a thread of its own so the robot's loop isn't kept waiting.

        Args:
            fuel: where the balls lie on the field.
        """
        cameras = cls(fuel)
        if "PYTEST_CURRENT_TEST" in os.environ:
            pass  # the robot tests make many robots, and only need them to run
        elif MISSING is not None:
            logging.warning("DashTest cameras are off: %s. Install this example's requirements.txt.", MISSING)
        else:
            threading.Thread(target=cameras._run, name="sim cameras", daemon=True).start()
        return cameras

    def periodic(self, seconds: float, robot: Pose2d, others: list[Pose2d]) -> None:
        """Tell the cameras the time (seconds) and where the robots are."""
        self._moment = Moment(seconds, robot, tuple(others))

    def _run(self) -> None:
        """Draw and stream every camera that's watched, until the program ends."""
        streams = [
            (camera, cscore.CameraServer.put_video(camera.name, camera.width, camera.height))
            for camera in (FRONT, BACK)
        ]
        listed = []  # keeps the WebRTC camera in NetworkTables
        if (webrtc := _start_webrtc()) is not None:
            streams.append((FRONT, webrtc))
            mode = f"{FRONT.width}x{FRONT.height} H264 {FRAMES_PER_S} fps"
            inst = ntcore.NetworkTableInstance.get_default()
            listed += sim_webrtc.list_camera(inst, f"{FRONT.name} (WebRTC)", mode, webrtc.port)
        boxed = cscore.CameraServer.put_video(VISION, FRONT.width, FRONT.height)
        streams.append((FRONT, boxed))
        finder = sim_overlay.TagFinder()
        painter: Painter | None = None
        models: _Models | None = None
        next_frame = time.monotonic()
        while True:
            watched = [(camera, stream) for camera, stream in streams if stream.is_enabled()]
            moment = self._moment
            if not watched or moment is None:
                time.sleep(IDLE_S)
                next_frame = time.monotonic()
                continue
            if models is None:
                try:
                    painter = Painter(self._fuel)
                    models = _Models()
                except Exception as error:  # moderngl raises plain Exceptions
                    logging.warning("DashTest cameras show color bars: can't draw here (%s)", error)
                    models = _Models(load=False)
            if painter is not None and (loaded := models.take()) is not None:
                painter.use(*loaded)
            for camera in {camera for camera, _ in watched}:  # once each, however many streams it has
                picture = painter.draw(camera, moment) if painter is not None else color_bars(camera)
                write_clock(picture, moment.seconds)
                for of, stream in watched:
                    if of != camera:
                        continue
                    if stream is boxed:
                        with_boxes = picture.copy()
                        sim_overlay.box_tags(with_boxes, finder.find(picture, view_matrix(camera, moment.robot)))
                        stream.put_frame(with_boxes)
                    else:
                        stream.put_frame(picture)
            next_frame = max(next_frame + 1 / FRAMES_PER_S, time.monotonic())
            time.sleep(max(next_frame - time.monotonic(), 0.0))


def _start_webrtc() -> sim_webrtc.WebRtcStream | None:
    """The WebRTC camera's stream, or ``None`` (and why, in the log) if it can't run here."""
    if NO_WEBRTC is not None:
        logging.warning("DashTest has no WebRTC camera: %s. Install this example's requirements.txt.", NO_WEBRTC)
        return None
    try:
        return sim_webrtc.WebRtcStream()
    except OSError as error:
        logging.warning("DashTest has no WebRTC camera: port %d is taken (%s)", sim_webrtc.PORT, error)
        return None


class _Models:
    """Loads the CAD models on a thread of its own, as a download can take a while."""

    def __init__(self, load: bool = True) -> None:
        self._loaded: tuple[field_scene.Mesh, field_scene.Mesh] | None = None
        if load:
            threading.Thread(target=self._load, name="sim camera models", daemon=True).start()

    def _load(self) -> None:
        try:
            field = field_scene.load_model(field_scene.FIELD_MODEL)
            self._loaded = field, field_scene.load_model(field_scene.ROBOT_MODEL)
        except (OSError, ValueError) as error:
            logging.warning("DashTest cameras keep the plain field: no CAD models (%s)", error)

    def take(self) -> tuple[field_scene.Mesh, field_scene.Mesh] | None:
        """The field and the robot, once, when they've loaded."""
        loaded, self._loaded = self._loaded, None
        return loaded


_VERTEX_SHADER = """
#version 330
in vec3 position;
in vec4 color;
uniform mat4 place;
uniform mat4 view;
out vec3 spot;
out vec4 paint;
void main() {
    vec4 on_field = place * vec4(position, 1.0);
    spot = on_field.xyz;
    paint = color;
    gl_Position = view * on_field;
}
"""
_FRAGMENT_SHADER = """
#version 330
in vec3 spot;
in vec4 paint;
uniform vec3 eye;
out vec4 result;
void main() {
    // Which way this bit of surface faces, turned toward the camera.
    vec3 facing = normalize(cross(dFdx(spot), dFdy(spot)));
    vec3 back = normalize(eye - spot);
    if (dot(facing, back) < 0.0) facing = -facing;
    // Lamps overhead, and a little light from the camera so nothing is black.
    float light = 0.5 + 0.35 * max(dot(facing, normalize(vec3(0.3, 0.4, 1.0))), 0.0) + 0.2 * dot(facing, back);
    result = vec4(paint.rgb * light, paint.a);
}
"""
_BACKDROP = (0.16, 0.17, 0.20, 1.0)


class Painter:
    """Draws what a camera sees with OpenGL, into memory (no window).

    Make it and use it on one thread: OpenGL belongs to the thread it started on.
    """

    def __init__(self, fuel: list[Translation2d]) -> None:
        self.gl = _open_gl()
        self._program = self.gl.program(vertex_shader=_VERTEX_SHADER, fragment_shader=_FRAGMENT_SHADER)
        balls = [field_scene.ball((spot.x, spot.y, field_scene.FUEL_RADIUS_M)) for spot in fuel]
        self._extras = [self._load(field_scene.join([field_scene.load_tags(), *balls]))]
        self._sheets: dict[tuple[int, int], tuple] = {}
        self._field = self._robot = None
        self.use(field_scene.simple_field(), field_scene.simple_robot())

    def use(self, field: field_scene.Mesh, robot: field_scene.Mesh) -> None:
        """Draw this field and robot from now on."""
        for old in (self._field, self._robot):
            if old is not None:
                shape = old[0]
                for part in (shape, *shape.extra):
                    part.release()
        self._field, self._robot = self._load(field), self._load(robot)

    def _load(self, mesh: field_scene.Mesh) -> tuple[moderngl.VertexArray, int, int]:
        """Copy a mesh to the graphics card: it, and how many solid and see-through corners it has."""
        corners = self.gl.buffer(mesh.vertices.tobytes())
        numbers = self.gl.buffer(mesh.triangles.tobytes())
        shape = self.gl.vertex_array(self._program, [(corners, "3f4 4f1", "position", "color")], numbers)
        shape.extra = corners, numbers  # to free with it
        return shape, len(mesh.triangles) - mesh.see_through, mesh.see_through

    def draw(self, camera: Camera, moment: Moment) -> np.ndarray:
        """What ``camera`` sees: rows from the top, each pixel blue, green, red (as cscore takes them)."""
        size = camera.width, camera.height
        if size not in self._sheets:
            smooth = self.gl.framebuffer(
                self.gl.renderbuffer(size, samples=4), self.gl.depth_renderbuffer(size, samples=4)
            )
            self._sheets[size] = smooth, self.gl.simple_framebuffer(size, components=3)
        smooth, plain = self._sheets[size]
        smooth.use()
        smooth.clear(*_BACKDROP, depth=1.0)
        self._program["eye"] = camera.eye(moment.robot)
        self._program["view"].write(_matrix(view_matrix(camera, moment.robot)))

        still = _matrix(np.eye(4))
        things = [(self._field, still)] + [(thing, still) for thing in self._extras]
        things += [(self._robot, _matrix(_place(pose))) for pose in moment.others]
        self.gl.enable_only(moderngl.DEPTH_TEST)
        for (shape, solid, _), place in things:
            self._program["place"].write(place)
            shape.render(vertices=solid)
        # See-through panels last, over what's behind them, without hiding each other.
        self.gl.enable(moderngl.BLEND)
        smooth.depth_mask = False
        for (shape, solid, clear), place in things:
            if clear:
                self._program["place"].write(place)
                shape.render(vertices=clear, first=solid)
        smooth.depth_mask = True

        self.gl.copy_framebuffer(plain, smooth)
        pixels = np.frombuffer(plain.read(components=3, alignment=1), np.uint8)
        # OpenGL's rows go up from the bottom, in red, green, blue.
        return pixels.reshape(camera.height, camera.width, 3)[::-1, :, ::-1].copy()


def _open_gl() -> moderngl.Context:
    """OpenGL without a window; on Linux through EGL if there's no display."""
    try:
        return moderngl.create_standalone_context()
    except Exception:  # moderngl raises plain Exceptions
        if not sys.platform.startswith("linux"):
            raise
        return moderngl.create_standalone_context(backend="egl")


def view_matrix(camera: Camera, robot: Pose2d) -> np.ndarray:
    """The 4 by 4 matrix from places on the field to places in ``camera``'s picture.

    In the picture, x and y (after dividing by the fourth number) go from -1 to
    1, left to right and bottom to top.
    """
    yaw = robot.rotation().radians() + math.radians(camera.yaw_deg)
    pitch = math.radians(camera.pitch_deg)
    ahead = np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    turned = np.eye(4)
    turned[:3, :3] = right, np.cross(right, ahead), -ahead
    turned[:3, 3] = -turned[:3, :3] @ camera.eye(robot)
    near, far = 0.05, 40.0
    zoom = 1 / math.tan(math.radians(camera.fov_deg) / 2)
    lens = np.zeros((4, 4))
    lens[0, 0], lens[1, 1] = zoom, zoom * camera.width / camera.height
    lens[2, 2], lens[2, 3], lens[3, 2] = (near + far) / (near - far), 2 * near * far / (near - far), -1
    return lens @ turned


def _place(pose: Pose2d) -> np.ndarray:
    """A robot's place on the field as a 4 by 4 matrix."""
    c, s = pose.rotation().cos(), pose.rotation().sin()
    return np.array([[c, -s, 0, pose.x], [s, c, 0, pose.y], [0, 0, 1, 0], [0, 0, 0, 1]])


def _matrix(matrix: np.ndarray) -> bytes:
    """A matrix as OpenGL takes it, column by column."""
    return matrix.T.astype("<f4").tobytes()


def color_bars(camera: Camera) -> np.ndarray:
    """A television test picture, for a computer that can't draw the field."""
    bars = [(255 * (i >> 1 & 1), 255 * (i >> 2 & 1), 255 * (i & 1)) for i in range(7, -1, -1)]
    colors = np.array(bars, np.uint8)[np.arange(camera.width) * 8 // camera.width]
    return np.broadcast_to(colors, (camera.height, camera.width, 3)).copy()


def write_clock(picture: np.ndarray, seconds: float) -> None:
    """Write the time in the picture's top left corner, in white on black, to a tenth of a second."""
    sim_overlay.write(picture, f"{seconds:.1f}")
