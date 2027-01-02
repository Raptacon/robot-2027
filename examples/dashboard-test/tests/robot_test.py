"""The standard robot tests, plus checks of the scripted values."""

import gc
import json
import math
import struct

import pytest
from wpilib.testing.robot_tests import *  # noqa: F401,F403

from dashboard_test_topics import CENTER, ORBIT_RADIUS_M, PATH_ERROR_M, DashboardTestTopics, pack_mode, unpack_mode


def test_mode_round_trips():
    assert unpack_mode(pack_mode(2, -1, 1.5)) == (2, -1, 1.5)


def test_orbit_stays_on_its_circle():
    for angle in (0.0, 1.0, 2.5):
        pose = DashboardTestTopics._orbit_pose(angle)
        assert math.isclose(math.hypot(pose.x - CENTER.x, pose.y - CENTER.y), ORBIT_RADIUS_M)


def test_battery_sags_under_load():
    assert DashboardTestTopics._battery_volts(1.0) < DashboardTestTopics._battery_volts(5.0)


# Tests written by Claude.


def test_the_field_file_has_every_tag_in_the_centered_frame():
    tags = {tag_id: (x, y, yaw) for tag_id, x, y, yaw in DashboardTestTopics._load_tags()}
    assert sorted(tags) == list(range(1, 33))
    # Tag 1 is on the red half (negative x in WPILib 2027's frame), near the field's right side.
    x, y, _yaw = tags[1]
    assert math.isclose(x, -3.607, abs_tol=0.01)
    assert math.isclose(y, -3.390, abs_tol=0.01)
    # Every tag is on the field: within half its length and width of the center.
    assert all(abs(x) < 8.4 and abs(y) < 4.1 for x, y, _ in tags.values())


def test_the_cameras_see_tags_somewhere_on_the_orbit():
    topics = object.__new__(DashboardTestTopics)  # only the tags are needed, not the publishers
    topics.tags = DashboardTestTopics._load_tags()
    seen = set()
    for step in range(72):
        seen.update(topics._seen_tags(DashboardTestTopics._orbit_pose(step * math.tau / 72)))
    assert len(seen) >= 4


def test_the_orbit_goes_round_the_field_center():
    assert (CENTER.x, CENTER.y) == (0.0, 0.0)


def test_the_pretend_paths_join_up_and_the_robot_stays_near_them():
    first, second = DashboardTestTopics._half_path(0), DashboardTestTopics._half_path(1)
    assert math.isclose(first[-1].x, second[0].x) and math.isclose(first[-1].y, second[0].y, abs_tol=1e-9)
    assert math.isclose(first[0].x, second[-1].x)
    off = []
    for step in range(200):
        should = DashboardTestTopics._orbit_pose(step / 10)
        pose = DashboardTestTopics._strayed(step / 10)
        off.append(math.hypot(pose.x - should.x, pose.y - should.y))
    assert 0.25 < max(off) <= PATH_ERROR_M + 1e-9


def test_the_pretend_systemcore_copies_alerts_in_its_format():
    import ntcore
    from wpiutil import Alert

    from fake_systemcore_alerts import FakeSystemCoreAlerts

    inst = ntcore.NetworkTableInstance.create()
    try:
        fault = Alert("Alerts", "claude_test_fault", "Pretend fault", Alert.Level.HIGH)
        note = Alert("CTRE", "claude_test_note", "Pretend note", Alert.Level.LOW)
        fake = FakeSystemCoreAlerts(inst, [("Alerts", "claude_test_fault", fault), ("CTRE", "claude_test_note", note)])
        active = inst.get_integer_topic("/Netcomm/Alerts/Alerts/0/claude_test_fault/active").subscribe(-1)
        text = inst.get_string_topic("/Netcomm/Alerts/Alerts/0/claude_test_fault/text").subscribe("")
        note_active = inst.get_integer_topic("/Netcomm/Alerts/CTRE/2/claude_test_note/active").subscribe(-1)

        fake.periodic()
        assert (active.get(), text.get(), note_active.get()) == (0, "Pretend fault", 0)

        fault.set(True)
        fake.periodic()
        came_on = active.get()
        assert came_on > 0
        fake.periodic()
        assert active.get() == came_on, "the time it came on, not the time now"

        fault.set(False)
        fake.periodic()
        assert active.get() == 0
        fault.close()
        note.close()
    finally:
        ntcore.NetworkTableInstance.destroy(inst)


def test_some_values_carry_their_unit():
    import ntcore

    inst = ntcore.NetworkTableInstance.create()
    try:
        topics = DashboardTestTopics(inst)
        battery = inst.get_topic("/DashTest/BatteryVoltage")
        assert battery.get_property("unit") == "V"
        assert [group for group, _, _ in topics.alerts()] == ["Alerts", "Alerts", "Alerts", "CTRE"]
    finally:
        ntcore.NetworkTableInstance.destroy(inst)


def test_telemetry_values_carry_their_unit():
    """telemetry.log_unit gives each topic its unit property, as dashboards read it."""
    import ntcore
    import telemetry
    from telemetry.mock_backend import SetPropertyValue

    mock = telemetry.MockTelemetryBackend()
    telemetry.TelemetryRegistry.register_backend("/", mock)
    inst = ntcore.NetworkTableInstance.create()
    try:
        DashboardTestTopics(inst).periodic(1.5)
        # WPILib gives a ProfiledPIDController's goal an empty unit ('""'), so those are left out.
        units = {
            action.path: action.value.value
            for action in mock.get_actions()
            if isinstance(action.value, SetPropertyValue) and action.value.key == "unit" and action.value.value != '""'
        }
        assert units == {
            "/DashTest/LiftHeight": '"m"',
            "/DashTest/ArmAngle": '"deg"',
            "/DashTest/ShooterSpeed": '"rpm"',
        }
        assert 2000.0 <= mock.get_last_action("/DashTest/ShooterSpeed").value <= 4000.0
        assert 0.4 <= mock.get_last_action("/DashTest/LiftHeight").value <= 1.2
    finally:
        telemetry.TelemetryRegistry.reset()
        ntcore.NetworkTableInstance.destroy(inst)


def test_a_dashboard_cancels_and_starts_commands():
    """Writes under /Tunables/ reach the commands and the scheduler, as a dashboard's clicks do."""
    import commands2
    import ntcore
    import tunables
    import wpilib

    inst = ntcore.NetworkTableInstance.create()
    root = "/Tunables/DashTest/"
    tunables.TunableRegistry.register_backend("/", wpilib.NetworkTablesTunableBackend(inst, "/Tunables"))
    scheduler = commands2.CommandScheduler.get_instance()
    # The scheduler is shared: earlier tests' commands, of the same names, may still be on it.
    scheduler.cancel_all()
    scheduler.unregister_all_subsystems()

    def loop():
        inst.flush_local()
        tunables.TunableRegistry.update()
        scheduler.run()
        tunables.TunableRegistry.update()
        inst.flush_local()

    try:
        topics = DashboardTestTopics(inst)
        running = inst.get_boolean_topic(root + "IntakeRun/running").get_entry(False)
        names = inst.get_string_array_topic(root + "Scheduler/Names").subscribe([])
        ids = inst.get_integer_array_topic(root + "Scheduler/Ids").subscribe([])
        cancel = inst.get_integer_array_topic(root + "Scheduler/Cancel").publish()
        loop()
        assert topics.intake_idle.is_scheduled()

        running.set(True)
        loop()
        assert topics.intake_run.is_scheduled()

        running.set(False)
        loop()
        loop()
        assert not topics.intake_run.is_scheduled()
        assert topics.intake_idle.is_scheduled(), "back to the default command"

        scheduler.schedule(topics.intake_run)
        loop()
        assert names.get() == ["IntakeRun"]
        cancel.set([ids.get()[names.get().index("IntakeRun")]])
        loop()
        loop()
        assert not topics.intake_run.is_scheduled()
        assert topics.intake_idle.is_scheduled(), "back to the default command"
    finally:
        tunables.TunableRegistry.reset()
        scheduler.cancel_all()
        scheduler.unregister_all_subsystems()
        ntcore.NetworkTableInstance.destroy(inst)


def test_a_dashboard_changes_gains_and_the_turrets_goal():
    """Writes under /Tunables/ reach the PID controllers, and no gain sends them past their limits."""
    import ntcore
    import tunables
    import wpilib

    inst = ntcore.NetworkTableInstance.create()
    root = "/Tunables/DashTest/"
    tunables.TunableRegistry.register_backend("/", wpilib.NetworkTablesTunableBackend(inst, "/Tunables"))
    seconds = 0.0

    def loops(topics, count):
        nonlocal seconds
        for _ in range(count):
            inst.flush_local()
            tunables.TunableRegistry.update()
            topics.periodic(seconds)
            seconds += 0.02

    try:
        topics = DashboardTestTopics(inst)
        loops(topics, 1)
        lift_p = inst.get_double_topic(root + "LiftPID/p").publish()
        goal = inst.get_double_topic(root + "TurretPID/goal").publish()
        lift_p.set(7.5)
        goal.set(1.5)
        loops(topics, 200)
        assert topics.lift_pid.get_p() == 7.5
        assert abs(topics.turret_angle - 1.5) < 0.05

        lift_p.set(1e6)
        loops(topics, 50)
        assert 0.0 <= topics.lift_height <= 2.0
    finally:
        tunables.TunableRegistry.reset()
        ntcore.NetworkTableInstance.destroy(inst)


def test_the_pretend_controller_logs_what_a_real_one_does():
    """The same .type, names and kinds of values as WPILib's DualSenseController, one button held at a time."""
    import telemetry
    import wpilib

    from pretend_controller import BUTTONS, PRESS_S, PretendController

    mock = telemetry.MockTelemetryBackend()
    telemetry.TelemetryRegistry.register_backend("/", mock)

    def logged(name, controller):
        mock.clear()
        telemetry.log(name, controller)
        return {a.path.removeprefix(f"/{name}/"): a.value for a in mock.get_actions() if not a.path.endswith("/.type")}

    try:
        real = logged("Real", wpilib.DualSenseController(0))
        assert {"LeftX", "Cross"} <= real.keys()
        pretend = PretendController()
        for i, button in enumerate(BUTTONS):
            pretend.seconds = (i + 0.5) * PRESS_S
            values = logged("Pretend", pretend)
            assert values.keys() == real.keys()
            assert {k: type(v) for k, v in values.items()} == {k: type(v) for k, v in real.items()}
            assert [k for k, v in values.items() if v is True] == [button]
        assert telemetry.get_table("Pretend").get_type() == telemetry.get_table("Real").get_type() == "HID:DualSense"
    finally:
        telemetry.TelemetryRegistry.reset()


def test_a_tag_is_drawn_so_a_detector_reads_it():
    """WPILib's own detector knows the drawn tags, so their patterns and places are right."""
    np = pytest.importorskip("numpy")
    from robotpy_apriltag import AprilTagDetector

    from field_scene import tag_picture

    detector = AprilTagDetector()
    detector.add_family("tag36h11")
    for tag_id in (1, 20, 32):
        page = np.full((240, 240), 255, np.uint8)
        page[20:220, 20:220] = np.kron(tag_picture(tag_id), np.ones((20, 20), np.uint8)) * 255
        assert [found.get_id() for found in detector.detect(page)] == [tag_id]


def test_a_model_file_is_read_into_place():
    """A tiny GLB: one see-through part, moved by its node and turned from Y-up to Z-up."""
    np = pytest.importorskip("numpy")
    from field_scene import _turned_about, join, box, read_glb

    points = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], "<f4").tobytes()
    numbers = np.array([0, 1, 2], "<u2").tobytes() + b"\0\0"
    file = {
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "translation": [0, 0, 5]}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 1, "material": 0}]}],
        "materials": [{"pbrMetallicRoughness": {"baseColorFactor": [1, 0, 0, 0.2]}}],
        "accessors": [
            {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
            {"bufferView": 1, "componentType": 5123, "count": 3, "type": "SCALAR"},
        ],
        "bufferViews": [{"buffer": 0, "byteLength": 36}, {"buffer": 0, "byteOffset": 36, "byteLength": 6}],
    }
    text = json.dumps(file).encode()
    text += b" " * (-len(text) % 4)
    data = b"glTF" + struct.pack("<II", 2, 28 + len(text) + 44) + struct.pack("<I", len(text)) + b"JSON" + text
    data += struct.pack("<I", 44) + b"BIN\0" + points + numbers

    mesh = read_glb(data, _turned_about("x", math.pi / 2), np.zeros(3))
    assert np.allclose(mesh.vertices["position"], [[0, -5, 0], [1, -5, 0], [0, -5, 1]], atol=1e-6)
    assert mesh.vertices["color"][0].tolist() == [255, 0, 0, 51]
    # Joined to something solid, it stays at the end, to be drawn last.
    both = join([mesh, box((0, 0, 0), (1, 1, 1), (9, 9, 9, 255))])
    assert both.see_through == 3
    assert both.triangles[-3:].tolist() == [0, 1, 2]


def test_a_changed_download_is_refused(monkeypatch, tmp_path):
    """No internet here: a pretend download whose checksum is wrong isn't used or kept."""
    pytest.importorskip("numpy")
    import io

    import field_scene

    monkeypatch.setattr(field_scene, "CACHE", tmp_path)
    monkeypatch.setattr(field_scene.urllib.request, "urlopen", lambda url, timeout: io.BytesIO(b"not the model"))
    with pytest.raises(ValueError, match="checksum"):
        field_scene.load_model(field_scene.FIELD_MODEL)
    assert list(tmp_path.iterdir()) == []


def test_a_camera_sees_what_is_ahead_of_it():
    """The middle of the picture is straight ahead, and left on the field is left in the picture."""
    np = pytest.importorskip("numpy")
    pytest.importorskip("cscore")
    pytest.importorskip("moderngl")
    from wpimath import Pose2d

    from sim_cameras import Camera, view_matrix

    camera = Camera("test", 640, 480, 0.0, 0.0, 0.5, 90.0, 0.0, 90.0)
    view = view_matrix(camera, Pose2d(1.0, 0.0, 0.0))  # facing +Y, so left is -X

    def seen(x, y, z):
        across, up, _, away = view @ (x, y, z, 1.0)
        return across / away, up / away, away

    assert np.allclose(seen(1.0, 3.0, 0.5), (0.0, 0.0, 3.0))
    assert seen(0.0, 3.0, 0.5)[0] < 0 < seen(1.0, 3.0, 1.0)[1]
    assert np.isclose(seen(-2.0, 3.0, 0.5)[0], -1.0), "45 degrees left is the edge of a 90 degree view"


def test_the_cameras_draw_the_field():
    """The plain field, drawn for real: skipped where there's no graphics card, as in most CI."""
    np = pytest.importorskip("numpy")
    pytest.importorskip("cscore")
    pytest.importorskip("moderngl")
    from sim_cameras import FRONT, Moment, Painter

    try:
        painter = Painter([])
    except Exception as error:
        pytest.skip(f"can't draw here: {error}")
    here = DashboardTestTopics._orbit_pose(0.0)
    alone = painter.draw(FRONT, Moment(0.0, here, ()))
    ahead = painter.draw(FRONT, Moment(0.0, here, (DashboardTestTopics._orbit_pose(math.tau / 3),)))
    assert alone.shape == (480, 640, 3)
    changed = np.nonzero((alone != ahead).any(axis=(0, 2)))[0]
    assert 0 < len(changed) and changed.max() < 320, "the robot ahead is on the left"
    painter.gl.release()


def test_the_clock_is_written_in_the_corner():
    np = pytest.importorskip("numpy")
    pytest.importorskip("cscore")
    pytest.importorskip("moderngl")
    from sim_cameras import BACK, color_bars, write_clock

    one, two = color_bars(BACK), color_bars(BACK)
    assert len(np.unique(one.reshape(-1, 3), axis=0)) == 8
    write_clock(one, 12.3)
    write_clock(two, 12.4)
    changed = np.argwhere((one != two).any(axis=2))
    assert len(changed) and changed.max(axis=0)[0] < 15 and changed.max(axis=0)[1] < 60


def test_a_dashboard_can_watch_over_webrtc():
    """A pretend dashboard asks as a real one does (WHEP), gets the pictures, and hangs up."""
    np = pytest.importorskip("numpy")
    pytest.importorskip("aiortc")
    import asyncio
    import urllib.error
    import urllib.request

    from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription

    from sim_webrtc import WebRtcStream

    stream = WebRtcStream(port=0)
    here = f"http://127.0.0.1:{stream.port}"

    def ask(method: str, path: str, body: str = ""):
        request = urllib.request.Request(here + path, body.encode(), method=method)
        with urllib.request.urlopen(request, timeout=10) as reply:
            return reply.status, reply.headers.get("Location"), reply.read().decode()

    async def watch() -> None:
        dashboard = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        video = dashboard.addTransceiver("video", direction="recvonly").receiver
        await dashboard.setLocalDescription(await dashboard.createOffer())
        status, ends, answer = await asyncio.to_thread(ask, "POST", "/front", dashboard.localDescription.sdp)
        assert status == 201
        assert "127.0.0.1" in answer, "a dashboard here works with no network"
        assert "H264/90000" in answer and "VP8" not in answer
        assert stream.is_enabled()
        await dashboard.setRemoteDescription(RTCSessionDescription(answer, "answer"))

        async def send() -> None:
            while True:
                stream.put_frame(np.full((240, 320, 3), (255, 0, 0), np.uint8))  # blue
                await asyncio.sleep(1 / 30)

        sending = asyncio.create_task(send())
        frame = await asyncio.wait_for(video.track.recv(), 20)
        sending.cancel()
        picture = frame.to_ndarray(format="bgr24")
        assert picture.shape == (240, 320, 3)
        assert picture[120, 160, 0] > 200 > 60 > picture[120, 160, 2], "blue, not red"
        await asyncio.to_thread(ask, "DELETE", ends)
        assert not stream.is_enabled()
        await dashboard.close()

    try:
        assert not stream.is_enabled(), "nothing is drawn until something watches"
        for path, offer in (("/front", "not an offer"), ("/back", "")):
            with pytest.raises(urllib.error.HTTPError):
                ask("POST", path, offer)
        assert not stream.is_enabled()
        asyncio.run(watch())
    finally:
        stream.close()


def test_the_webrtc_camera_is_listed_like_the_others():
    pytest.importorskip("aiortc")
    import ntcore

    from sim_webrtc import list_camera

    inst = ntcore.NetworkTableInstance.create()
    kept = list_camera(inst, "Front", "640x480 H264 30 fps", 8889)
    table = inst.get_table("/CameraPublisher/Front")
    streams = table.get_string_array_topic("streams").subscribe([]).get()
    assert streams[-1] == "whep:http://127.0.0.1:8889/front"
    assert table.get_boolean_topic("connected").subscribe(False).get()
    assert len(kept) == 6
    ntcore.NetworkTableInstance.destroy(inst)


def test_tags_that_can_be_made_out_are_boxed():
    """A tag drawn by hand is found where it is; covered up, turned away or too small, it isn't."""
    np = pytest.importorskip("numpy")
    import field_scene
    from sim_overlay import BOX_COLOR, TagFinder, box_tags

    finder = TagFinder()
    _, turn, middle = next(place for place in field_scene.tag_places() if place[0] == 3)
    out, right, up = turn.T  # which way the tag faces, and its right and up as seen from the front

    def view(ahead: float, side: float) -> object:
        """From a picture ``side`` meters across, seeing straight at the tag's front (1) or back (-1)."""
        matrix = np.zeros((4, 4))
        matrix[0, :3], matrix[1, :3] = right * ahead * 2 / side, up * 2 / side
        matrix[0, 3], matrix[1, 3] = -matrix[0, :3] @ middle, -matrix[1, :3] @ middle
        matrix[3, 3] = 1.0
        return matrix

    # The tag's 10 squares, 20 pixels each, with 50 pixels of gray round them.
    tag = np.kron(field_scene.tag_picture(3), np.ones((20, 20))) * 200 + 20
    picture = np.full((300, 300, 3), 90, np.uint8)
    picture[50:250, 50:250] = tag[..., None]
    square = field_scene.TAG_SIZE_M / 8
    straight = view(1, 15 * square)

    found = finder.find(picture, straight)
    assert np.allclose(found[3], [(70, 70), (230, 70), (230, 230), (70, 230)], atol=0.1)
    assert 3 not in finder.find(np.full_like(picture, 90), straight), "covered up"
    assert 3 not in finder.find(picture, view(-1, 15 * square)), "its back"
    assert 3 not in finder.find(picture, view(1, 300 * square)), "too far away"

    box_tags(picture, {3: found[3]})
    assert tuple(picture[70, 150]) == BOX_COLOR and tuple(picture[150, 230]) == BOX_COLOR


def test_robot_code_steps_through_the_camera_views():
    import ntcore

    from dashboard_test_topics import CAMERA_VIEW_S, CAMERA_VIEWS

    inst = ntcore.NetworkTableInstance.create()
    topics = DashboardTestTopics(inst)
    view = inst.get_string_topic("/DashTest/CameraView").subscribe("")
    asked = []
    for step in range(5):
        topics.periodic(step * CAMERA_VIEW_S + 0.1)
        asked.append(view.get())
    assert asked == [*CAMERA_VIEWS, CAMERA_VIEWS[0]]


def test_the_robot_asks_the_dashboard_as_elastics_library_does():
    import ntcore

    from elastic_requests import MESSAGES, SHOWN_S, ElasticRequests

    inst = ntcore.NetworkTableInstance.create()
    asks = ElasticRequests(inst, "/Test/")
    every = ntcore.PubSubOptions(send_all=True, keep_duplicates=True)
    tabs = inst.get_string_topic("/Elastic/SelectedTab").subscribe("", every)
    messages = inst.get_string_topic("/Elastic/RobotNotifications").subscribe("", every)
    show = inst.get_boolean_topic("/Test/ShowCameras").get_entry(False)
    send = inst.get_boolean_topic("/Test/SendNotification").get_entry(False)

    asks.periodic(0.0)
    assert [tabs.get(), messages.get()] == ["", ""], "nothing until it's asked"
    show.set(True)
    asks.periodic(1.0)
    assert tabs.get() == "Cameras" and not show.get()
    asks.periodic(1.0 + SHOWN_S / 2)
    assert tabs.get() == "Cameras"
    asks.periodic(1.0 + SHOWN_S)
    assert tabs.get() == "Writing"

    levels = []
    for _ in range(4):
        send.set(True)
        asks.periodic(20.0)
        levels.append(json.loads(messages.get())["level"])
        assert not send.get()
    assert levels == ["INFO", "WARNING", "ERROR", "INFO"]
    assert json.loads(messages.get())["title"] == MESSAGES[0][1]


@pytest.fixture
def free_inputs():
    """Clears up earlier tests' sensors: each holds its DIO until then, and two can't share one."""
    gc.collect()


def all_steps(checklist):
    """Every step of a list and of the lists in it, in order, each with its list's id."""
    for step in checklist.steps:
        yield from all_steps(step.checklist) if step.kind == "list" else [(checklist.id, step)]


class Raptaboard:
    """Keeps a run and opens its steps on the robot's NetworkTables, as raptaboard does."""

    def __init__(self):
        import ntcore

        network = ntcore.NetworkTableInstance.get_default()
        self.run = {"id": "test", "turn": 0, "results": []}
        self.sends = network.get_string_topic("/raptaboard/Checklists/Run").publish_ex(
            "json", {}, ntcore.PubSubOptions(send_all=True)
        )
        self.says = network.get_string_topic("/raptaboard/Checklists/Step").subscribe("{}")

    def open(self, list, step):
        self.run |= {"path": [list], "step": step, "turn": self.run["turn"] + 1, "open": True}
        self.sends.set(json.dumps(self.run))

    def end(self):
        self.run |= {"open": False, "result": "stopped"}
        self.sends.set(json.dumps(self.run))

    @property
    def step(self):
        return json.loads(self.says.get())


def test_the_sample_checklist_can_be_finished(free_inputs):
    from raptaboardlib.open_step import Hands, OpenStep
    from sample_checklists import SampleFlywheel, SampleSensors, SimHands, sample_checklist

    now = 0.0
    sensors = SampleSensors()
    hands = SimHands(sensors)
    hands.periodic({}, now)
    assert sensors.note_seen() and not sensors.lower_blocked(), "only the stuck sensor reads wrong before its step"
    connected, enabled = False, False
    flywheel = SampleFlywheel()
    checklist = sample_checklist(sensors, flywheel, lambda: connected, lambda: enabled, lambda: enabled)
    run = {"id": "test", "turn": 0, "results": []}
    steps = list(all_steps(checklist))
    assert (steps[0][1].kind, steps[-1][1].kind) == ("confirm", "confirm"), "with the robot off, before and after"
    failed = []
    for _, step in steps:
        while step.kind in ("watch", "run"):
            run |= {"turn": run["turn"] + 1, "step": step.id, "open": True}
            hands.periodic(run, now)
            doing, pressed, began = OpenStep(step, now), False, now
            if step.id in ("connect", "enable", "disable"):
                # They wait for the Driver Station, and nobody has to say so.
                doing.update(now + 1.0)
                assert doing.found is None
                connected, enabled = True, step.id == "enable"
                now += 1.0
            while doing.found is None:
                assert now < 300.0, f"stuck at {step.id}: {doing.phase} {doing.message}"
                now += 0.02
                hands.periodic(run, now)
                # A finger on the button: held, or pressed for a loop to turn the toggle on and off.
                pressed = doing.phase in ("ready", "running") and not (pressed and step.moves.toggle)
                if step.kind == "run" and "Let go to answer" in doing.message:
                    pressed = False
                # Nobody answers at once: the loose wires need time to show.
                answered = doing.phase == "asking" and now - began > 5.0
                doing.update(now, answered=answered, hands=Hands(pressed=pressed))
                flywheel.volts = 4.0 if doing.moving else 0.0
                flywheel.periodic()
            run["open"] = False
            run["results"].append({"step": step.id, "result": "pass" if doing.found.passed else "fail"})
            if doing.found.passed:
                break
            failed.append((step.id, doing.found.reason))
    assert failed == [
        ("upper-beam", "The signal flickers: 6 changes in 1 s"),
        ("feeder-wires", "The feeder's motor dropped out 2×, longest 0.2 s"),
        ("hood-wires", "The sensor changed 2×, longest 0.2 s"),
        ("note-sensor", "It was never cleared"),
        ("wheel", "It has to move 1.0 turns"),
    ], "each once, then it works"


def test_the_sims_inputs_are_yours_once_the_pretend_hands_are_off(free_inputs, request):
    import ntcore
    import raptaboardlib
    import tunables
    import wpilib
    from sample_checklists import SampleChecklists
    from wpilib.simulation import DIOSim

    # The robot does this as it starts, so its tunables are on NetworkTables.
    network = ntcore.NetworkTableInstance.get_default()
    tunables.TunableRegistry.register_backend("/", wpilib.NetworkTablesTunableBackend(network, "/Tunables"))
    request.addfinalizer(tunables.TunableRegistry.reset)
    rb = raptaboardlib.Raptaboard()
    sample = SampleChecklists(rb)
    chooser = "/Tunables/DashTest/PretendHands"
    assert network.get_entry(f"{chooser}/options").get_string_array([]) == ["Off", "On"]
    assert network.get_entry(f"{chooser}/default").get_string("") == "On"
    hands = network.get_string_topic(f"{chooser}/selected/tune").publish()
    hands.set("Off")
    sensors = sample.sensors
    lower = DIOSim(sensors.lower_beam)
    nt = ntcore.NetworkTableInstance.get_default()
    light = nt.get_boolean_topic("/raptaboard/Checklists/Readings/sample-feeder/lower-beam").subscribe(False)

    def loop():
        tunables.TunableRegistry.update()
        sample.periodic(enabled=False, connected=True)
        rb.update()

    # At the lower beam's step, where the script would act.
    raptaboard = Raptaboard()
    lower.set_value(True)
    raptaboard.open("sample-feeder", "lower-beam")
    loop()
    assert not light.get(), "what it reads at first is clear"
    lower.set_value(False)
    for _ in range(3):
        loop()
        assert sensors.lower_blocked(), "set by hand, and left alone"
        assert light.get(), "the operator sees it, to answer the question"
    step = next(step for _, step in all_steps(sample.list) if step.id == "lower-beam")
    assert step.shown["widgets"][0]["properties"]["topic"] == light.get_topic().get_name()

    lower.set_value(True)
    hands.set("On")
    loop()
    assert sensors.note_seen(), "the script's stuck sensor"
    hands.set("Off")
    loop()
    assert not sensors.note_seen(), "clear again"
    lower.set_value(False)
    loop()
    assert sensors.lower_blocked()


def test_the_flywheel_spins_only_while_its_button_is_held(free_inputs):
    """With the real scheduler, Driver Station and controller. Tests written by Claude."""
    import commands2
    import hal
    import ntcore
    import raptaboardlib
    import wpilib
    from sample_checklists import SampleChecklists
    from wpilib.simulation import DriverStationSim, GamepadSim

    commands2.CommandScheduler.reset_instance()
    hal.initialize()
    wpilib.RobotState.observe_user_program_starting()
    pad = GamepadSim(0)
    pad.set_buttons_available(0x7FFF)
    try:
        rb = raptaboardlib.Raptaboard()
        sample = SampleChecklists(rb)

        def loops(count):
            for _ in range(count):
                DriverStationSim.notify_new_data()
                commands2.CommandScheduler.get_instance().run()
                sample.periodic(enabled=wpilib.RobotState.is_enabled(), connected=True)
                rb.update()

        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_robot_mode(hal.RobotMode.UTILITY)
        DriverStationSim.set_enabled(True)
        loops(2)
        pad.set_face_right_button(True)
        loops(150)
        assert sample.flywheel.rpm() == pytest.approx(1000, abs=5), "the normal button works with no step up"
        raptaboard = Raptaboard()
        raptaboard.open("sample-flywheel", "spin")
        loops(150)
        assert sample.flywheel.rpm() < 5, "and not during the step"
        pad.set_face_down_button(True)
        loops(100)
        assert sample.flywheel.rpm() > 1900
        pad.set_face_down_button(False)
        loops(2)
        assert sample.flywheel.volts == 0.0
        # The page's buttons, once the list is over and the page is open.
        raptaboard.end()
        shown = ntcore.NetworkTableInstance.get_default().get_string_topic("/raptaboard/OpenPage").publish()
        shown.set("sample-flywheel")
        sample.flywheel.setpoint.set(3000.0)
        loops(5)
        pad.set_face_left_button(True)
        loops(2)
        pad.set_face_left_button(False)
        loops(150)
        assert sample.flywheel.rpm() == pytest.approx(3000, abs=10)
        shown.set("")
        loops(2)
        assert sample.flywheel.volts == 0.0, "another tab is open"
    finally:
        commands2.CommandScheduler.get_instance().cancel_all()
        commands2.CommandScheduler.reset_instance()
        DriverStationSim.reset_data()
        DriverStationSim.notify_new_data()


def test_the_sample_pages_topics_are_published():
    import ntcore
    from dashboard_test_topics import DashboardTestTopics
    from sample_checklists import sample_page

    topics = DashboardTestTopics()
    names = {topic.get_name() for topic in ntcore.NetworkTableInstance.get_default().get_topics()}
    assert {widget.settings["topic"] for widget, _ in sample_page().placed} <= names
    del topics


def test_a_low_battery_fails_the_powered_on_step(free_inputs):
    from raptaboardlib.open_step import OpenStep
    from sample_checklists import SampleFlywheel, SampleSensors, sample_checklist
    from wpilib.simulation import SystemcoreSim

    checklist = sample_checklist(SampleSensors(), SampleFlywheel(), lambda: True, lambda: False, lambda: False)
    powered = next(step for _, step in all_steps(checklist) if step.id == "powered")
    try:
        for volts, passed in ((11.0, False), (12.6, True)):
            SystemcoreSim.set_vin_voltage(volts)
            doing = OpenStep(powered, 0.0)
            for loop in range(600):
                doing.update(loop * 0.02)
            assert doing.found.passed is passed
            assert doing.found.measured.startswith(f"{volts:g} V")
    finally:
        SystemcoreSim.set_vin_voltage(12.0)


def test_the_sample_page_opens_when_a_dashboard_asks(free_inputs):
    """Tests written by Claude."""
    import ntcore
    import raptaboardlib
    from sample_checklists import SHOW_PAGE, SampleChecklists

    network = ntcore.NetworkTableInstance.get_default()
    sample = SampleChecklists(raptaboardlib.Raptaboard())
    opened = network.get_string_topic("/Elastic/SelectedTab").subscribe("")
    ask = network.get_boolean_topic(SHOW_PAGE).get_entry(False)
    sample.periodic(enabled=False, connected=True)
    assert opened.get() != "/raptaboard/Pages/sample-page"
    ask.set(True)
    sample.periodic(enabled=False, connected=True)
    assert opened.get() == "/raptaboard/Pages/sample-page"
    assert not ask.get()
    # The wheel step's own page is there too.
    wheel = network.get_string_topic("/raptaboard/Pages/sample-intake").subscribe("{}")
    assert json.loads(wheel.get())["title"] == "Intake wheel"


def test_the_sample_menus_follow_the_mode_and_their_topics_are_published():
    import json

    import ntcore
    import raptaboardlib
    import tunables
    import wpilib
    from dashboard_test_topics import DashboardTestTopics
    from sample_menus import SampleMenus

    network = ntcore.NetworkTableInstance.get_default()
    # The robot does this as it starts, so its tunables are on NetworkTables.
    tunables.TunableRegistry.register_backend("/", wpilib.NetworkTablesTunableBackend(network, "/Tunables"))
    topics = DashboardTestTopics()
    menus = SampleMenus(raptaboardlib.Raptaboard())

    def there() -> set[str]:
        found = {}
        for topic in network.get_topics("/raptaboard/Menus/"):
            item = json.loads(network.get_entry(topic.get_name()).get_string("{}"))
            found[item["title"]] = item["topic"]
        names = {topic.get_name() for topic in network.get_topics()}
        for topic in found.values():
            assert topic in names or f"{topic}/options" in names, topic
        return set(found)

    try:
        menus.periodic(enabled=False, utility=False)
        assert there() == {"Auto", "Quiet", "Battery"}
        menus.periodic(enabled=False, utility=True)
        assert there() == {"Test", "Quiet", "Battery"}
        menus.periodic(enabled=True, utility=True)
        assert there() == {"Test"}
        menus.periodic(enabled=True, utility=False)
        assert there() == set()
    finally:
        tunables.TunableRegistry.reset()
    del topics
