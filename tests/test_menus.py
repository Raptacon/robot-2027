"""
The menus, checkboxes and labels at the top of raptaboard: the library, and this robot's own.

Tests written by Claude.
"""

import doctest
import importlib
import json
import subprocess

import hal
import ntcore
import pytest
import wpilib
from wpilib.simulation import DriverStationSim

from raptaboard_robot import PageError, checkbox, chooser, info, menu_add, menu_remove
from raptaboard_robot.code_version import CodeVersion, from_deploy, from_git
from raptaboard_robot.pages import FORMAT

BAR = "/raptaboard/Menus/"


@pytest.mark.parametrize("name", ["raptaboard_robot.menus", "raptaboard_robot.code_version"])
def test_examples_in_docstrings(name):
    result = doctest.testmod(importlib.import_module(name))
    assert result.attempted > 0
    assert result.failed == 0


@pytest.fixture
def nt():
    """A NetworkTables of the test's own, with every item taken out before (the examples leave some) and after."""
    network = ntcore.NetworkTableInstance.create()
    network.start_local()
    titles = [f"Item {i}" for i in range(8)] + ["Auto", "Code", "Log extra"]
    for title in titles:
        menu_remove(title)
    yield network
    for title in titles:
        menu_remove(title)


def shown(nt: ntcore.NetworkTableInstance, id: str) -> dict | None:
    """What's published for an item, or None if it isn't there."""
    topic = nt.get_string_topic(BAR + id)
    if not topic.exists():
        return None
    assert topic.get_type_string() == "json"
    return json.loads(topic.subscribe("").get())


class TestLibrary:
    def test_adding_changing_and_removing(self, nt):
        menu_add("Auto", chooser("/Tunables/Auto mode/"), hint="What runs", instance=nt)
        first = shown(nt, "auto")
        assert first is not None
        order = first.pop("order")
        assert first == {
            "id": "auto",
            "title": "Auto",
            "kind": "choices",
            "topic": "/Tunables/Auto mode",
            "row": 3,
            "hint": "What runs",
        }
        assert nt.get_integer_topic("/raptaboard/Format").subscribe(0).get() == FORMAT
        menu_add("Code", info("/Telemetry/Code/version"), row=2, warn=True, instance=nt)
        code = shown(nt, "code")
        assert code["warn"] is True and code["order"] > order
        menu_remove("Auto")
        menu_remove("Auto")
        assert shown(nt, "auto") is None
        menu_add("Auto", checkbox("/Tunables/Auto"), row=1, instance=nt)
        again = shown(nt, "auto")
        assert (again["kind"], again["row"], again["order"]) == ("checkbox", 1, order), "back in its old place"

    def test_a_full_row(self, nt):
        for i in range(6):
            menu_add(f"Item {i}", info("/a"), instance=nt)
        with pytest.raises(PageError, match="row 3 is full"):
            menu_add("Item 6", info("/a"), instance=nt)
        menu_add("Item 5", info("/b"), instance=nt)  # there already, so it only changes
        menu_add("Item 6", info("/a"), row=1, instance=nt)
        menu_add("Item 7", info("/a"), row=1, instance=nt)
        with pytest.raises(PageError, match="row 1 is full"):
            menu_add("Item 5", info("/b"), row=1, instance=nt)
        menu_remove("Item 7")
        menu_add("Item 5", info("/b"), row=1, instance=nt)
        assert shown(nt, "item-5")["row"] == 1

    @pytest.mark.parametrize(
        ("title", "options", "why"),
        [
            ("", {}, "letter or number"),
            ("x" * 25, {}, "at most 24"),
            ("Auto", {"row": 4}, "no row 4"),
            ("Auto", {"hint": "x" * 201}, "hint"),
        ],
    )
    def test_mistakes(self, title, options, why):
        with pytest.raises(PageError, match=why):
            menu_add(title, info("/a"), **options)

    def test_wrong_items(self):
        with pytest.raises(PageError, match="full path"):
            info("Telemetry/Code")
        with pytest.raises(PageError, match="must come from"):
            menu_add("Auto", "/Tunables/Auto mode")


class TestCodeVersion:
    def test_from_deploy(self):
        clean = {"git-hash": "4a4060312345", "git-desc": "v1-3-g4a40603", "git-branch": "main"}
        assert from_deploy(clean).text == "main @ 4a40603"
        assert from_deploy({**clean, "git-desc": "v1-3-g4a40603-dirty"}).changed
        assert from_deploy({**clean, "git-branch": "HEAD"}).text == "4a40603", "no branch checked out"
        assert from_deploy({"deploy-user": "pit"}) is None, "not from a git repository"

    def test_from_git(self, tmp_path):
        assert from_git(tmp_path) is None

        def git(*args: str) -> None:
            who = ("-c", "user.name=Test", "-c", "user.email=test@example.com", "-c", "commit.gpgsign=false")
            subprocess.run(["git", *who, *args], cwd=tmp_path, check=True, capture_output=True)

        git("init", "-b", "pit")
        (tmp_path / "robot.py").write_text("a")
        git("add", ".")
        git("commit", "-m", "first")
        assert not from_git(tmp_path).changed
        assert from_git(tmp_path).branch == "pit"
        (tmp_path / "robot.py").write_text("b")
        version = from_git(tmp_path)
        assert version == CodeVersion("pit", version.commit, True, version.edits)
        assert version.text == f"pit @ {version.commit[:7]} (uncommitted code {version.edits})"
        assert len(version.edits) == 6
        assert from_git(tmp_path) == version, "nothing new"
        # Edited again: the same commit, uncommitted both times, but other code.
        (tmp_path / "robot.py").write_text("c")
        again = from_git(tmp_path)
        assert again.commit == version.commit
        assert again.edits != version.edits

    def test_edits_on_the_robot(self, tmp_path):
        """There's no git on the robot: the files themselves tell two deploys apart."""
        data = {"git-hash": "4a4060312345", "git-desc": "4a40603-dirty", "git-branch": "main"}
        assert from_deploy(data, tmp_path).text == "main @ 4a40603 (uncommitted code)", "no files"

        def deploy(code: str, date: str) -> str:
            (tmp_path / "config").mkdir(exist_ok=True)
            (tmp_path / "config" / "arm.py").write_text(code)
            (tmp_path / "deploy.json").write_text(date)
            (tmp_path / "arm.pyc").write_text(date)
            return from_deploy(data, tmp_path).edits

        first = deploy("LIMIT = 1", "Monday")
        assert deploy("LIMIT = 1", "Tuesday") == first, "deployed again with the same code"
        assert deploy("LIMIT = 2", "Tuesday") != first
        assert from_deploy({**data, "git-desc": "4a40603"}, tmp_path).text == "main @ 4a40603"


def test_the_robots_own_menus_come_and_go(control, robot):
    """Which code it has while disabled, and the tests to run in Utility mode."""
    network = ntcore.NetworkTableInstance.get_default()
    everything = ntcore.MultiSubscriber(network, ["/"])

    def there() -> set[str]:
        return {t.get_name().removeprefix(BAR) for t in network.get_topics() if t.get_name().startswith(BAR)}

    with control.run_robot():
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert there() == {"code"}
        assert network.get_entry("/Telemetry/Code/version").get_string("") != ""
        DriverStationSim.set_robot_mode(hal.RobotMode.UTILITY)
        DriverStationSim.notify_new_data()
        wpilib.simulation.step_timing(0.2)
        assert there() == {"code", "test-to-run"}
        tests = json.loads(network.get_entry(f"{BAR}test-to-run").get_string(""))
        names = {topic.get_name() for topic in network.get_topics()}
        assert f"{tests['topic']}/options" in names, "its chooser is on the robot"
        assert "/Telemetry/Health/DriverStation/mode" in names, "for the Characterization page"
        control.step_timing(seconds=0.5, autonomous=False, enabled=True)
        assert there() == set(), "enabled in teleop: neither"
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert there() == {"code"}
    everything.close()
