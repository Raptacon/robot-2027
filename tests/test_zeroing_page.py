"""
The swerve zeroing page on the whole simulated robot.

Tests written by Claude. The page names its topics as text, so this checks
that the robot really has every one, and that Calibrate fills in the offsets.
"""

import doctest
import importlib

import ntcore
import pytest

from commands.drive.zeroing_page import CALIBRATE, OFFSETS, zeroing_page


def test_examples_in_docstrings():
    result = doctest.testmod(importlib.import_module("commands.drive.zeroing_page"))
    assert result.attempted > 0
    assert result.failed == 0


def test_every_topic_is_on_the_robot(control, robot):
    network = ntcore.NetworkTableInstance.get_default()
    everything = ntcore.MultiSubscriber(network, ["/"])

    def names():
        return {topic.get_name() for topic in network.get_topics()}

    with control.run_robot():
        control.step_timing(seconds=1.0, autonomous=False, enabled=False)
        # Looked for before pressing it: a press from here would create it.
        assert CALIBRATE in names()
        press = network.get_boolean_topic(CALIBRATE).publish()
        press.set(True)
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert network.get_entry(f"{OFFSETS}/status").get_string("").startswith("Calibrated")
        lines = network.get_entry(f"{OFFSETS}/python").get_string("")
        assert len(lines.splitlines()) == 6, "one line per corner, to copy"
        page = zeroing_page([corner.name for corner in robot.drivetrain.config.corners])
        wanted = {w.settings["topic"] for w, _ in page.placed if "topic" in w.settings}
        assert wanted - names() == set()
        assert "/raptaboard/Pages/swerve-zeroing" in names(), "one of raptaboard's Robot pages"
        press.close()
    everything.close()


def test_every_deck_has_both_controls():
    page = zeroing_page(["frontLeft", "frontRight", "backLeft", "backRight"])
    for model, keys in page.decks.items():
        assert len(keys) == 6, model
        assert [key.title for key, _ in keys[:2]] == ["Calibrate", "Loosen"]


def test_the_lines_to_paste_can_be_copied():
    copied = [w for w, _ in zeroing_page(["frontLeft"]).placed if w.settings.get("copy_button")]
    assert [w.settings["topic"] for w in copied] == [f"{OFFSETS}/python"]


@pytest.mark.parametrize("count", [1, 4])
def test_one_row_per_corner(count):
    page = zeroing_page(["frontLeft", "frontRight", "backLeft", "backRight"][:count])
    assert sum(w.title == "Encoder" for w, _ in page.placed) == count
