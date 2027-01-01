"""
The page for picking a characterization test, on the whole simulated robot.

Tests written by Claude.
"""

import doctest
import importlib

import ntcore

from commands.drive.characterization_page import BLOCKS, CARPET, CHOOSER, characterization_page
from utils.controller.config_io import load_config


def test_examples_in_docstrings():
    result = doctest.testmod(importlib.import_module("commands.drive.characterization_page"))
    assert result.attempted > 0
    assert result.failed == 0


def test_the_page_and_its_chooser_are_on_the_robot(control, robot):
    network = ntcore.NetworkTableInstance.get_default()
    everything = ntcore.MultiSubscriber(network, ["/"])
    with control.run_robot():
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        names = {topic.get_name() for topic in network.get_topics()}
        assert "/raptaboard/Pages/characterization" in names
        assert f"{CHOOSER}/options" in names
    everything.close()


def test_every_test_says_where_the_robot_must_be(control, robot):
    """A new test must be in the page's BLOCKS or CARPET."""
    for name in robot.characterization.names:
        kind = name.split(":")[0].split(" (")[0]
        assert (kind in BLOCKS) != (kind in CARPET), name


def test_the_hints_match_the_controller_map():
    """The hints are only text, so this keeps them right when a button in the YAML file changes."""
    controllers = load_config("data/inputs/swerve_test_bot.yaml").controllers.values()
    driver = next(controller for controller in controllers if controller.name == "Driver")
    names = {"face_down": "a_button", "face_right": "b_button", "left_bumper": "left_bumper"}
    actions = {"Run the picked test": "run_test", "Next test": "next_test", "Previous test": "previous_test"}
    hints = characterization_page().hints
    assert len(hints) == 3
    for hint in hints:
        assert hint["controller"]["port"] == driver.port
        assert driver.bindings[names[hint["controller"]["button"]]] == [f"characterization.{actions[hint['title']]}"]
