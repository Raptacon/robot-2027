"""
Checkout checklists (``raptaboard_robot/``): describing them, the checks, and what goes over NetworkTables.

Sensors and the time are made up, so nothing here waits.

Tests written by Claude.
"""

import doctest
import importlib
import json

import ntcore
import pytest

from raptaboard_robot import (
    Checklist,
    ChecklistError,
    Page,
    beam_break,
    graph,
    light,
    moved,
    number,
    pressed,
    seen,
    within,
)
from raptaboard_robot.checklists import SKIP_REASONS
from raptaboard_robot.checkout import Checkout
from raptaboard_robot.code_version import code_version
from raptaboard_robot.open_step import OpenStep


@pytest.mark.parametrize("name", ["checks", "checklists", "open_step", "checkout"])
def test_examples(name):
    result = doctest.testmod(importlib.import_module(f"raptaboard_robot.{name}"))
    assert result.failed == 0


class Bench:
    """A list's first step, open, with made-up sensors and time."""

    def __init__(self, checklist):
        self.now = 100.0
        self.step = checklist.steps[0]
        self.open_again()

    def open_again(self):
        """What raptaboard does at the start, and for "Try again"."""
        self.open, self.answered = OpenStep(self.step, self.now), False

    def wait(self, seconds, loop=0.02):
        for _ in range(round(seconds / loop)):
            self.now += loop
            self.open.update(self.now, answered=self.answered)

    def yes(self):
        self.answered = True
        self.wait(0.02)

    @property
    def at(self):
        return self.open.phase, self.open.message

    @property
    def found(self):
        """How it went: whether it passed, and what was measured or what's wrong."""
        found = self.open.found
        return found and (found.passed, found.measured if found.passed else found.reason)


class Sensor:
    """A sensor whose value the test sets."""

    def __init__(self, value):
        self.value = value

    def __call__(self):
        return self.value


def one(kind, *args, **more):
    """A list with one step, "it"."""
    checklist = Checklist("list", "List")
    getattr(checklist, kind)("it", "Do it", *args, **more)
    return checklist


class TestDescribing:
    def test_what_the_dashboard_gets(self):
        feeder = Checklist("feeder", "Feeder", skip_reasons=["Feeder is off"])
        feeder.watch(
            "beam", "Block it", beam_break(Sensor(False)), "By hand", ask="Broken?", limit_s=60, live=["/a"], widgets=[]
        )
        feeder.confirm("hood", "Hood", skip_reasons=["Hood is locked"])
        after = Checklist("after", "After", when="match", text="Do this first")
        after.enter("volts", "Battery", unit="V", low=0, high=15)
        after.sublist(feeder)
        assert feeder.to_dict()["steps"][0] == {
            "id": "beam",
            "kind": "watch",
            "title": "Block it",
            "text": "By hand",
            "live": ["/a"],
            "verdict": "both",
            "ask": "Broken?",
            "acknowledge": True,
            "limit_s": 60,
        }
        assert feeder.to_dict()["steps"][1]["skip_reasons"] == ["Hood is locked", "Feeder is off", *SKIP_REASONS]
        shown = after.to_dict()
        assert (shown["when"], shown["text"], shown["skip_reasons"]) == ("match", "Do this first", list(SKIP_REASONS))
        assert shown["steps"][0] == {
            "id": "volts",
            "kind": "enter",
            "title": "Battery",
            "unit": "V",
            "min": 0,
            "max": 15,
            "value": "number",
        }
        assert shown["steps"][1] == {
            "id": "feeder",
            "kind": "list",
            "title": "Feeder",
            "list": "feeder",
            "skip_reasons": ["Feeder is off", *SKIP_REASONS],
        }

    @pytest.mark.parametrize(
        ("make", "says"),
        [
            (lambda: Checklist("After match", "A"), "small letters"),
            (lambda: Checklist("a", " "), "title"),
            (lambda: Checklist("a", "A", when="never"), "match, day"),
            (lambda: Checklist("a", "A", skip_reasons="Broken"), "is a list"),
            (lambda: Checklist("a", "A", skip_reasons=[" "]), "1 to 80"),
            (lambda: one("confirm", live=["Telemetry/x"]), "start with '/'"),
            (lambda: one("confirm", live="/x"), "list of topics"),
            (lambda: one("watch", True), "needs a check"),
            (lambda: one("watch", seen(bool), verdict="both"), "needs an ask"),
            (lambda: one("watch", seen(bool), ask="Ok?", verdict="robot"), "has no ask"),
            (lambda: one("watch", seen(bool), limit_s=0), "more than 0"),
            (lambda: one("enter", low=5, high=1), "above high"),
            (lambda: one("enter", choices=["a", "a"]), "twice"),
            (lambda: one("enter", choices=["a"], unit="V"), "only for a number"),
            (lambda: one("enter", choices=["a"], words=True), "not both"),
            (lambda: one("enter", choices="ab"), "is a list"),
        ],
    )
    def test_mistakes(self, make, says):
        with pytest.raises(ChecklistError, match=says):
            make()

    def test_a_steps_graph_shows_enough_to_review(self):
        checklist = Checklist("arm", "Arm")
        speed = "/Telemetry/Arm/rpm"
        checklist.confirm("usual", "Look", widgets=[graph(speed)])
        checklist.confirm("own", "Look", widgets=[graph(speed, time_displayed=5.0, history_kept=20.0)])
        still = seen(lambda: True, "Wait")
        checklist.watch("long", "Watch", still, limit_s=60.0, widgets=[graph(speed)])
        checklist.watch("longest", "Watch", still, limit_s=600.0, widgets=[graph(speed)])
        checklist.watch("short", "Watch", still, limit_s=60.0, widgets=[graph(speed, time_displayed=5.0)])
        checklist.watch("longer", "Watch", still, limit_s=60.0, widgets=[graph(speed, time_displayed=90.0)])
        shown = [step.shown["widgets"][0]["properties"] for step in checklist.steps]
        assert [(p["time_displayed"], p["history_kept"]) for p in shown] == [
            (30.0, 300.0),
            (5.0, 20.0),
            (75.0, 300.0),
            (615.0, 300.0),
            (60.0, 300.0),
            (90.0, 300.0),
        ]

    def test_widgets_on_a_step(self):
        checklist = Checklist("arm", "Arm")
        wide = graph("/Telemetry/Arm/angle_rad", size=(4, 2))
        checklist.confirm("look", "Look", widgets=[wide, light("/Telemetry/Arm/ok")])
        checklist.watch("beam", "Beam", beam_break(lambda: False))
        checklist.watch("own", "Own", beam_break(lambda: False), widgets=[wide])
        checklist.watch("none", "None", beam_break(lambda: False), widgets=[])
        checklist.watch("seen", "Seen", seen(lambda: True))
        look, beam, own, *without = [step.shown for step in checklist.steps]
        assert [(w["type"], w["x"], w["width"]) for w in look["widgets"]] == [
            ("Graph", 0, 512),
            ("Boolean Box", 512, 128),
        ]
        settings = beam["widgets"][0]["properties"]
        assert (settings["true_text"], settings["false_text"]) == ("broken", "clear")
        assert [w["type"] for w in own["widgets"]] == ["Graph"]
        assert all("widgets" not in step for step in without)

    @pytest.mark.parametrize(
        ("widgets", "says"),
        [
            (light("/a"), "is a list"),
            ([light("/a", at=(0, 0)), light("/b", at=(0, 0))], "on top of"),
            ([light("/a", size=(25, 1))], "outside"),
        ],
    )
    def test_mistakes_in_a_steps_widgets(self, widgets, says):
        with pytest.raises(ChecklistError, match=says):
            Checklist("arm", "Arm").confirm("look", "Look", widgets=widgets)

    def test_mistakes_between_steps_and_lists(self):
        a, b = one("confirm"), Checklist("b", "B")
        with pytest.raises(ChecklistError, match="already has a step"):
            a.confirm("it", "Again")
        with pytest.raises(ChecklistError, match="no steps"):
            b.check()
        b.sublist(a)
        with pytest.raises(ChecklistError, match="already has the list"):
            b.sublist(a, id="again")
        with pytest.raises(ChecklistError, match="contain itself"):
            a.sublist(b)
        b.sublist(one("confirm"), id="other")
        with pytest.raises(ChecklistError, match="Two different checklists"):
            b.check()


class TestChecks:
    def test_moved(self):
        position = Sensor(3.0)
        bench = Bench(one("watch", moved(position, at_least=0.5, unit="turns")))
        bench.wait(1)
        assert bench.at == ("waiting", "Move it at least 0.5 turns")
        position.value = 2.4
        bench.wait(0.1)
        assert (bench.at, bench.found) == (("done", ""), (True, "moved 0.6 turns"))
        # Still turning: it says where it is now, for as long as the step is open.
        position.value = 1.75
        bench.wait(5)
        assert bench.open.says() == {
            "phase": "done",
            "passed": True,
            "measured": "moved 0.6 turns",
            "reads": "1.25 turns",
        }

    def test_starting_over(self):
        volts = Sensor(12.0)
        bench = Bench(one("watch", within(volts, 12.5, tolerance=0.7, for_s=1, unit="V"), limit_s=3))
        bench.wait(1.1)
        assert bench.found == (True, "12 V for 1.0 s")
        bench.open_again()
        assert (bench.at[0], bench.found) == ("waiting", None)
        bench.wait(1.1)
        # A reading that's lost after it worked doesn't lose the result.
        volts.value = None
        bench.wait(1)
        assert bench.found == (True, "12 V for 1.0 s")
        assert "reads" not in bench.open.says()

    def test_which_steps_wait_for_the_operator(self):
        def step(check, **more):
            return one("watch", check, **more).steps[0].shown.get("acknowledge")

        turned = moved(lambda: 0.0, at_least=1)
        assert step(turned) is True
        assert step(within(lambda: 0.0, 1, tolerance=1)) is True
        assert step(turned, acknowledge=False) is None
        assert step(turned, ask="Did it?") is True
        assert step(beam_break(lambda: False)) is True
        assert step(pressed(lambda: False), ask="Did it?") is True
        assert step(pressed(lambda: False), acknowledge=False) is None
        assert step(seen(lambda: True)) is None
        assert step(seen(lambda: True), acknowledge=True) is True

    def test_one_reads_right_with_a_unit(self):
        bench = Bench(one("watch", moved(Sensor(0.0), at_least=1, unit="turns")))
        assert bench.open.message == "Move it at least 1.0 turns"

    def test_moved_never_passes_without_a_number(self):
        position = Sensor(0.0)
        bench = Bench(one("watch", moved(position, at_least=0.5)))
        position.value = float("nan")
        bench.wait(1)
        assert bench.at[0] == "waiting"

    def test_moved_too_little_says_how_far(self):
        position = Sensor(0.0)
        bench = Bench(one("watch", moved(position, at_least=0.5), limit_s=2))
        position.value = 0.1
        bench.wait(1.9)
        assert bench.at[0] == "waiting"
        bench.wait(0.2)
        assert bench.found == (False, "It has to move 0.5")
        says = bench.open.says()
        assert (says["passed"], says["measured"], says["reason"]) == (False, "moved 0.1", "It has to move 0.5")

    def test_within_has_to_stay_there(self):
        volts = Sensor(12.5)
        bench = Bench(one("watch", within(volts, 12.5, tolerance=0.2, for_s=1)))
        bench.wait(0.8)
        volts.value = 11
        bench.wait(0.1)
        volts.value = 12.6
        bench.wait(0.8)
        assert bench.at[0] == "waiting"
        bench.wait(0.4)
        assert bench.found == (True, "12.6 for 1.0 s")

    def test_seen_with_a_time_limit(self):
        bench = Bench(one("watch", seen(lambda: False, "Plug it in"), limit_s=3))
        assert bench.open.message == "Plug it in"
        bench.wait(3.1)
        assert bench.found == (False, "Took longer than 3 s")

    def test_a_check_with_a_mistake_fails_the_step_not_the_robot(self):
        bench = Bench(one("watch", seen(lambda: 1 / 0)))
        passed, reason = bench.found
        assert not passed and "division by zero" in reason

    @pytest.mark.parametrize(("make", "on"), [(beam_break, "broken"), (pressed, "pressed")])
    def test_on_and_off(self, make, on):
        sensor = Sensor(False)
        bench = Bench(one("watch", make(sensor)))
        bench.wait(1)
        sensor.value = True
        bench.wait(1)
        assert bench.at[0] == "waiting"
        sensor.value = False
        bench.wait(0.4)
        assert bench.at[0] == "waiting", "it has to stay off for a moment"
        bench.wait(0.2)
        passed, measured = bench.found
        assert passed and measured.startswith(f"{on} for 1.0 s, then ")

    def test_a_beam_stuck_on_broken_fails_at_once(self):
        assert Bench(one("watch", beam_break(Sensor(True)), ask="Broken?")).found[0] is False

    def test_the_question_comes_while_the_beam_is_blocked(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam), ask="Broken?"))
        beam.value = True
        bench.wait(0.1)
        assert bench.at == ("asking", "Keep the beam blocked")
        # The hand slips: no question until it's blocked again.
        beam.value = False
        bench.wait(0.1)
        assert bench.at == ("waiting", "Block the beam")
        beam.value = True
        bench.wait(0.1)
        bench.yes()
        bench.wait(0.5)
        assert (bench.at, bench.found) == (("waiting", "Now take your hand out"), None)
        beam.value = False
        bench.wait(0.6)
        passed, measured = bench.found
        assert passed and measured.startswith("broken for ")

    def test_an_answer_that_comes_as_the_hand_slips_doesnt_count(self):
        """raptaboard says yes to a question it still shows; the robot no longer asks it."""
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam), ask="Broken?"))
        bench.yes()
        beam.value = True
        bench.answered = False
        bench.wait(0.1)
        assert bench.at[0] == "asking"

    def test_a_beam_that_stays_broken_after_a_yes(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam), ask="Broken?", limit_s=5))
        beam.value = True
        bench.wait(20)  # Waiting for the answer doesn't use up the time.
        assert bench.at[0] == "asking"
        bench.yes()
        bench.wait(5.2)
        assert bench.found == (False, "It never went back to clear")

    def test_sticky_lets_one_person_do_it(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam, sticky=True), ask="Broken?"))
        beam.value = True
        bench.wait(1)
        assert bench.at == ("waiting", "Now take your hand out")
        beam.value = False
        bench.wait(30)
        assert bench.at == ("asking", "Seen: broken for 1.0 s, then clear")
        bench.yes()
        assert bench.found == (True, "broken for 1.0 s, then clear")

    def test_a_flickering_signal_fails(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam)))
        for value in (True, False) * 3:
            beam.value = value
            bench.wait(0.04)
        assert "flickers" in bench.found[1]
        # Also when the operator is quick to say yes.
        bench = Bench(one("watch", beam_break(beam), ask="Broken?"))
        beam.value = True
        bench.wait(0.04)
        bench.yes()
        for value in (False, True) * 3:
            beam.value = value
            bench.wait(0.04)
        assert "flickers" in bench.found[1]

    def test_clear_just_before_the_time_is_up_passes(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam), limit_s=2))
        bench.wait(1)
        beam.value = True
        bench.wait(0.8)
        beam.value = False
        bench.wait(0.3)
        assert bench.found[0]


def nested():
    """after: look, feeder (roller, hood (bolts, limit)), done."""
    hood = Checklist("hood", "Hood")
    hood.confirm("bolts", "Bolts")
    hood.confirm("limit", "Limit")
    feeder = Checklist("feeder", "Feeder")
    feeder.confirm("roller", "Roller")
    feeder.sublist(hood)
    after = Checklist("after", "After match")
    after.confirm("look", "Look")
    after.sublist(feeder)
    after.confirm("done", "Done")
    return after


@pytest.fixture
def nt():
    """NetworkTables of its own, with nothing on the network."""
    instance = ntcore.NetworkTableInstance.create()
    instance.start_local()
    yield instance
    instance.stop_local()
    ntcore.NetworkTableInstance.destroy(instance)


class Dashboard:
    """Keeps the run and reads the robot's answers, as raptaboard does."""

    def __init__(self, nt, checkout, sends="json"):
        self.checkout = checkout
        self.nt = nt
        self.sends = nt.get_string_topic("/Raptaboard/Checklists/Run").publish_ex(
            sends, {}, ntcore.PubSubOptions(send_all=True)
        )
        self.run = {}

    def read(self, name):
        return json.loads(self.nt.get_string_topic(f"/Raptaboard/{name}").subscribe("null").get())

    def send(self, **changes):
        """Change the run, and give what the robot then says about its step."""
        self.run |= changes
        self.sends.set(json.dumps(self.run))
        self.checkout.periodic()
        return self.read("Checklists/Step")

    def open(self, step, path=("after",), **more):
        """Come to a step the robot has a part in."""
        turn = self.run.get("turn", 0) + 1
        return self.send(id="run-1", path=list(path), step=step, turn=turn, open=True, **more)


class TestOnNetworkTables:
    def start(self, nt, sends="json"):
        self.now = 0.0
        self.beam = Sensor(False)
        checkout = Checkout(instance=nt, clock=lambda: self.now, code="main @ 4a40603")
        after = nested()
        after.watch("beam", "Beam", beam_break(self.beam), ask="Broken?")
        checkout.add(after)
        checkout.periodic()
        return Dashboard(nt, checkout, sends)

    def wait(self, dashboard, seconds):
        for _ in range(round(seconds / 0.02)):
            self.now += 0.02
            dashboard.checkout.periodic()

    @pytest.mark.parametrize("sends", ["json", "string"])
    def test_a_step(self, nt, sends):
        """raptaboard's run has the type "json"; another dashboard may send plain strings."""
        dashboard = self.start(nt, sends)
        # Pages and menus publish the version too, and must agree.
        page = Page("bench", "Bench")
        page.row(light("/Bench/beam"))
        page.publish(nt)
        assert nt.get_integer_topic("/Raptaboard/Format").subscribe(0).get() == 2
        assert dashboard.read("Checklists/Lists/after")["code"] == "main @ 4a40603"
        assert dashboard.read("Checklists/Lists/hood")["title"] == "Hood"
        assert dashboard.read("Checklists/Step") == {}
        # A step for the operator alone: the robot has nothing to say.
        assert dashboard.send(id="run-1", path=["after"], step="look", turn=1, open=False) == {}
        about = {"run": "run-1", "turn": 2}
        assert dashboard.open("beam") == about | {"phase": "waiting", "message": "Block the beam"}
        self.beam.value = True
        self.wait(dashboard, 0.1)
        assert dashboard.read("Checklists/Step") == about | {"phase": "asking", "message": "Keep the beam blocked"}
        dashboard.send(answered=True)
        self.beam.value = False
        self.wait(dashboard, 0.6)
        step = dashboard.read("Checklists/Step")
        assert (step["turn"], step["phase"], step["passed"]) == (2, "done", True)
        # Tried again: a new turn, and an answer to the old one is gone.
        assert dashboard.open("beam", answered=False) == {
            "run": "run-1",
            "turn": 3,
            "phase": "waiting",
            "message": "Block the beam",
        }
        assert dashboard.send(open=False) == {}

    def test_the_robot_comes_on_in_the_middle_of_a_run(self, nt):
        """raptaboard's run is there already, and the step starts as soon as robot code does."""
        before = Dashboard(nt, Checkout(instance=nt))
        before.open("beam", results=[{"step": "look", "result": "pass"}])
        again = self.start(nt)
        assert again.checkout.run["results"] == [{"step": "look", "result": "pass"}]
        assert again.read("Checklists/Step")["message"] == "Block the beam"

    def test_raptaboard_closing_ends_the_step(self, nt):
        dashboard = self.start(nt)
        dashboard.open("beam")
        dashboard.sends.close()
        dashboard.checkout.periodic()
        assert (dashboard.checkout.run, dashboard.read("Checklists/Step")) == ({}, {})

    @pytest.mark.parametrize(
        "where", [{"step": "gone"}, {"path": ["gone"]}, {"path": []}, {"path": 3}, {"step": "look"}, {"step": None}]
    )
    def test_a_step_the_code_doesnt_have(self, nt, where):
        """The list raptaboard kept can be older than the robot's code."""
        dashboard = self.start(nt)
        dashboard.open("beam")
        says = dashboard.send(**({"turn": 9} | where))
        assert (says["phase"], says["turn"]) == ("blocked", 9)
        assert "doesn't have this step" in says["message"]

    def test_which_code_and_version_a_list_is(self, nt):
        """The commit is found without being asked for; the version is the team's own."""
        checkout = Checkout(instance=nt)
        look = Checklist("look", "Look", version=" 3 ")
        look.confirm("bumpers", "Bumpers")
        checkout.add(look)
        shown = json.loads(nt.get_string_topic("/Raptaboard/Checklists/Lists/look").subscribe("null").get())
        found = code_version()
        assert (shown["version"], shown.get("code")) == ("3", found.text if found else None)
        with pytest.raises(ChecklistError, match="version is text"):
            Checklist("look", "Look", version=3)

    def test_what_a_check_reads_is_shown_on_its_step(self, nt):
        beam, turns = Sensor(True), Sensor(1.5)
        checklist = Checklist("arm", "Arm")
        checklist.watch("beam", "Beam", beam_break(beam))
        checklist.watch("turn", "Turn", moved(turns, at_least=1, unit="turns"))
        checklist.watch("odd", "Odd", moved(lambda: 1 / 0, at_least=1))
        self.now = 0.0
        checkout = Checkout(instance=nt, clock=lambda: self.now)
        checkout.add(checklist)
        dashboard = Dashboard(nt, checkout)
        steps = dashboard.read("Checklists/Lists/arm")["steps"]
        light, number = (step["widgets"][0]["properties"]["topic"] for step in steps[:2])
        assert (light, number) == (
            "/Raptaboard/Checklists/Readings/arm/beam",
            "/Raptaboard/Checklists/Readings/arm/turn",
        )
        shown = nt.get_boolean_topic(light).subscribe(False)
        dashboard.open("beam", ["arm"])
        assert shown.get()
        # Stuck on: it failed, and the light still follows the sensor.
        assert dashboard.read("Checklists/Step")["passed"] is False
        beam.value = False
        checkout.periodic()
        assert not shown.get()
        assert not nt.get_topic(number).exists(), "only the step it's at"
        dashboard.open("turn", ["arm"])
        moved_so_far = nt.get_double_topic(number).subscribe(-1.0)
        assert moved_so_far.get() == 0.0, "from where the step began, not the encoder's own zero"
        turns.value = 0.75
        checkout.periodic()
        assert moved_so_far.get() == 0.75
        # A sensor that can't be read fails its step, and the robot goes on.
        says = dashboard.open("odd", ["arm"])
        assert says["passed"] is False and "mistake" in says["reason"]

    @pytest.mark.parametrize(
        "text", ["", "hello", "[]", "{}", "3", '{"open": true}', '{"open": "yes", "step": "beam"}']
    )
    def test_nonsense_opens_nothing(self, nt, text):
        dashboard = self.start(nt)
        dashboard.open("beam")
        dashboard.sends.set(text)
        dashboard.checkout.periodic()
        assert dashboard.read("Checklists/Step").get("phase") in (None, "blocked")

    def test_offering_a_list(self, nt):
        dashboard = self.start(nt)
        with pytest.raises(ChecklistError, match="Add the checklist"):
            dashboard.checkout.offer(nested())
        after = dashboard.checkout._lists["after"]
        offered = nt.get_string_topic("/Raptaboard/Checklists/Offer").subscribe("?")
        assert offered.get() == ""
        dashboard.checkout.offer(after)
        assert offered.get() == "after"
        dashboard.open("beam")
        assert offered.get() == ""
        # Not while a run is going on. Once it's over, yes.
        dashboard.checkout.offer(after)
        assert offered.get() == ""
        dashboard.send(open=False, result="pass")
        dashboard.checkout.offer(after)
        assert offered.get() == "after"

    def test_a_steps_page_is_published_with_the_list(self, nt):
        dashboard = self.start(nt)
        arm, motor = Page("arm", "Arm"), Page("motor", "Arm motor")
        for page in (arm, motor):
            page.row(number("/Telemetry/Arm/rpm"))
        inner = Checklist("motor-list", "Motor")
        inner.confirm("spin", "Spin it", page=motor)
        inner.enter("speed", "How fast?", page=arm)
        outer = Checklist("arm-list", "Arm", page=arm)
        outer.confirm("turn", "Turn it")
        outer.sublist(inner)
        dashboard.checkout.add(outer)
        assert dashboard.read("Checklists/Lists/arm-list")["page"] == "arm"
        assert "page" not in dashboard.read("Checklists/Lists/arm-list")["steps"][0]
        assert [step["page"] for step in dashboard.read("Checklists/Lists/motor-list")["steps"]] == ["motor", "arm"]
        assert [dashboard.read(f"Pages/{id}")["title"] for id in ("arm", "motor")] == ["Arm", "Arm motor"]
        arm.withdraw()
        motor.withdraw()

    def test_a_steps_page_with_a_mistake(self):
        checklist = Checklist("arm", "Arm", page=Page("arm", "Arm"))
        checklist.confirm("turn", "Turn it")
        with pytest.raises(ChecklistError, match="has no widgets"):
            checklist.check()
        checklist.page.row(number("/a"))
        other = Page("arm", "Another arm")
        other.row(number("/b"))
        checklist.confirm("spin", "Spin it", page=other)
        with pytest.raises(ChecklistError, match="two different pages"):
            checklist.check()

    def test_two_lists_with_one_id(self, nt):
        dashboard = self.start(nt)
        with pytest.raises(ChecklistError, match="already another"):
            dashboard.checkout.add(nested())
