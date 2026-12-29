"""
Checkout checklists (``raptaboard_robot/``): describing them, the checks, the rules of a run, and NetworkTables.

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
from raptaboard_robot.run import Refused, Run


@pytest.mark.parametrize("name", ["checks", "checklists", "run", "checkout"])
def test_examples(name):
    result = doctest.testmod(importlib.import_module(f"raptaboard_robot.{name}"))
    assert result.failed == 0


class Bench:
    """A run with made-up sensors and time. Attributes set on it are the sensors."""

    def __init__(self, checklist, by="Sam", stops=False):
        self.now = 100.0
        self.stops = stops  # At each list inside. Otherwise it's started at once.
        self.run = Run(checklist, number=7, by=by, now=self.now)

    def wait(self, seconds, loop=0.02):
        for _ in range(round(seconds / loop)):
            self.now += loop
            self.run.update(self.now)

    def tap(self, action, **more):
        place = self.run.place
        where = {"run": 7, "path": list(place.path), "step": place.step.id, "try": self.run.tries}
        self.run.answer({"action": action} | where | more, now=self.now)
        while not self.stops and action != "back" and self.at[1] == "waiting" and self.run.place.step.kind == "list":
            self.tap("start")

    @property
    def at(self):
        return self.run.place.step.id, self.run.phase

    @property
    def last(self):
        return self.run.results[-1]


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
        assert (bench.at, bench.run.message) == (("it", "waiting"), "Move it at least 0.5 turns")
        position.value = 2.4
        bench.wait(0.1)
        assert (bench.at, bench.run.message) == (("it", "judging"), "moved 0.6 turns")
        # Still turning: it waits, however long that takes, and keeps where it ended.
        position.value = 1.75
        bench.wait(5)
        assert bench.at == ("it", "judging")
        bench.tap("pass")
        assert bench.last["result"] == "pass"
        assert bench.last["measured"] == "moved 0.6 turns, 1.25 turns at the end"
        assert "operator" not in bench.last, "the robot judged it"

    def test_the_operator_can_disagree_or_start_over_before_going_on(self):
        volts = Sensor(12.0)
        bench = Bench(one("watch", within(volts, 12.5, tolerance=0.7, for_s=1, unit="V"), limit_s=3))
        bench.wait(1.1)
        assert bench.at == ("it", "judging")
        bench.tap("retry")
        assert (bench.at, bench.run.results) == (("it", "waiting"), [])
        bench.wait(1.1)
        bench.tap("fail")
        assert bench.at == ("it", "failed")
        assert (bench.last["reason"], bench.last["try"]) == ("The operator said it doesn't work", 1)
        # A reading that's lost after it worked doesn't lose the result.
        bench.tap("retry")
        bench.wait(1.1)
        volts.value = None
        bench.tap("pass")
        assert (bench.last["result"], bench.last["measured"]) == ("pass", "12 V for 1.0 s")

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

    def test_a_yes_that_ends_the_step_needs_no_next(self):
        turns = Sensor(0.0)
        bench = Bench(one("watch", moved(turns, at_least=1, unit="turns"), ask="Did it turn?"))
        turns.value = 1.0
        bench.wait(0.1)
        assert bench.at == ("it", "judging") and "passed" not in bench.run.state(), "a question"
        with pytest.raises(Refused, match="Answer the question first"):
            bench.tap("retry")
        bench.tap("pass")
        assert (bench.run.phase, bench.last["measured"]) == ("finished", "moved 1.0 turns")

    def test_a_beam_waits_to_be_seen(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam)))
        for beam.value in (True, False):
            bench.wait(1)
        assert bench.at == ("it", "judging") and bench.run.state()["passed"]
        said = bench.run.message
        bench.tap("pass")
        assert bench.last["measured"] == said == "broken for 1.0 s, then clear"

    def test_a_step_can_go_on_by_itself(self):
        bench = Bench(one("watch", moved(Sensor(0.0), at_least=0.0, unit="turns"), acknowledge=False))
        bench.wait(0.1)
        assert (bench.last["result"], bench.last["measured"]) == ("pass", "moved 0 turns")

    def test_one_reads_right_with_a_unit(self):
        bench = Bench(one("watch", moved(Sensor(0.0), at_least=1, unit="turns")))
        assert bench.run.message == "Move it at least 1.0 turns"

    def test_moved_never_passes_without_a_number(self):
        position = Sensor(0.0)
        bench = Bench(one("watch", moved(position, at_least=0.5)))
        position.value = float("nan")
        bench.wait(1)
        assert bench.at == ("it", "waiting")

    def test_moved_too_little_says_how_far(self):
        position = Sensor(0.0)
        bench = Bench(one("watch", moved(position, at_least=0.5), limit_s=2))
        position.value = 0.1
        bench.wait(1.9)
        assert bench.at == ("it", "waiting")
        bench.wait(0.2)
        assert bench.at == ("it", "failed")
        assert (bench.last["measured"], bench.last["reason"]) == ("moved 0.1", "It has to move 0.5")

    def test_within_has_to_stay_there(self):
        volts = Sensor(12.5)
        bench = Bench(one("watch", within(volts, 12.5, tolerance=0.2, for_s=1)))
        bench.wait(0.8)
        volts.value = 11
        bench.wait(0.1)
        volts.value = 12.6
        bench.wait(0.8)
        assert bench.at == ("it", "waiting")
        bench.wait(0.4)
        assert bench.run.phase == "judging"
        bench.tap("pass")
        assert bench.last["measured"] == "12.6 for 1.0 s", "the same at the end, so said once"

    def test_seen_with_a_time_limit(self):
        bench = Bench(one("watch", seen(lambda: False, "Plug it in"), limit_s=3))
        assert bench.run.message == "Plug it in"
        bench.wait(3.1)
        assert bench.last["reason"] == "Took longer than 3 s"

    def test_a_check_with_a_mistake_fails_the_step_not_the_robot(self):
        bench = Bench(one("watch", seen(lambda: 1 / 0)))
        assert bench.at == ("it", "failed")
        assert "division by zero" in bench.last["reason"]

    @pytest.mark.parametrize(("make", "on"), [(beam_break, "broken"), (pressed, "pressed")])
    def test_on_and_off(self, make, on):
        sensor = Sensor(False)
        bench = Bench(one("watch", make(sensor)))
        bench.wait(1)
        sensor.value = True
        bench.wait(1)
        assert bench.at == ("it", "waiting")
        sensor.value = False
        bench.wait(0.4)
        assert bench.at == ("it", "waiting"), "it has to stay off for a moment"
        bench.wait(0.2)
        bench.tap("pass")
        assert bench.last["result"] == "pass"
        assert bench.last["measured"].startswith(f"{on} for 1.0 s, then ")

    def test_a_beam_stuck_on_broken_fails_at_once(self):
        bench = Bench(one("watch", beam_break(Sensor(True)), ask="Broken?"))
        assert bench.at == ("it", "failed")
        assert bench.last["robot"] == "fail"
        assert "operator" not in bench.last

    def test_the_question_comes_while_the_beam_is_blocked(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam), ask="Broken?"))
        beam.value = True
        bench.wait(0.1)
        assert (bench.at, bench.run.message) == (("it", "judging"), "Keep the beam blocked")
        # The hand slips: no question until it's blocked again.
        beam.value = False
        bench.wait(0.1)
        assert (bench.at, bench.run.message) == (("it", "waiting"), "Block the beam")
        with pytest.raises(Refused, match="The robot decides"):
            bench.tap("pass")
        beam.value = True
        bench.wait(0.1)
        bench.tap("pass")
        bench.wait(0.5)
        assert (bench.at, bench.run.message) == (("it", "waiting"), "Now take your hand out")
        assert "passed" not in bench.run.state()
        beam.value = False
        bench.wait(0.6)
        # The question is answered. It waits for Next, so the step doesn't vanish as the hand comes out.
        assert bench.at == ("it", "judging") and bench.run.state()["passed"]
        assert bench.run.message.startswith("broken for ")
        bench.wait(30)
        assert bench.run.results == []
        bench.tap("pass")
        assert (bench.last["result"], bench.last["robot"], bench.last["operator"]) == ("pass", "pass", "pass")

    def test_after_a_yes_it_can_still_be_failed_or_started_over(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam), ask="Broken?"))

        def block():
            beam.value = True
            bench.wait(0.1)
            bench.tap("pass")
            beam.value = False
            bench.wait(0.6)
            assert bench.run.waits_for_next

        block()
        bench.tap("retry")
        assert (bench.at, bench.run.message, bench.run.results) == (("it", "waiting"), "Block the beam", [])
        block()
        bench.tap("fail")
        assert (bench.last["robot"], bench.last["operator"]) == ("pass", "fail")
        assert bench.last["reason"] == "The operator said it doesn't work"

    def test_the_operator_says_no(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam), ask="Broken?"))
        beam.value = True
        bench.wait(0.1)
        bench.tap("fail", note="It was my sleeve")
        assert bench.at == ("it", "failed")
        assert (bench.last["robot"], bench.last["operator"]) == ("pass", "fail")
        assert (bench.last["reason"], bench.last["note"]) == ("The operator said no", "It was my sleeve")

    def test_a_beam_that_stays_broken_after_a_yes(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam), ask="Broken?", limit_s=5))
        beam.value = True
        bench.wait(20)  # Waiting for the answer doesn't use up the time.
        assert bench.at == ("it", "judging")
        bench.tap("pass")
        bench.wait(5.2)
        assert (bench.last["robot"], bench.last["operator"]) == ("fail", "pass")
        assert bench.last["reason"] == "It never went back to clear"

    def test_sticky_lets_one_person_do_it(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam, sticky=True), ask="Broken?"))
        beam.value = True
        bench.wait(1)
        assert (bench.at, bench.run.message) == (("it", "waiting"), "Now take your hand out")
        beam.value = False
        bench.wait(30)
        assert (bench.at, bench.run.message) == (("it", "judging"), "Seen: broken for 1.0 s, then clear")
        bench.tap("pass")
        bench.wait(0.1)
        assert bench.last["measured"] == "broken for 1.0 s, then clear"

    def test_a_flickering_signal_fails(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam)))
        for value in (True, False) * 3:
            beam.value = value
            bench.wait(0.04)
        assert "flickers" in bench.last["reason"]
        # Also when the operator is quick to say yes.
        bench = Bench(one("watch", beam_break(beam), ask="Broken?"))
        beam.value = True
        bench.wait(0.04)
        bench.tap("pass")
        for value in (False, True) * 3:
            beam.value = value
            bench.wait(0.04)
        assert "flickers" in bench.last["reason"]
        assert bench.last["operator"] == "pass"

    def test_clear_just_before_the_time_is_up_passes(self):
        beam = Sensor(False)
        bench = Bench(one("watch", beam_break(beam), limit_s=2))
        bench.wait(1)
        beam.value = True
        bench.wait(0.8)
        beam.value = False
        bench.wait(0.3)
        bench.tap("pass")
        assert bench.last["result"] == "pass"

    def test_only_the_operator_decides(self):
        bench = Bench(one("watch", moved(Sensor(0.0), at_least=1), verdict="operator", ask="Did it?", limit_s=1))
        bench.wait(1.1)
        assert bench.at == ("it", "judging")
        bench.tap("pass")
        assert bench.last["result"] == "pass"
        assert not {"robot", "operator", "reason"} & set(bench.last)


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


def summary(run):
    return [(r["step"], r["try"], r["result"]) for r in run.results]


class TestRules:
    def test_skipping_the_rest_of_a_list_does_not_hide_a_failure(self):
        bench = Bench(nested())
        bench.tap("pass")
        bench.tap("fail")
        path = ["after"]
        bench.run.answer(
            {"action": "skip", "run": 7, "path": path, "step": "feeder", "try": 1, "reason": "No time"}, now=bench.now
        )
        assert bench.last["result"] == "skip"
        bench.tap("pass")
        assert bench.run.state()["result"] == "fail"

    def test_all_the_way_through(self):
        bench = Bench(nested())
        paths = []
        while bench.run.phase != "finished":
            paths.append("/".join([*bench.run.place.path, bench.run.place.step.id]))
            bench.wait(2)
            bench.tap("pass")
        assert paths == [
            "after/look",
            "after/feeder/roller",
            "after/feeder/hood/bolts",
            "after/feeder/hood/limit",
            "after/done",
        ]
        steps = ["look", "roller", "bolts", "limit", "hood", "feeder", "done"]
        assert summary(bench.run) == [(step, 1, "pass") for step in steps]
        assert bench.run.results[4] == {
            "path": ["after", "feeder"], "step": "hood", "try": 1, "result": "pass", "by": "Sam"
        }  # fmt: skip
        assert (bench.run.state()["result"], bench.run.results[0]["seconds"]) == ("pass", 2.0)

    def test_a_failed_step_waits_then_can_be_tried_again(self):
        bench = Bench(nested())
        bench.tap("fail", note="Loose bumper")
        assert (bench.at, bench.run.tries, bench.last["note"]) == (("look", "failed"), 1, "Loose bumper")
        bench.wait(5)
        bench.tap("note", note="Front left bumper")
        assert bench.last["note"] == "Front left bumper"
        bench.tap("retry")
        assert (bench.at, bench.run.tries) == (("look", "waiting"), 2)
        bench.tap("pass")
        assert summary(bench.run) == [("look", 1, "fail"), ("look", 2, "pass")]
        assert "note" not in bench.last

    def test_going_on_after_a_fail_fails_the_lists_around_it(self):
        bench = Bench(nested())
        for action in ["pass", "pass", "fail", "next", "pass", "pass"]:
            bench.tap(action)
        assert [r["result"] for r in bench.run.results if r["step"] in ("hood", "feeder")] == ["fail", "fail"]
        assert bench.run.state()["result"] == "fail"

    def test_a_skip_needs_a_reason(self):
        bench = Bench(nested())
        for reason in [None, " "]:
            with pytest.raises(Refused, match="reason"):
                bench.tap("skip", reason=reason)
        bench.tap("skip", reason="Checked by hand", by="Alex")
        assert (bench.last["reason"], bench.last["by"]) == ("Checked by hand", "Alex")
        while bench.run.phase != "finished":
            bench.tap("pass")
        assert (bench.run.state()["result"], bench.last["by"]) == ("skip", "Alex")

    def test_skipping_a_whole_list(self):
        bench = Bench(nested())
        bench.tap("pass")
        bench.tap("pass")
        bench.tap("skip", path=["after"], step="feeder", reason="Feeder is off the robot")
        assert bench.at == ("done", "waiting")
        assert summary(bench.run) == [("look", 1, "pass"), ("roller", 1, "pass"), ("feeder", 1, "skip")]
        # The list inside it only.
        bench = Bench(nested())
        bench.tap("pass")
        bench.tap("pass")
        bench.tap("skip", path=["after", "feeder"], step="hood", reason="Hood is locked")
        assert bench.at == ("done", "waiting")
        assert summary(bench.run)[-2:] == [("hood", 1, "skip"), ("feeder", 1, "skip")]
        assert bench.last["reason"] == "Some steps were skipped"

    def test_a_list_inside_is_a_stop_of_its_own(self):
        bench = Bench(nested(), stops=True)
        with pytest.raises(Refused, match="no list to start"):
            bench.tap("start")
        bench.tap("pass")
        assert (bench.at, bench.run.place.path) == (("feeder", "waiting"), ("after",))
        for action in ("pass", "fail"):
            with pytest.raises(Refused, match="Start this list, or skip it"):
                bench.tap(action)
        with pytest.raises(Refused, match="notes go with"):
            bench.tap("note", note="Hello")
        with pytest.raises(Refused, match="isn't done"):
            bench.tap("next")
        bench.tap("start")
        assert bench.at == ("roller", "waiting")
        bench.tap("pass")
        # The list inside that one, skipped before it starts. It was the last step of Feeder.
        assert (bench.at, bench.run.place.path) == (("hood", "waiting"), ("after", "feeder"))
        bench.tap("skip", reason="Hood is locked")
        assert bench.at == ("done", "waiting")
        assert summary(bench.run)[2:] == [("hood", 1, "skip"), ("feeder", 1, "skip")]
        # All of Feeder: what it would have done isn't in the log.
        bench = Bench(nested(), stops=True)
        bench.tap("pass")
        bench.tap("skip", reason="Feeder is off the robot")
        assert (bench.at, summary(bench.run)) == (("done", "waiting"), [("look", 1, "pass"), ("feeder", 1, "skip")])
        # Back to it, and on again: past the whole list, and its result stays.
        bench.tap("back")
        assert bench.at == ("limit", "waiting")
        for _ in range(4):
            bench.tap("back")
        assert (bench.at, bench.run.tries) == (("feeder", "waiting"), 2)
        bench.tap("next")
        assert (bench.at, len(bench.run.results)) == (("done", "waiting"), 2)

    def test_going_back_keeps_what_was_done(self):
        bench = Bench(nested())
        with pytest.raises(Refused, match="first step"):
            bench.tap("back")
        bench.tap("pass")
        bench.tap("pass")
        for step in ["hood", "roller", "feeder", "look"]:
            bench.tap("back")
            assert bench.at == (step, "waiting")
        assert bench.run.tries == 2
        bench.tap("next")
        bench.tap("fail")
        assert summary(bench.run) == [("look", 1, "pass"), ("roller", 1, "pass"), ("roller", 2, "fail")]
        bench.tap("next")
        with pytest.raises(Refused, match="isn't done"):
            bench.tap("next")

    def test_a_late_or_doubled_tap_doesnt_pass_the_next_step(self):
        bench = Bench(nested())
        first = {"action": "pass", "run": 7, "path": ["after"], "step": "look", "try": 1}
        bench.run.answer(first, now=bench.now)
        with pytest.raises(Refused, match="earlier step"):
            bench.run.answer(first, now=bench.now)
        with pytest.raises(Refused, match="over"):
            bench.run.answer(first | {"run": 6}, now=bench.now)
        assert bench.at == ("feeder", "waiting")

    def test_ending_early(self):
        bench = Bench(nested())
        bench.tap("pass")
        bench.run.answer({"action": "end", "run": 7}, now=bench.now)
        assert bench.last["result"] == "stopped"
        assert bench.last["reason"] == "Ended early"
        assert (bench.run.phase, bench.run.state()["result"]) == ("finished", "stopped")
        with pytest.raises(Refused, match="over"):
            bench.tap("pass")

    @pytest.mark.parametrize(
        ("step", "value", "says"),
        [
            ({"low": 0, "high": 15, "unit": "V"}, 12.7, None),
            ({"low": 0, "high": 15, "unit": "V"}, 16, "at most 15 V"),
            ({"low": 0}, -1, "at least 0"),
            ({}, "12", "a number"),
            ({}, True, "a number"),
            ({}, float("nan"), "a number"),
            ({"choices": ["A", "B"]}, "B", None),
            ({"choices": ["A", "B"]}, "C", "isn't one"),
            ({"words": True}, "Battery 7", None),
            ({"words": True}, " ", "empty"),
        ],
    )
    def test_entering(self, step, value, says):
        bench = Bench(one("enter", **step))
        if says is None:
            bench.tap("enter", value=value)
            assert (bench.last["value"], bench.last["result"]) == (value, "pass")
        else:
            with pytest.raises(Refused, match=says):
                bench.tap("enter", value=value, by="Alex")
            assert (bench.at, bench.run.by) == (("it", "waiting"), "Sam")
        with pytest.raises(Refused):
            Bench(one("enter", **step)).tap("pass")

    def test_saving_and_loading_at_every_step(self):
        """A run carried on from a file ends the same as one that never stopped."""
        beam = Sensor(False)

        def make():
            checklist = nested()
            checklist.watch("beam", "Beam", beam_break(beam), ask="Broken?")
            return checklist

        def go(stop_and_load):
            bench = Bench(make())
            actions = iter(["fail", "retry", "pass", "pass", "skip", "pass", "back", "next", "fail", "next"])
            while bench.run.phase != "finished":
                if bench.run.place.step.id == "beam":
                    beam.value = bench.run.phase == "waiting" and not bench.run._answered
                    bench.wait(0.1)
                    if bench.run.phase == "judging" and not stop_and_load:
                        bench.tap("pass")
                    elif bench.run.phase == "judging":
                        # Picked up in the middle, the check starts again.
                        saved = json.loads(json.dumps(bench.run.save()))
                        beam.value = False
                        bench.run = Run.load(saved, make(), now=bench.now)
                        assert bench.run.phase == "waiting"
                        stop_and_load = False
                    continue
                bench.tap(next(actions), reason="Not enough time")
                if stop_and_load:
                    saved = json.loads(json.dumps(bench.run.save()))
                    bench.run = Run.load(saved, make(), now=bench.now)
                    assert bench.run.save() == saved
            return summary(bench.run), bench.run.state()["result"]

        beam.value = False
        straight = go(False)
        beam.value = False
        assert go(True) == straight
        assert straight[1] == "fail"

    def test_loading_into_a_list_that_changed(self):
        saved = Bench(nested()).run.save()
        about = {"event": "Utah", "match": "Q42", "notes": "Hit hard"}
        assert Run.load(saved | about, nested(), now=0).state().items() >= about.items()
        with pytest.raises(KeyError):
            Run.load(saved, one("confirm"), now=0)


@pytest.fixture
def nt():
    """NetworkTables of its own, with nothing on the network."""
    instance = ntcore.NetworkTableInstance.create()
    instance.start_local()
    yield instance
    instance.stop_local()
    ntcore.NetworkTableInstance.destroy(instance)


class Dashboard:
    """Sends requests and reads the state, as raptaboard would."""

    def __init__(self, nt, checkout, sends="json"):
        self.checkout = checkout
        self.nt = nt
        every = ntcore.PubSubOptions(send_all=True)
        self.request = nt.get_string_topic("/Checkout/Request").publish_ex(sends, {}, every)
        self.count = 0

    def read(self, name):
        return json.loads(self.nt.get_string_topic(f"/Checkout/{name}").subscribe("null").get())

    def tap(self, action, enabled=False, **more):
        self.count += 1
        self.request.set(json.dumps({"id": f"tap-{self.count}", "action": action} | more))
        self.checkout.periodic(enabled=enabled)
        return self.read("State")

    def begin(self, list="after", **more):
        return self.tap("begin", **({"list": list, "run": self.read("State")["next_run"]} | more))


class TestOnNetworkTables:
    def start(self, nt, folder=None, sends="json"):
        self.now = 0.0
        checkout = Checkout(folder, instance=nt, clock=lambda: self.now)
        checkout.add(nested())
        checkout.periodic(enabled=False)
        return Dashboard(nt, checkout, sends)

    @pytest.mark.parametrize("sends", ["json", "string"])
    def test_a_run(self, nt, sends):
        """raptaboard's requests have the type "json"; another dashboard may send plain strings."""
        dashboard = self.start(nt, sends=sends)
        assert nt.get_integer_topic("/Checkout/Format").subscribe(0).get() == 1
        assert dashboard.read("Lists/after") == nested().to_dict()
        assert dashboard.read("Lists/hood")["title"] == "Hood"
        assert dashboard.read("State") == {"next_run": 1}
        state = dashboard.begin(by=" Sam ")
        assert (state["run"], state["step"], state["names"], state["answered"]) == (1, "look", ["Sam"], {"id": "tap-1"})
        assert "next_run" not in state
        self.now = 3.0
        state = dashboard.tap("pass", run=1, path=["after"], step="look", **{"try": 1})
        assert (state["step"], state["results"][0]["seconds"]) == ("feeder", 3.0)
        state = dashboard.tap("end", run=1)
        assert (state["phase"], state["result"], state["next_run"]) == ("finished", "stopped", 2)
        assert dashboard.read("LastRun")["results"] == state["results"]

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
        steps = dashboard.read("Lists/arm")["steps"]
        light, number = (step["widgets"][0]["properties"]["topic"] for step in steps[:2])
        assert (light, number) == ("/Checkout/Readings/arm/beam", "/Checkout/Readings/arm/turn")
        shown = nt.get_boolean_topic(light).subscribe(False)
        dashboard.begin("arm")
        assert shown.get()
        # Stuck on: it failed, and the light still follows the sensor.
        assert checkout.run.phase == "failed"
        beam.value = False
        checkout.periodic(enabled=False)
        assert not shown.get()
        assert not nt.get_topic(number).exists(), "only the step it's at"
        here = {"run": 1, "path": ["arm"], "try": 1}
        dashboard.tap("next", step="beam", **here)
        moved_so_far = nt.get_double_topic(number).subscribe(-1.0)
        assert moved_so_far.get() == 0.0, "from where the step began, not the encoder's own zero"
        turns.value = 0.75
        checkout.periodic(enabled=False)
        assert moved_so_far.get() == 0.75
        # A sensor that can't be read fails its step, and the robot goes on.
        dashboard.tap("skip", step="turn", reason="Later", **here)
        assert checkout.run.phase == "failed" and "mistake" in checkout.run.message

    def test_what_begin_refuses(self, nt):
        dashboard = self.start(nt)
        refused = lambda state: state["answered"]["refused"]  # noqa: E731
        assert "doesn't have" in refused(dashboard.begin("nothing"))
        assert "Disable" in refused(dashboard.begin(enabled=True))
        assert "over" in refused(dashboard.begin(run=0))
        assert "No checklist" in refused(dashboard.tap("pass"))
        assert dashboard.read("State")["next_run"] == 1
        dashboard.begin()
        assert "Finish or end" in refused(dashboard.tap("begin", list="after", run=2))

    def test_two_taps_in_one_loop(self, nt):
        dashboard = self.start(nt)
        dashboard.begin()
        for step, action in (("look", "pass"), ("feeder", "start")):
            where = {"run": 1, "path": ["after"], "step": step, "try": 1}
            dashboard.request.set(json.dumps({"id": step, "action": action} | where))
        dashboard.checkout.periodic(enabled=False)
        assert dashboard.read("State")["step"] == "roller"

    @pytest.mark.parametrize("text", ["", "hello", "[]", "{}", '{"id": 3}', '{"id": "x", "action": 4}', '{"id": "x"}'])
    def test_nonsense_is_ignored(self, nt, text):
        dashboard = self.start(nt)
        dashboard.begin()
        dashboard.request.set(text)
        dashboard.checkout.periodic(enabled=False)
        assert dashboard.read("State")["step"] == "look"

    def test_after_a_restart_the_old_begin_doesnt_start_a_run(self, nt, tmp_path):
        """The dashboard's last request is still on NetworkTables when robot code comes back."""
        self.start(nt, tmp_path).begin(by="Sam")
        again = self.start(nt, tmp_path)
        state = again.read("State")
        assert again.checkout.run is None
        assert (state["next_run"], state["names"]) == (2, ["Sam"])
        assert again.begin(by="Alex")["names"] == ["Alex", "Sam"]

    def test_event_and_match_are_kept_and_notes_are_not(self, nt, tmp_path):
        about = {"event": " Utah Regional ", "match": "Q42", "notes": "n" * 300}
        dashboard = self.start(nt, tmp_path)
        state = dashboard.begin(**about)
        assert (state["event"], state["match"], len(state["notes"])) == ("Utah Regional", "Q42", 200)
        dashboard.tap("end", run=1)
        assert dashboard.read("LastRun")["match"] == "Q42"
        again = self.start(nt, tmp_path)
        state = again.read("State")
        assert (state["next_run"], state["event"], state["match"]) == (2, "Utah Regional", "Q42")
        assert "notes" not in state
        # What the dashboard sends is what counts: left out, it's empty again.
        state = again.begin(match=7, event="Pit")
        assert (state["event"], state.get("match"), state.get("notes")) == ("Pit", None, None)

    @pytest.mark.parametrize("contents", ["", "[]", '{"last_run": "x"}', '{"names": ["Sam"]}'])
    def test_a_broken_file_starts_over(self, nt, tmp_path, contents):
        (tmp_path / "checkout.json").write_text(contents)
        assert self.start(nt, tmp_path).read("State") == {"next_run": 1}

    def test_a_folder_that_cant_be_written(self, nt, tmp_path):
        (tmp_path / "file").write_text("in the way")
        assert self.start(nt, tmp_path / "file").begin()["run"] == 1

    def test_offering_a_list(self, nt):
        dashboard = self.start(nt)
        with pytest.raises(ChecklistError, match="Add the checklist"):
            dashboard.checkout.offer(nested())
        dashboard.checkout.offer(dashboard.checkout._lists["after"])
        dashboard.checkout.periodic(enabled=False)
        assert dashboard.read("State")["offer"] == {"list": "after"}
        assert "offer" not in dashboard.begin()
        # Not while a run is going on, nor once it's over because of that.
        dashboard.checkout.offer(dashboard.checkout._lists["after"])
        assert dashboard.tap("end", run=1, path=["after"], step="look", **{"try": 1})["phase"] == "finished"
        dashboard.checkout.periodic(enabled=False)
        assert "offer" not in dashboard.read("State")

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
        assert dashboard.read("Lists/arm-list")["page"] == "arm"
        assert "page" not in dashboard.read("Lists/arm-list")["steps"][0]
        assert [step["page"] for step in dashboard.read("Lists/motor-list")["steps"]] == ["motor", "arm"]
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
