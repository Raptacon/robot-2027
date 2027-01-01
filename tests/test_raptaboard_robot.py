"""
The raptaboard page builder (``raptaboard_robot/``): placing, keys, files, and the mistakes it catches.

Tests written by Claude.
"""

import doctest
import importlib
import json

import ntcore
import pytest

from raptaboard_robot import (
    Layout,
    Page,
    PageError,
    camera,
    choices,
    command,
    field,
    gauge,
    heading,
    graph,
    hold_key,
    label,
    light,
    line,
    number,
    pid,
    set_key,
    slider,
    step,
    switch,
    table,
    text,
    toggle_button,
    toggle_key,
    widget,
)
from raptaboard_robot.catalog import DECKS
from raptaboard_robot.pages import FORMAT

RPM = "/Telemetry/Flywheel/rpm"
SETPOINT = "/Tunables/Flywheel/setpoint"


def places(page: Page) -> dict:
    return {w.title: at for w, at in page.placed}


def keys(page: Page, model: str) -> dict:
    return {w.title: at for w, at in page.decks[model]}


@pytest.mark.parametrize("module", ["", ".catalog", ".widgets", ".deck", ".pages"])
def test_examples_in_docstrings(module):
    result = doctest.testmod(importlib.import_module("raptaboard_robot" + module), optionflags=doctest.ELLIPSIS)
    assert result.attempted > 0
    assert result.failed == 0


class TestWidgets:
    def test_every_function_makes_a_widget_raptaboard_has(self):
        made = [
            label("Hi"),
            text("/a"),
            number("/a"),
            light("/a"),
            switch("/a"),
            toggle_button("/a"),
            slider("/a", 0, 1),
            gauge("/a", 0, 1),
            heading("/a"),
            graph("/a"),
            pid("/a"),
            command("/a"),
            camera("Front"),
            field("/a"),
            table("/a"),
        ]
        assert [w.kind for w in made] == [
            "Label",
            "Text Display",
            "Text Display",
            "Boolean Box",
            "Toggle Switch",
            "Toggle Button",
            "Number Slider",
            "Radial Gauge",
            "Gyro",
            "Graph",
            "PIDController",
            "Command",
            "Camera Stream",
            "Field",
            "Table",
        ]

    def test_title_is_the_topics_last_part(self):
        assert text(RPM).title == "rpm"
        assert text("/Tunables/Auto/selected/tune").title == "selected"
        assert text(RPM, title="Speed").title == "Speed"

    def test_colors_become_layout_file_numbers(self):
        assert label("x", background_color="#FF8800").settings["background_color"] == 0xFFFF8800

    def test_a_heading_counts_as_wpilib_does_unless_told(self):
        assert heading("/a").settings["counter_clockwise_positive"] is True
        assert heading("/a", clockwise=True).settings["counter_clockwise_positive"] is False

    def test_a_number_in_another_unit(self):
        settings = number("/a", unit="rad", show_in="deg").settings
        assert settings["convert"] == {"from": "rad", "to": "deg"}
        assert settings["unit"] == "rad"

    def test_graph_lines(self):
        settings = graph(RPM, line(SETPOINT, "Wanted", "#00FF00")).settings
        assert settings["topic"] == RPM
        assert settings["series"] == [{"topic": SETPOINT, "data_type": "double", "name": "Wanted", "color": 0xFF00FF00}]

    def test_a_plugin_isnt_checked(self):
        assert widget("plugin:My Dial", "/a", anything=1).settings["anything"] == 1

    def test_a_table_shows_csv_or_an_array_of_any_struct(self):
        assert table("/a").settings["data_type"] == "string"
        assert table("/a", data_type="struct:ArmState[]").settings["data_type"] == "struct:ArmState[]"

    @pytest.mark.parametrize(
        "make, message",
        [
            (lambda: widget("Radial Guage", RPM), "Did you mean 'Radial Gauge'"),
            (lambda: gauge(RPM, 0, 10, uint="rpm"), "Did you mean 'unit'"),
            (lambda: gauge(RPM, 10, 0), "must be less than"),
            (lambda: slider(RPM, 5, 5), "must be less than"),
            (lambda: text("Telemetry/rpm"), "full path"),
            (lambda: text("/"), "full path"),
            (lambda: widget("Graph"), "needs a topic"),
            (lambda: widget("Label", "/a"), "doesn't show a topic"),
            (lambda: widget("Gyro", "/a", data_type="string"), "can't show a string"),
            (lambda: table("/a", data_type="struct:ArmState"), "can't show a struct:ArmState topic"),
            (lambda: text(RPM, size=(0, 1)), "more than 0"),
            (lambda: text(RPM, at=(-1, 0)), "less than 0"),
            (lambda: text(RPM, unit=object()), "can't be saved"),
            (lambda: gauge(RPM, 0, float("inf")), "can't be saved"),
            (lambda: number(RPM, show_in="deg"), "own unit"),
            (lambda: graph(), "at least one"),
            (lambda: graph(line(RPM, "Speed")), "first line"),
            (lambda: step(SETPOINT, 0), "can't be 0"),
            (lambda: choices(SETPOINT, {}), "at least one"),
        ],
    )
    def test_mistakes(self, make, message):
        with pytest.raises(PageError, match=message):
            make()


class TestPlacing:
    def test_rows_go_below_the_tallest_widget(self):
        page = Page("p", "P")
        page.row(label("a", size=(2, 1)), label("b", size=(1, 3)))
        page.row(label("c"))
        assert places(page) == {"a": (0, 0), "b": (2, 0), "c": (0, 3)}

    def test_at_places_by_hand(self):
        page = Page("p", "P")
        page.row(label("a"), label("b", at=(5, 4)), label("c"))
        assert places(page) == {"a": (0, 0), "b": (5, 4), "c": (2, 0)}

    def test_overlap_is_an_error(self):
        page = Page("p", "P")
        page.row(label("a"))
        with pytest.raises(PageError, match="'b' at .* on top of 'a'"):
            page.row(label("b", at=(1, 0)))

    @pytest.mark.parametrize("id", ["", "Has Space", "UPPER", "-x", "x" * 65])
    def test_bad_ids(self, id):
        with pytest.raises(PageError, match="Page id"):
            Page(id, "P")


class TestDeck:
    def test_keys_are_arranged_for_every_model(self):
        page = Page("p", "P")
        page.deck(choices(SETPOINT, {"Off": 0, "Slow": 1, "Fast": 2}), step(SETPOINT, 1), step(SETPOINT, -1))
        assert set(page.decks) == set(DECKS)
        assert keys(page, "mini") == {"Off": (0, 0), "Slow": (1, 0), "Fast": (2, 0), "+1": (0, 1), "-1": (1, 1)}
        assert keys(page, "mk2")["-1"] == (4, 0)

    def test_the_last_optional_keys_are_left_off_a_small_deck(self):
        page = Page("p", "P")
        needed = [label(str(i)) for i in range(5)]
        page.deck(needed, label("keep", optional=True), gauge(RPM, 0, 1, size=(2, 2), optional=True))
        assert "rpm" in keys(page, "mk2")
        assert "rpm" not in keys(page, "mini")
        assert "keep" in keys(page, "mini")

    def test_needed_keys_that_dont_fit_are_an_error(self):
        page = Page("p", "P")
        seven = [label(str(i)) for i in range(7)]
        with pytest.raises(PageError, match="mini"):
            page.deck(seven)
        assert page.decks == {}
        page.deck(seven, models=["mk2"])
        assert list(page.decks) == ["mk2"]

    def test_one_model_by_hand(self):
        page = Page("p", "P")
        page.deck(label("a"))
        page.deck_for("xl", label("b"), label("a", at=(0, 0)))
        assert keys(page, "xl") == {"a": (0, 0), "b": (1, 0)}
        assert keys(page, "mk2") == {"a": (0, 0)}

    def test_two_keys_in_one_place_dont_fit(self):
        with pytest.raises(PageError, match="don't fit"):
            Page("p", "P").deck_for("xl", label("a", at=(0, 0)), label("b", at=(0, 0)))

    def test_unknown_model(self):
        with pytest.raises(PageError, match="mk3"):
            Page("p", "P").deck_for("mk3", label("a"))

    def test_what_presses_write(self):
        def action(key):
            return key.settings["deck_action"]

        assert action(choices("/a", {"On": True})[0]) == {"kind": "radio", "topic": "/a", "value": True}
        assert action(set_key("/a", 3, "Three")) == {"kind": "set", "topic": "/a", "value": 3}
        assert action(step("/a", 5, 0, 10)) == {"kind": "step", "topic": "/a", "by": 5, "min": 0, "max": 10}
        assert action(toggle_key("/a")) == {"kind": "toggle", "topic": "/a"}
        assert action(hold_key("/a")) == {"kind": "momentary", "topic": "/a"}


class TestFiles:
    def page(self) -> Page:
        page = Page("flywheel", "Flywheel")
        page.row(graph(RPM, SETPOINT), gauge(RPM, 0, 6000, title="Now"))
        page.deck(step(SETPOINT, 100))
        return page

    def test_a_saved_page_is_a_layout_file(self, tmp_path):
        self.page().save(tmp_path / "f.json")
        layout = json.loads((tmp_path / "f.json").read_text())
        assert (layout["version"], layout["grid_size"]) == (1.0, 128)
        assert [t["name"] for t in layout["tabs"]][:2] == ["Flywheel", "Deck: Flywheel (mk2)"]
        assert layout["tabs"][1]["deck"] == {"model": "mk2"}
        now = layout["tabs"][0]["grid_layout"]["containers"][1]
        assert (now["x"], now["y"], now["width"], now["height"]) == (512, 0, 256, 256)

    def test_open_it_again_and_add_to_it(self, tmp_path):
        self.page().save(tmp_path / "f.json")
        page = Page.from_file(tmp_path / "f.json", "again")
        assert page.title == "Flywheel"
        assert page.tabs()[0] == self.page().tabs()[0]
        page.row(label("New"))
        assert places(page)["New"] == (0, 3)

    def test_a_file_with_several_tabs_needs_a_name(self, tmp_path):
        Layout(Page("a", "A"), Page("b", "B")).save(tmp_path / "f.json")
        with pytest.raises(PageError, match="one of: A, B"):
            Page.from_file(tmp_path / "f.json", "x")
        assert Page.from_file(tmp_path / "f.json", "x", tab="B").title == "B"

    @pytest.mark.parametrize("contents", ["not json", "[]", "{}", '{"tabs": [{"name": "A"}]}'])
    def test_not_a_layout_file(self, tmp_path, contents):
        (tmp_path / "f.json").write_text(contents)
        with pytest.raises(PageError, match="isn't a raptaboard layout file"):
            Page.from_file(tmp_path / "f.json", "x")

    def test_a_tab_copied_from_raptaboard(self, tmp_path):
        """With a Group, a scale, smaller cells and one widget partly over another, as "Copy as page" gives."""
        child = {"title": "rpm", "x": 0.0, "y": 0.0, "width": 128.0, "height": 128.0, "type": "Text Display"}
        place = {"x": 64.0, "y": 0.0, "width": 128.0, "height": 192.0}
        group = {"title": "G", **place, "type": "Group", "properties": {"columns": 2}, "children": [child]}
        over = {"title": "Over", **place, "x": 96.0, "type": "Label", "properties": {}}
        grid = {"layouts": [group], "containers": [over]}
        layout = {"version": 1.0, "grid_size": 64, "tabs": [{"name": "Pit", "scale": 75, "grid_layout": grid}]}
        (tmp_path / "f.json").write_text(json.dumps(layout))
        page = Page.from_file(tmp_path / "f.json", "pit")
        tab = page.to_dict()["tab"]
        assert (page.title, tab["scale"]) == ("Pit", 75)
        (made,), (label_made,) = tab["grid_layout"]["layouts"], tab["grid_layout"]["containers"]
        # Pages always have 128-pixel cells; what's inside a Group is measured on its own.
        assert (made["x"], made["width"], made["height"]) == (128.0, 256.0, 384.0)
        assert (made["type"], made["properties"], made["children"]) == ("Group", {"columns": 2}, [child])
        assert label_made["x"] == 192.0 and "children" not in label_made
        page.row(label("New"))
        assert places(page)["New"] == (0, 3)

    def test_publishing_and_changing_a_page(self):
        nt = ntcore.NetworkTableInstance.create()
        nt.start_local()
        page = self.page()
        with pytest.raises(PageError, match="add a widget"):
            Page("empty", "Empty").publish(nt)
        page.publish(nt)
        topic = nt.get_string_topic("/Raptaboard/Pages/flywheel")
        shown = topic.subscribe("")
        assert topic.get_type_string() == "json"
        assert nt.get_integer_topic("/Raptaboard/Format").subscribe(0).get() == FORMAT
        first = json.loads(shown.get())
        assert (first["id"], first["title"], first["tab"]) == ("flywheel", "Flywheel", page.tabs()[0])
        assert [deck["deck"]["model"] for deck in first["decks"]] == list(page.decks)
        page.row(label("New"))
        page.publish()
        assert "New" in [w["title"] for w in json.loads(shown.get())["tab"]["grid_layout"]["containers"]]

    def test_a_page_can_be_taken_back_and_published_again(self):
        nt = ntcore.NetworkTableInstance.create()
        nt.start_local()
        page = self.page()
        page.withdraw()  # not published yet: nothing to do
        page.publish(nt)
        topic = nt.get_string_topic("/Raptaboard/Pages/flywheel")
        assert topic.exists()
        page.withdraw()
        page.withdraw()
        assert not topic.exists()
        page.publish(nt)
        assert topic.exists()

    def test_showing_a_page(self):
        nt = ntcore.NetworkTableInstance.create()
        nt.start_local()
        page = self.page()
        asked = nt.get_string_topic("/Elastic/SelectedTab").subscribe(
            "", ntcore.PubSubOptions(send_all=True, keep_duplicates=True, poll_storage=10)
        )
        page.show(nt)  # publishes it too
        assert page.published
        page.show()
        assert [value.value for value in asked.read_queue()] == ["/Raptaboard/Pages/flywheel"] * 2, "each time counts"
        page.withdraw()
        assert not page.published
        page.show(nt)
        assert page.published
        assert asked.get() == "/Raptaboard/Pages/flywheel"
        page.withdraw()

    def test_two_pages_cant_share_a_title(self):
        with pytest.raises(PageError, match="title 'A'"):
            Layout(Page("a", "A"), Page("b", "A"))
