"""Script panels: what a panel draws, and what a press in the tab does."""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path
from typing import Callable, Optional

import pytest

from sim2bot import Panel, Sim, UnsupportedError
from sim2bot.client import Reply

FIXTURE_DIR = Path(__file__).resolve().parents[1] / "fixtures" / "v1"


def fixture(name: str) -> dict:
    return json.loads((FIXTURE_DIR / f"{name}.json").read_text())


class PanelSim(Sim):
    """A Sim that records requests instead of sending them."""

    def __init__(self, methods: tuple[str, ...] = ("ui.set", "ui.clear")) -> None:
        super().__init__()
        self.requests: list[tuple[str, dict]] = []
        self._methods = methods
        self._lock_requests = threading.Lock()

    def supports(self, method: str) -> bool:  # type: ignore[override]
        return method in self._methods

    def _require_requests(self) -> dict:  # type: ignore[override]
        return {"requests": True}

    def request(self, method: str, params: Optional[dict] = None, timeout: Optional[float] = None) -> Reply:  # type: ignore[override]
        with self._lock_requests:
            self.requests.append((method, json.loads(json.dumps(params or {}))))
        return Reply({})

    def last_panel(self) -> dict:
        with self._lock_requests:
            return next(params["panel"] for method, params in reversed(self.requests) if method == "ui.set")

    def press(self, panel: Panel, control: str, event: str = "click", value: Optional[bool] = None) -> None:
        message = {"type": "ui_event", "panel": panel.id, "control": control, "event": event}
        if value is not None:
            message["value"] = value
        self._handle_control_message(message)


def until(condition: Callable[[], bool], timeout: float = 5.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "condition never became true"
        time.sleep(0.01)


def test_a_panel_draws_what_the_fixture_shows():
    sim = PanelSim()
    panel = sim.panel("Pick demo")
    status = panel.text("Picking the apple")
    release = threading.Event()
    pick = panel.button("Pick the apple", lambda: release.wait(5), style="primary")
    panel.stop_button()
    panel.toggle("Slow motion")
    pick.click()
    until(lambda: sim.last_panel()["busy"] and len(sim.last_panel()["controls"]) == 4)

    expected = fixture("request_ui_set")
    drawn = sim.last_panel()
    assert drawn["id"] == panel.id and panel.id.startswith("panel_")
    assert drawn["title"] == expected["params"]["panel"]["title"]
    assert drawn["controls"] == expected["params"]["panel"]["controls"]
    assert ("ui.set", {"panel": drawn, "ttl": expected["params"]["ttl"]}) in sim.requests
    assert str(status) == "Picking the apple"
    release.set()
    until(lambda: not panel.busy and not sim.last_panel()["busy"])
    sim.close()


def test_the_event_fixture_flips_the_switch_and_calls_on_change():
    sim = PanelSim()
    panel = sim.panel()
    heard: list[bool] = []
    for _ in range(3):
        panel.text("filler")
    slow = panel.toggle("Slow motion", on_change=heard.append)
    event = {**fixture("ui_event"), "panel": panel.id}
    assert event["control"] == slow.id == "toggle_4"
    sim._handle_control_message(event)
    assert slow.value is True and bool(slow)
    until(lambda: heard == [True])
    until(lambda: sim.last_panel()["controls"][3]["value"] is True)
    # Another script's panel, or a control that is gone: nothing happens.
    sim._handle_control_message({**event, "panel": "panel_other", "value": False})
    sim._handle_control_message({**event, "control": "toggle_99", "value": False})
    assert slow.value is True
    sim.close()


def test_one_action_at_a_time_and_the_stop_button_asks_it_to_stop():
    sim = PanelSim()
    panel = sim.panel("Demo")
    started = threading.Event()
    runs: list[str] = []

    @panel.button("Loop")
    def loop():
        runs.append("loop")
        started.set()
        until(lambda: panel.stop_requested)

    other = panel.button("Other", lambda: runs.append("other"))
    stop = panel.stop_button()
    # Idle: there is nothing to stop.
    until(lambda: len(sim.last_panel()["controls"]) == 3)
    assert sim.last_panel()["controls"][2]["enabled"] is False

    sim.press(panel, "button_1")
    started.wait(5)
    assert panel.busy and runs == ["loop"]
    until(lambda: sim.last_panel()["busy"] is True)
    assert sim.last_panel()["controls"][2]["enabled"] is True  # stop works while busy
    sim.press(panel, other.id)  # refused while busy, not queued
    sim.press(panel, stop.id)
    until(lambda: not panel.busy)
    assert runs == ["loop"]
    until(lambda: sim.last_panel()["busy"] is False and sim.last_panel()["controls"][2]["enabled"] is False)

    sim.press(panel, other.id)
    until(lambda: runs == ["loop", "other"])
    assert not panel.stop_requested  # cleared when the next action started
    sim.close()


def test_wait_returns_presses_of_buttons_without_a_function():
    sim = PanelSim()
    panel = sim.panel()
    go = panel.button("Go")
    assert panel.wait(timeout=0.05) is None
    sim.press(panel, go.id)
    assert panel.wait(timeout=2) is go
    assert not panel.busy  # nothing ran, so nothing was busy
    sim.close()


def test_a_function_that_raises_is_reported_and_the_panel_keeps_working(capsys):
    sim = PanelSim()
    panel = sim.panel()
    done = threading.Event()
    panel.button("Broken", lambda: 1 / 0)
    panel.button("Fine", done.set)
    sim.press(panel, "button_1")
    until(lambda: not panel.busy and "ZeroDivisionError" in capsys.readouterr().err)
    sim.press(panel, "button_2")
    assert done.wait(5)
    sim.close()


def test_changes_from_code_redraw_and_closing_takes_the_panel_away():
    sim = PanelSim()
    with sim.panel("First") as panel:
        status = panel.text("Ready", label="State")
        status.value = 3
        panel.title = "Renamed"
        panel.hide()
        until(lambda: sim.last_panel() == {**sim.last_panel(), "title": "Renamed", "visible": False})
        assert sim.last_panel()["controls"][0]["value"] == "3"
        status.remove()
        until(lambda: sim.last_panel()["controls"] == [])
    assert ("ui.clear", {"panel": panel.id}) in sim.requests
    assert panel.closed and panel.id not in sim._panels
    # A press for a closed panel is ignored.
    sim.press(panel, "text_1")

    second = sim.panel()
    sim.close()
    assert second.closed and ("ui.clear", {"panel": second.id}) in sim.requests


def test_closing_waits_for_a_redraw_on_its_way_so_the_clear_comes_last():
    # A switch flipped as the script ends: its redraw is still waiting for the
    # tab's answer when close() runs. ui.clear must not overtake it, or the
    # late redraw puts the panel back until its ttl runs out.
    class SlowTab(PanelSim):
        def __init__(self) -> None:
            super().__init__()
            self.redrawing = threading.Event()
            self.release = threading.Event()

        def request(self, method, params=None, timeout=None):  # type: ignore[override]
            if method == "ui.set" and self.requests:  # every redraw after the first draw
                self.redrawing.set()
                self.release.wait(5)
            return super().request(method, params, timeout)

    sim = SlowTab()
    panel = sim.panel("Race")
    status = panel.text("running")
    assert sim.redrawing.wait(5)  # adding the text started a redraw, held at the tab
    status.value = "done"
    closer = threading.Thread(target=panel.close)
    closer.start()
    time.sleep(0.1)
    assert all(method != "ui.clear" for method, _ in sim.requests), "ui.clear overtook the redraw"
    sim.release.set()
    closer.join(5)
    assert [method for method, _ in sim.requests][-1] == "ui.clear"


def test_an_old_tab_says_it_cannot_show_panels():
    sim = PanelSim(methods=("scene.get",))
    with pytest.raises(UnsupportedError, match="cannot show script panels"):
        sim.panel()
    assert sim._panels == {}


def test_bad_styles_are_refused_in_python():
    sim = PanelSim()
    panel = sim.panel()
    with pytest.raises(ValueError, match="primary, secondary, danger"):
        panel.button("Go", style="big")
    sim.close()
