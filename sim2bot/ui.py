"""Buttons, switches and status lines a script shows inside Sim2Bot.

A panel appears in the Sim2Bot tab's bridge thumbnail, at the bottom left of
the work area, which opens on it when the script first shows it. Pressing one
of its buttons runs a Python function in your script; while it runs, that
button shows a spinner and how long it has been running, its other buttons
wait, and a `stop_button()` appears. The panel goes away when the script ends.

    from sim2bot import Sim

    with Sim(auto_bridge=True, wait_for_sim=True) as sim:
        panel = sim.panel("Pick demo")
        status = panel.text("Ready")

        @panel.button("Pick the apple", style="primary")
        def pick():
            status.value = "Picking..."
            ...
            status.value = "Done"

        panel.run()  # keeps the buttons working until Ctrl+C

Functions run one at a time on a worker thread, never on the thread that
reads the connection, so they can move robots and wait for them. A function
that raises prints its traceback; the panel keeps working.
"""

from __future__ import annotations

import os
import queue
import sys
import threading
import traceback
import uuid
from typing import TYPE_CHECKING, Any, Callable, Optional

from .errors import Sim2BotError

if TYPE_CHECKING:  # pragma: no cover - import cycle only for type checkers
    from .client import Sim

#: Seconds the tab keeps showing a panel without hearing from its script, so
#: a script that is killed leaves nothing behind for long.
PANEL_TTL = 10.0
#: How often a panel tells the tab it is still there (and redraws it after a
#: reload of the tab or a restart of the bridge).
RENEW_EVERY = 3.0

STYLES = ("primary", "secondary", "danger")


def _script_title() -> str:
    name = os.path.basename(sys.argv[0]) if sys.argv and sys.argv[0] else ""
    return name if name and name not in ("-c", "-m") else "Python"


def _check_style(style: str) -> str:
    if style not in STYLES:
        raise ValueError(f"style must be one of {', '.join(STYLES)}, not {style!r}")
    return style


class Control:
    """One thing on a [`Panel`][sim2bot.ui.Panel]. Changing a property redraws it."""

    kind = ""

    def __init__(self, panel: "Panel", label: str, *, hint: Optional[str], enabled: bool, visible: bool) -> None:
        self._panel = panel
        self.id = panel._new_id(self.kind)
        self._label = str(label)
        self._hint = hint
        self._enabled = bool(enabled)
        self._visible = bool(visible)

    @property
    def label(self) -> str:
        """The words on the control."""
        return self._label

    @label.setter
    def label(self, value: str) -> None:
        self._label = str(value)
        self._panel._changed()

    @property
    def hint(self) -> Optional[str]:
        """Tooltip shown when the pointer rests on the control, or ``None``."""
        return self._hint

    @hint.setter
    def hint(self, value: Optional[str]) -> None:
        self._hint = value
        self._panel._changed()

    @property
    def enabled(self) -> bool:
        """Whether it can be pressed. A disabled control is drawn greyed out."""
        return self._enabled

    @enabled.setter
    def enabled(self, value: bool) -> None:
        self._enabled = bool(value)
        self._panel._changed()

    @property
    def visible(self) -> bool:
        """Whether it is on the panel at all."""
        return self._visible

    @visible.setter
    def visible(self, value: bool) -> None:
        self._visible = bool(value)
        self._panel._changed()

    def remove(self) -> None:
        """Take the control off the panel for good."""
        self._panel._remove(self)

    def _wire(self) -> dict:
        body: dict[str, Any] = {
            "id": self.id,
            "kind": self.kind,
            "label": self._label,
            "enabled": self._enabled,
            "visible": self._visible,
        }
        if self._hint:
            body["hint"] = self._hint
        return body

    def __repr__(self) -> str:
        return f"{type(self).__name__}({self._label!r})"


class Button(Control):
    """A button. Pressing it in the tab calls ``on_click()`` in the script.

    A button can also take its function as a decorator. The name then refers
    to the button, so the script can grey it out or relabel it later::

        @panel.button("Home")
        def home():
            arm.go_home()

        home.enabled = False  # the Button; its function is home.on_click
    """

    kind = "button"

    def __init__(
        self,
        panel: "Panel",
        label: str,
        on_click: Optional[Callable[[], Any]],
        *,
        style: str,
        while_busy: bool,
        hint: Optional[str],
        enabled: bool,
        visible: bool,
    ) -> None:
        super().__init__(panel, label, hint=hint, enabled=enabled, visible=visible)
        self.on_click = on_click
        self._style = _check_style(style)
        self.while_busy = bool(while_busy)

    def __call__(self, function: Callable[[], Any]) -> "Button":
        self.on_click = function
        return self

    @property
    def style(self) -> str:
        """``"primary"``, ``"secondary"`` or ``"danger"``."""
        return self._style

    @style.setter
    def style(self, value: str) -> None:
        self._style = _check_style(value)
        self._panel._changed()

    @property
    def running(self) -> bool:
        """Whether this button's function is running now."""
        return self._panel._running is self

    def click(self) -> None:
        """Press the button from code, exactly as a press in the tab would."""
        self._panel._press(self)

    def _wire(self) -> dict:
        return {**super()._wire(), "style": self._style, "while_busy": self.while_busy, "busy": self.running}


class _StopButton(Button):
    # Pressable only while an action runs; asks it to stop (Panel.stop_requested).
    def _wire(self) -> dict:
        body = super()._wire()
        body["enabled"] = self._enabled and self._panel.busy and not self._panel.stop_requested
        return body


class Toggle(Control):
    """An on/off switch. ``value`` is always the switch's current state.

    Flipping it in the tab updates ``value`` at once, even while a button's
    function is running, and then calls ``on_change(value)`` if one is set.
    """

    kind = "toggle"

    def __init__(
        self,
        panel: "Panel",
        label: str,
        value: bool,
        on_change: Optional[Callable[[bool], Any]],
        *,
        hint: Optional[str],
        enabled: bool,
        visible: bool,
    ) -> None:
        super().__init__(panel, label, hint=hint, enabled=enabled, visible=visible)
        self._value = bool(value)
        self.on_change = on_change

    def __call__(self, function: Callable[[bool], Any]) -> "Toggle":
        self.on_change = function
        return self

    @property
    def value(self) -> bool:
        return self._value

    @value.setter
    def value(self, value: bool) -> None:
        # Set from code: redraw, but do not call on_change (that is for presses).
        self._value = bool(value)
        self._panel._changed()

    def __bool__(self) -> bool:
        return self._value

    def _wire(self) -> dict:
        return {**super()._wire(), "value": self._value}


class Text(Control):
    """A line of text, such as a status. With a ``label`` it reads as a readout
    (``Apples picked    3``)."""

    kind = "text"

    def __init__(self, panel: "Panel", value: Any, label: Optional[str], *, visible: bool) -> None:
        super().__init__(panel, label or "", hint=None, enabled=True, visible=visible)
        self._value = str(value)

    @property
    def value(self) -> str:
        return self._value

    @value.setter
    def value(self, value: Any) -> None:
        self._value = str(value)
        self._panel._changed()

    def __str__(self) -> str:
        return self._value

    def _wire(self) -> dict:
        return {**super()._wire(), "value": self._value}


class Panel:
    """A script's panel in the Sim2Bot tab. Make one with
    [`Sim.panel`][sim2bot.client.Sim.panel].

    The panel stays on screen while the script runs: it renews itself every
    few seconds, and the tab drops it about ten seconds after the script stops
    renewing (a crash, a closed terminal). [`close`][sim2bot.ui.Panel.close],
    the end of a ``with`` block, Ctrl+C in [`run`][sim2bot.ui.Panel.run] and
    ``Sim.close()`` take it away at once.
    """

    def __init__(self, sim: "Sim", title: Optional[str] = None, *, visible: bool = True) -> None:
        self._sim = sim
        self.id = f"panel_{uuid.uuid4().hex[:12]}"
        self._title = title or _script_title()
        self._visible = bool(visible)
        self._controls: list[Control] = []
        self._ids = 0
        self._lock = threading.RLock()
        self._running: Optional[Button] = None
        self._stop = threading.Event()
        self._jobs: "queue.Queue[Optional[Button]]" = queue.Queue()
        self._presses: "queue.Queue[Button]" = queue.Queue()
        self._dirty = threading.Event()
        self._closed = threading.Event()
        # Held while a redraw is on its way: close() takes it before ui.clear,
        # so a redraw already sent is answered first and none starts after.
        # Without it the two raced, and a late redraw put the panel back until
        # its ttl ran out, 10 s after the script had ended.
        self._sending = threading.Lock()

    # -- building ------------------------------------------------------------

    def button(
        self,
        label: str,
        on_click: Optional[Callable[[], Any]] = None,
        *,
        style: str = "secondary",
        hint: Optional[str] = None,
        while_busy: bool = False,
        enabled: bool = True,
        visible: bool = True,
    ) -> Button:
        """Add a button.

        Args:
            label: The words on the button.
            on_click: Called with no arguments on the panel's worker thread
                when the button is pressed. Without one, presses wait for
                [`wait`][sim2bot.ui.Panel.wait]. The returned button also works
                as a decorator that sets it (and returns the button).
            style: ``"primary"`` (the main action), ``"secondary"`` or ``"danger"``.
            hint: Tooltip text.
            while_busy: Keep the button pressable while another button's
                function runs. Its function then runs at once on its own
                thread, so keep it short (set a flag, change a label).
            enabled: Start greyed out when ``False``.
            visible: Start hidden when ``False``.

        Returns:
            The [`Button`][sim2bot.ui.Button].
        """
        return self._add(
            Button(self, label, on_click, style=style, while_busy=while_busy, hint=hint, enabled=enabled, visible=visible)
        )

    def stop_button(self, label: str = "Stop", *, hint: Optional[str] = "Ask the running action to stop") -> Button:
        """Add a button that asks the running action to stop.

        It is pressable only while a button's function runs. Pressing it sets
        [`stop_requested`][sim2bot.ui.Panel.stop_requested]; the function
        decides where it is safe to stop, for example between two moves::

            for target in targets:
                if panel.stop_requested:
                    break
                arm.move_to_pose(target)
        """
        return self._add(
            _StopButton(self, label, None, style="danger", while_busy=True, hint=hint, enabled=True, visible=True)
        )

    def toggle(
        self,
        label: str,
        value: bool = False,
        on_change: Optional[Callable[[bool], Any]] = None,
        *,
        hint: Optional[str] = None,
        enabled: bool = True,
        visible: bool = True,
    ) -> Toggle:
        """Add an on/off switch.

        Args:
            label: The words beside the switch.
            value: Its starting state.
            on_change: Called with the new state when it is flipped in the tab,
                on its own thread (so it runs even while a button's function does).
            hint: Tooltip text.
            enabled: Start greyed out when ``False``.
            visible: Start hidden when ``False``.

        Returns:
            The [`Toggle`][sim2bot.ui.Toggle]; read ``toggle.value`` (or use it
            as a bool) wherever the script needs the setting.
        """
        return self._add(Toggle(self, label, value, on_change, hint=hint, enabled=enabled, visible=visible))

    def text(self, value: Any = "", label: Optional[str] = None, *, visible: bool = True) -> Text:
        """Add a line of text; set ``.value`` to change it.

        Args:
            value: The text (anything; it is shown with ``str()``).
            label: Optional name shown to its left, for a readout.
            visible: Start hidden when ``False``.
        """
        return self._add(Text(self, value, label, visible=visible))

    # -- the panel as a whole ------------------------------------------------

    @property
    def title(self) -> str:
        """The panel's heading. Defaults to the script's file name."""
        return self._title

    @title.setter
    def title(self, value: str) -> None:
        self._title = str(value)
        self._changed()

    @property
    def visible(self) -> bool:
        """Whether the panel is on screen. Hidden panels keep their controls."""
        return self._visible

    @visible.setter
    def visible(self, value: bool) -> None:
        self._visible = bool(value)
        self._changed()

    def show(self) -> None:
        """Put the panel back on screen."""
        self.visible = True

    def hide(self) -> None:
        """Take the panel off screen without closing it."""
        self.visible = False

    @property
    def controls(self) -> list[Control]:
        """The panel's controls, top to bottom."""
        with self._lock:
            return list(self._controls)

    @property
    def busy(self) -> bool:
        """Whether a button's function is running."""
        return self._running is not None

    @property
    def stop_requested(self) -> bool:
        """Whether the stop button was pressed during the running action.

        Cleared when the next action starts.
        """
        return self._stop.is_set()

    @property
    def closed(self) -> bool:
        return self._closed.is_set()

    def run(self) -> None:
        """Keep the script alive so the buttons work, until Ctrl+C or ``close()``.

        Closes the panel on the way out.
        """
        print(f"Sim2Bot: the {self._title!r} panel is showing in the tab. Press Ctrl+C to stop.", flush=True)
        try:
            while not self._closed.wait(0.25):
                if self._sim._stop.is_set():
                    break
        except KeyboardInterrupt:
            pass
        finally:
            self.close()

    def wait(self, timeout: Optional[float] = None) -> Optional[Button]:
        """The next press of a button that has no ``on_click``.

        For scripts that read like a loop instead of callbacks::

            go = panel.button("Go")
            while panel.wait() is go:
                arm.go_home()

        Args:
            timeout: Seconds to wait; ``None`` waits until the panel closes.

        Returns:
            The pressed [`Button`][sim2bot.ui.Button], or ``None`` on timeout
            or when the panel closes.
        """
        remaining = timeout
        while not self._closed.is_set():
            step = 0.25 if remaining is None else min(0.25, remaining)
            try:
                return self._presses.get(timeout=step)
            except queue.Empty:
                pass
            if remaining is not None:
                remaining -= step
                if remaining <= 0:
                    return None
        return None

    def close(self) -> None:
        """Take the panel away. Safe to call more than once."""
        if self._closed.is_set():
            return
        self._closed.set()
        self._dirty.set()
        self._jobs.put(None)
        self._sim._panels.pop(self.id, None)
        with self._sending:
            try:
                self._sim.request("ui.clear", {"panel": self.id}, timeout=2.0)
            except (Sim2BotError, TimeoutError, OSError):
                pass  # the tab or bridge is already gone; the ttl clears it there

    def __enter__(self) -> "Panel":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"Panel({self._title!r}, controls={len(self._controls)})"

    # -- internals -----------------------------------------------------------

    def _start(self) -> None:
        # The first draw is synchronous, so a refusal (too many panels, an old
        # tab) is raised where the panel was made.
        self._push()
        for target, name in ((self._work, "sim2bot-panel-work"), (self._sync, "sim2bot-panel-sync")):
            threading.Thread(target=target, name=name, daemon=True).start()

    def _new_id(self, kind: str) -> str:
        with self._lock:
            self._ids += 1
            return f"{kind}_{self._ids}"

    def _add(self, control: Control) -> Any:
        with self._lock:
            self._controls.append(control)
        self._changed()
        return control

    def _remove(self, control: Control) -> None:
        with self._lock:
            if control in self._controls:
                self._controls.remove(control)
        self._changed()

    def _changed(self) -> None:
        self._dirty.set()

    def _wire(self) -> dict:
        with self._lock:
            return {
                "id": self.id,
                "title": self._title,
                "visible": self._visible,
                "busy": self.busy,
                "controls": [control._wire() for control in self._controls],
            }

    def _push(self) -> None:
        self._sim.request("ui.set", {"panel": self._wire(), "ttl": PANEL_TTL}, timeout=5.0)

    def _sync(self) -> None:
        # One thread sends every redraw, so a burst of changes becomes one
        # message and nothing sends from the thread that reads replies.
        while not self._closed.is_set():
            self._dirty.wait(RENEW_EVERY)
            if self._closed.is_set():
                return
            self._dirty.clear()
            try:
                with self._sending:
                    if self._closed.is_set():
                        return
                    self._push()
            except (Sim2BotError, TimeoutError, OSError):
                pass  # tab reloading or bridge restarting: the next renewal redraws it
            except Exception:
                traceback.print_exc()  # a bug, not the network: say so, keep renewing

    def _work(self) -> None:
        while True:
            button = self._jobs.get()
            if button is None:
                return
            try:
                if button.on_click is not None:
                    button.on_click()
            except Exception:
                self._report(button)
            finally:
                with self._lock:
                    self._running = None
                self._changed()

    def _report(self, control: Control) -> None:
        print(f"sim2bot: the {control.label!r} {control.kind}'s function raised:", file=sys.stderr)
        traceback.print_exc()

    def _run_now(self, control: Control, function: Callable[..., Any], *args: Any) -> None:
        def run() -> None:
            try:
                function(*args)
            except Exception:
                self._report(control)

        threading.Thread(target=run, name="sim2bot-panel-now", daemon=True).start()

    def _find(self, control_id: Any) -> Optional[Control]:
        with self._lock:
            return next((control for control in self._controls if control.id == control_id), None)

    def _press(self, button: Button) -> None:
        with self._lock:
            if self._closed.is_set() or not button._enabled or button not in self._controls:
                return
            if isinstance(button, _StopButton):
                if self._running is not None:
                    self._stop.set()
                    self._changed()
                return
            if button.while_busy:
                if button.on_click is not None:
                    self._run_now(button, button.on_click)
                else:
                    self._presses.put(button)
                return
            if self._running is not None:
                return  # one action at a time; the tab greys the others out
            if button.on_click is None:
                self._presses.put(button)
                return
            self._running = button
            self._stop.clear()
        self._changed()
        self._jobs.put(button)

    def _on_event(self, message: dict) -> None:
        # Runs on the connection's reader thread: hand work off, never block.
        control = self._find(message.get("control"))
        if control is None or not control._visible:
            return
        event = message.get("event")
        if isinstance(control, Toggle) and event == "change":
            value = message.get("value")
            if not isinstance(value, bool) or not control._enabled:
                return
            control._value = value
            self._changed()
            if control.on_change is not None:
                self._run_now(control, control.on_change, value)
        elif isinstance(control, Button) and event == "click":
            self._press(control)
