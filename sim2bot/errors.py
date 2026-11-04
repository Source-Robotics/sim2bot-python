"""Errors raised by the Sim2Bot client.

Every error the browser reports arrives with a stable ``code``, a sentence
saying what went wrong, and usually a ``hint`` saying what would work. The
classes below group those codes so a script can catch what it can handle::

    from sim2bot import SceneError

    try:
        sim.scene.add_object("aple")
    except SceneError as error:
        print(error.code)         # "unknown_asset"
        print(error.suggestions)  # ["apple"]

All of them derive from [`Sim2BotError`][sim2bot.errors.Sim2BotError], so
``except Sim2BotError`` catches anything this package raises on purpose.
"""

from __future__ import annotations

from typing import Any, Optional


class Sim2BotError(Exception):
    """Base class for every error this package raises on purpose.

    Attributes:
        code: Stable machine-readable reason, such as ``"unknown_asset"``.
        message: What went wrong, in one sentence.
        hint: What would work instead, when the browser or SDK knows.
        details: Extra structured facts, for example the failing edit's index.
    """

    default_code = "error"

    def __init__(
        self,
        message: str,
        code: Optional[str] = None,
        hint: Optional[str] = None,
        details: Optional[dict[str, Any]] = None,
    ) -> None:
        self.code = code or self.default_code
        self.message = message
        self.hint = hint
        self.details = dict(details or {})
        super().__init__(self._text())

    def _text(self) -> str:
        return f"{self.message} {self.hint}" if self.hint else self.message

    @property
    def suggestions(self) -> list[str]:
        """Close matches for a misspelt name, best first (may be empty)."""
        value = self.details.get("suggestions")
        return [str(item) for item in value] if isinstance(value, list) else []


class NotConnectedError(Sim2BotError, RuntimeError):
    """The client is not connected; call ``connect()`` or use ``with``."""

    default_code = "not_connected"


class NoSimulatorError(Sim2BotError, ConnectionError):
    """No Sim2Bot browser tab is connected to the bridge (or to this room)."""

    default_code = "no_simulator"


class UnsupportedError(Sim2BotError):
    """The connected Sim2Bot tab or bridge does not support this request.

    Usually the browser tab or the bridge is older than this SDK. Reload the
    Sim2Bot tab, and upgrade the bridge with ``pip install -U sim2bot``.
    """

    default_code = "unsupported"


class RequestTimeout(Sim2BotError, TimeoutError):
    """The browser did not answer in time.

    A Sim2Bot tab in the background is slowed by the browser to about one frame
    a second; keep the tab visible while a script runs.
    """

    default_code = "timeout"


class RequestError(Sim2BotError):
    """The browser refused or could not complete a request."""

    default_code = "request_failed"


class SceneError(RequestError):
    """A scene edit could not be made, so none of its batch was applied."""

    default_code = "scene_error"


class RobotNotFound(RequestError, LookupError):
    """No robot in the scene matches the given index, id or name."""

    default_code = "unknown_robot"


class CommandRejected(RequestError, ValueError):
    """A command was refused before it moved anything.

    Raised for a joint vector of the wrong length, a target outside the joint
    limits, or a non-finite number.
    """

    default_code = "rejected"


class MotionError(Sim2BotError):
    """A motion that was waited for did not finish as asked."""

    default_code = "motion_failed"


class MotionTimeout(MotionError, TimeoutError):
    """The robot was still moving when the wait ran out."""

    default_code = "motion_timeout"


class Unreachable(MotionError):
    """The robot came to rest short of the requested pose.

    The in-browser IK settles at the closest configuration it finds when a
    pose is out of reach or blocked. ``details["distance"]`` is how far off the
    tool point stopped, in metres.
    """

    default_code = "unreachable"


_SCENE_CODES = {
    "unknown_asset",
    "unknown_ref",
    "ambiguous_ref",
    "no_space",
    "needs_robot",
    "unknown_environment",
    "bad_edit",
    "limit",
    "scene_busy",
    "not_saved",
    "unknown_scene",
}

_CLASS_BY_CODE: dict[str, type[Sim2BotError]] = {
    "no_simulator": NoSimulatorError,
    "simulator_disconnected": NoSimulatorError,
    "unknown_method": UnsupportedError,
    "unsupported": UnsupportedError,
    "not_supported": UnsupportedError,
    "timeout": RequestTimeout,
    "unknown_robot": RobotNotFound,
    "rejected": CommandRejected,
    "bad_command": CommandRejected,
    "out_of_range": CommandRejected,
    "wrong_length": CommandRejected,
}


def error_from_reply(error: Any, method: str = "") -> Sim2BotError:
    """Build the matching exception from a reply's ``error`` object."""
    if not isinstance(error, dict):
        return RequestError(f"Sim2Bot refused {method or 'the request'} without a reason.")
    code = str(error.get("code") or "request_failed")
    message = str(error.get("message") or f"Sim2Bot refused {method or 'the request'}.")
    hint = error.get("hint")
    details = error.get("details") if isinstance(error.get("details"), dict) else {}
    if code in _SCENE_CODES:
        cls: type[Sim2BotError] = SceneError
    else:
        cls = _CLASS_BY_CODE.get(code, RequestError)
    return cls(message, code=code, hint=str(hint) if hint else None, details=details)


__all__ = [
    "Sim2BotError",
    "NotConnectedError",
    "NoSimulatorError",
    "UnsupportedError",
    "RequestTimeout",
    "RequestError",
    "SceneError",
    "RobotNotFound",
    "CommandRejected",
    "MotionError",
    "MotionTimeout",
    "Unreachable",
    "error_from_reply",
]
