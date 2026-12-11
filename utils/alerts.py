"""
Dashboard alerts.

WPILib's ``Alert`` shows a message on the dashboard (Elastic, raptaboard and
AdvantageScope all show them) while ``set(True)``. Make alerts with
:func:`error_alert`, :func:`warning_alert` and :func:`info_alert` so the
urgency names (``HIGH``, ``MEDIUM``, ``LOW``) are in one place.

Every alert needs an ``id``, and WPILib allows only one alert per id. It
defaults to the text, which is fine for a message that never changes. Pass
``alert_id`` when you change the text later with ``set_text``. Asking for an
id that already exists gives back that same alert (with the new text), so
building a second drivetrain in a test doesn't fail.

Example:
    >>> from utils.alerts import error_alert
    >>> alert = error_alert("Front-left absolute encoder not responding")
    >>> alert.set(True)   # shows on the dashboard
    >>> alert.set(False)  # hides it again
"""

from wpiutil import Alert

_alerts: dict[str, Alert] = {}
"""Every alert made so far, by id: WPILib allows only one alert per id."""

__all__ = ["Alert", "error_alert", "info_alert", "warning_alert"]


def error_alert(text: str, alert_id: str | None = None) -> Alert:
    """An alert for something that stops part of the robot from working.

    Args:
        text: The message the dashboard shows.
        alert_id: A name no other alert uses (the text when left out).
    """
    return _make(alert_id or text, text, Alert.Level.HIGH)


def warning_alert(text: str, alert_id: str | None = None) -> Alert:
    """An alert for something that still works but needs a look.

    Args:
        text: The message the dashboard shows.
        alert_id: A name no other alert uses (the text when left out).
    """
    return _make(alert_id or text, text, Alert.Level.MEDIUM)


def info_alert(text: str, alert_id: str | None = None) -> Alert:
    """An alert that is only for information.

    Args:
        text: The message the dashboard shows.
        alert_id: A name no other alert uses (the text when left out).
    """
    return _make(alert_id or text, text, Alert.Level.LOW)


def _make(alert_id: str, text: str, level: Alert.Level) -> Alert:
    """The alert with this id: the one made earlier (new text), or a new one."""
    alert = _alerts.get(alert_id)
    if alert is None:
        alert = _alerts[alert_id] = Alert(alert_id, text, level)
    else:
        alert.set_text(text)
    return alert
