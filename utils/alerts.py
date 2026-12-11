"""
Dashboard alerts.

WPILib's ``Alert`` shows a message on the dashboard (Elastic, raptaboard and
AdvantageScope all show them) while ``set(True)``. Make alerts with
:func:`error_alert`, :func:`warning_alert` and :func:`info_alert` so the
urgency names (``HIGH``, ``MEDIUM``, ``LOW``) are in one place.

Every alert needs an ``id`` that no other alert uses. It defaults to the
text, which is fine for a message that never changes. Pass ``alert_id`` when
you change the text later with ``set_text``.

Example:
    >>> from utils.alerts import error_alert
    >>> alert = error_alert("Front-left absolute encoder not responding")
    >>> alert.set(True)   # shows on the dashboard
    >>> alert.set(False)  # hides it again
"""

from wpiutil import Alert

__all__ = ["Alert", "error_alert", "info_alert", "warning_alert"]


def error_alert(text: str, alert_id: str | None = None) -> Alert:
    """An alert for something that stops part of the robot from working.

    Args:
        text: The message the dashboard shows.
        alert_id: A name no other alert uses (the text when left out).
    """
    return Alert(alert_id or text, text, Alert.Level.HIGH)


def warning_alert(text: str, alert_id: str | None = None) -> Alert:
    """An alert for something that still works but needs a look.

    Args:
        text: The message the dashboard shows.
        alert_id: A name no other alert uses (the text when left out).
    """
    return Alert(alert_id or text, text, Alert.Level.MEDIUM)


def info_alert(text: str, alert_id: str | None = None) -> Alert:
    """An alert that is only for information.

    Args:
        text: The message the dashboard shows.
        alert_id: A name no other alert uses (the text when left out).
    """
    return Alert(alert_id or text, text, Alert.Level.LOW)
