"""pinky_status_display LED logic, no hardware: off until the drive starts."""

import sys
import types

import pytest

for name in ('pinky_lcd', 'pinkylib'):  # Pi-only vendor libraries
    sys.modules.setdefault(name, types.SimpleNamespace(LCD=object, LED=object))

from pinky_media import pinky_status_display as display  # noqa: E402


class FakeLed:
    def __init__(self):
        self.colors = []

    def fill(self, color):
        self.colors.append(color)


def node(off_until_moving=True):
    n = types.SimpleNamespace(
        _led=FakeLed(), _current_led_state=None,
        _drive_started=not off_until_moving,
        get_logger=lambda: types.SimpleNamespace(info=lambda _t: None,
                                                 error=lambda _t: None))
    return n


def set_state(n, moving):
    display.PinkyStatusDisplay._set_led_state(n, moving, 'test')


def test_led_stays_off_on_standby_then_red_green_after_the_drive_starts():
    n = node()
    set_state(n, False)          # startup / DISABLED standby / zero cmd_vel
    set_state(n, False)
    assert n._led.colors == [display.OFF]
    set_state(n, True)           # the drive started
    set_state(n, False)          # stopped afterwards: RED as before
    assert n._led.colors == [display.OFF, display.GREEN, display.RED]


def test_option_off_keeps_the_old_red_at_startup():
    n = node(off_until_moving=False)
    set_state(n, False)
    assert n._led.colors == [display.RED]
