"""/camera_drive/enable: needs /harvest, then asks for the pre-scan itself."""

import types

import pytest

from pinky_camera_drive import camera_straight_drive as drive


class Ready:
    def __init__(self, ready):
        self.ready, self.calls = ready, 0

    def server_is_ready(self):
        return self.ready

    def service_is_ready(self):
        return self.ready

    def call_async(self, _request):
        self.calls += 1
        return types.SimpleNamespace(add_done_callback=lambda _cb: None)


def enable(harvest_up=True, prescan_up=True, use_harvest=True, prescan=True):
    log = types.SimpleNamespace(info=print, warning=print)
    node = types.SimpleNamespace(
        get_clock=lambda: types.SimpleNamespace(now=lambda: 0),
        _is_stale=lambda *_a: False, last_frame_time=0, frame_timeout=1,
        path_detected=True, current_x=0.0, current_y=0.0, last_odom_time=0,
        odom_timeout=1, use_harvest_action=use_harvest, prescan_on_enable=prescan,
        harvest_action_client=Ready(harvest_up), prescan_client=Ready(prescan_up),
        _reset_harvest_action_state=lambda: None, get_logger=lambda: log,
        _publish_media=lambda *_a: None, display_mode_pub=None, music_pub=None)
    node._request_prescan = lambda: drive.CameraStraightDrive._request_prescan(node)
    response = drive.CameraStraightDrive._enable_callback(
        node, types.SimpleNamespace(data=True),
        types.SimpleNamespace(success=None, message=''))
    return response, node


def test_enable_then_one_prescan():
    response, node = enable()
    assert response.success and node.enabled
    assert node.prescan_client.calls == 1


def test_no_harvest_server_never_enables_or_prescans():
    response, node = enable(harvest_up=False)
    assert not response.success and 'no /harvest' in response.message
    assert node.prescan_client.calls == 0


@pytest.mark.parametrize('kw', [{'use_harvest': False}, {'prescan': False},
                                {'prescan_up': False}])
def test_prescan_off_or_missing_still_drives(kw):
    response, node = enable(**kw)
    assert response.success and node.prescan_client.calls == 0
