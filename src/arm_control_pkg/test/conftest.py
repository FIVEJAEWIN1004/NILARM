"""Every test starts from the harvest modules' import-time state.

configure_selective_speed() (also via v5.run_harvest) rewires module-level
hooks and constants of scan / v2 / v4 / joint_trajectory for good; without
this, a test's result depended on which tests ran before it.
"""

import importlib

import pytest

_MODULES = (
    "arm_control_pkg.pumpkin_harvest.joint_trajectory",
    "arm_control_pkg.pumpkin_harvest.pumpkin_detected_approach_validation",
    "arm_control_pkg.pumpkin_harvest.pumpkin_multiangle_approach_validation",
    "arm_control_pkg.pumpkin_harvest.pumpkin_orange_auto_grasp_validation",
    "arm_control_pkg.pumpkin_harvest.pumpkin_auto_scan_count_orange_harvest",
    "arm_control_pkg.pumpkin_harvest.pumpkin_full_auto_orange_harvest_to_bin_v2",
    "arm_control_pkg.pumpkin_harvest.pumpkin_full_auto_orange_harvest_to_bin_v4",
    "arm_control_pkg.pumpkin_harvest.pumpkin_full_auto_orange_harvest_to_bin_v5",
)


def _snapshot():
    saved = {}
    for name in _MODULES:
        try:
            module = importlib.import_module(name)
        except Exception:  # an optional dependency missing: nothing to keep
            continue
        saved[module] = dict(vars(module))
    return saved


_PRISTINE = None


@pytest.fixture(autouse=True)
def _pristine_harvest_modules():
    global _PRISTINE
    if _PRISTINE is None:
        _PRISTINE = _snapshot()
    for module, state in _PRISTINE.items():
        vars(module).update(state)
    yield
    for module, state in _PRISTINE.items():
        for key in set(vars(module)) - set(state):
            del vars(module)[key]
        vars(module).update(state)


@pytest.fixture(autouse=True)
def _no_scan_view_images(_pristine_harvest_modules, monkeypatch):
    """Tests never write into the real .nilarm_logs/scan_views."""
    for module in _PRISTINE:
        if hasattr(module, "SCAN_VIEW_DIR"):
            monkeypatch.setattr(module, "SCAN_VIEW_DIR", None)
