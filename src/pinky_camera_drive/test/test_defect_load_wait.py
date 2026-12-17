"""End of ⑪: after an early departure (ripe ones loaded), stop and wait for
the /harvest result (green ones in the defect bin), then ⑫."""
from pinky_camera_drive import camera_straight_drive as drive
from test_final_next_stop_route import Clock, Drive, make_step_node


def node_after_leg11(departed_early, result=False):
    node = make_step_node(step_mode=False)
    node.log.error = node.log.warning
    node.final_camera_distance = 0.625
    node.harvest_departed_early = departed_early
    node.harvest_result_received = result
    node.harvest_action_failed = False
    node.harvest_success = result
    node.harvest_defect_done = False
    node._defect_loads_over = Drive._defect_loads_over.__get__(node)
    node._start_final_straight = node.resumed.append
    node._step_gate = Drive._step_gate.__get__(node)
    Drive._finish_final_camera_drive(node)
    return node


def test_waits_for_defect_loads_then_runs_leg12():
    node = node_after_leg11(departed_early=True)
    assert node.state == drive.DriveState.DEFECT_LOAD_WAIT and node.resumed == []
    Drive._control_defect_load_wait(node, Clock(1.0))
    assert node.resumed == []                      # still loading
    node.harvest_result_received = node.harvest_success = True
    Drive._control_defect_load_wait(node, Clock(2.0))
    assert len(node.resumed) == 1


def test_no_wait_when_loading_already_done_or_no_harvest():
    assert len(node_after_leg11(departed_early=True, result=True).resumed) == 1
    assert len(node_after_leg11(departed_early=False).resumed) == 1


def test_failed_harvest_does_not_strand_pinky():
    node = node_after_leg11(departed_early=True)
    node.harvest_action_failed = True
    Drive._control_defect_load_wait(node, Clock(1.0))
    assert len(node.resumed) == 1


def test_last_defect_release_starts_leg12_before_the_result():
    node = node_after_leg11(departed_early=True)
    node.harvest_defect_done = True                 # gripper opened on the last green
    Drive._control_defect_load_wait(node, Clock(1.0))
    assert len(node.resumed) == 1
