# -*- coding: utf-8 -*-
from pouk_coordinator import mission_fsm as M


def test_happy_path():
    c = M.MissionCoordinator(max_retries=2, step_timeout=10.0)
    assert c.start_mission(0.0, True)[0]
    assert c.state == M.APPROACH_TABLE
    assert c.on_event('base_arrived', 2.0)[0] and c.state == M.ALIGN_BASE
    assert c.on_event('base_aligned', 4.0)[0] and c.state == M.PRE_GRASP
    assert c.on_event('arm_reached', 6.0)[0] and c.state == M.DESCEND
    assert c.on_event('arm_reached', 8.0)[0] and c.state == M.GRASP
    assert c.on_event('gripper_closed', 9.0)[0] and c.state == M.VERIFY_GRASP
    assert c.on_event('grasp_ok', 10.0)[0] and c.state == M.LIFT
    assert c.on_event('arm_reached', 12.0)[0] and c.state == M.DONE


def test_grasp_retry_then_success():
    c = M.MissionCoordinator(max_retries=2)
    c.start_mission(0.0, True)
    for ev, t in [('base_arrived', 1.0), ('base_aligned', 2.0), ('arm_reached', 3.0),
                  ('arm_reached', 4.0), ('gripper_closed', 5.0)]:
        c.on_event(ev, t)
    assert c.state == M.VERIFY_GRASP
    assert c.on_event('grasp_failed', 6.0)[0]
    assert c.state == M.PRE_GRASP and c.retries == 1
    for ev, t in [('arm_reached', 7.0), ('arm_reached', 8.0), ('gripper_closed', 9.0)]:
        c.on_event(ev, t)
    assert c.on_event('grasp_ok', 10.0)[0] and c.state == M.LIFT


def test_grasp_retries_exhausted_goes_to_fault():
    c = M.MissionCoordinator(max_retries=1)
    c.start_mission(0.0, True)
    for ev, t in [('base_arrived', 1.0), ('base_aligned', 2.0), ('arm_reached', 3.0),
                  ('arm_reached', 4.0), ('gripper_closed', 5.0)]:
        c.on_event(ev, t)
    c.on_event('grasp_failed', 6.0)
    assert c.state == M.PRE_GRASP
    for ev, t in [('arm_reached', 7.0), ('arm_reached', 8.0), ('gripper_closed', 9.0)]:
        c.on_event(ev, t)
    c.on_event('grasp_failed', 10.0)
    assert c.state == M.FAULT


def test_fault_from_any_state_and_reset():
    for st in M.STATES:
        assert M.next_state(st, 'fault') == M.FAULT
    c = M.MissionCoordinator(step_timeout=5.0)
    c.start_mission(0.0, True)
    c.tick(6.0, True)
    assert c.state == M.FAULT
    assert not c.reset(False)[0]
    assert c.reset(True)[0] and c.state == M.IDLE