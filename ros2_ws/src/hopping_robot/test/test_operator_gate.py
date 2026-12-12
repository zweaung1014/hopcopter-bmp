"""Unit tests for JumpLib/operator_gate.py: the real robot's Start, emergency stop and watchdogs,
and the firmware parameter lists."""
import math

import pytest

from hopping_robot.JumpLib.operator_gate import OperatorGate, parse_firmware_params

START, STOP = 1, 0  # Circle, Cross (SDL joy order)


def pad(start=False, stop=False):
    b = [0] * 12
    b[START], b[STOP] = int(start), int(stop)
    return b


def ready_gate(**kw):
    g = OperatorGate(mode='button', state_timeout=0.05, max_jump=0.3,
                     max_tilt=math.radians(75.0), **kw)
    g.anchor_ready = True
    g.note_state(10.0)
    return g


def test_auto_mode_runs_and_never_stops():
    g = OperatorGate(mode='auto')
    assert g.running
    assert g.tick(100.0, (0.0, 0.0, 0.0), math.radians(90.0)) is None  # no state ever: no watchdog
    assert g.stop('stop button') is None and g.running
    assert g.joy(pad(stop=True), 1.0) is None and g.running
    assert g.request_start(1.0) is None


def test_bad_mode_is_rejected():
    with pytest.raises(ValueError):
        OperatorGate(mode='manual')


def test_start_waits_for_state_and_anchor():
    g = OperatorGate(mode='button', require_anchor=True)
    assert not g.running
    assert g.request_start(1.0) == ('refused', 'no state yet (hopcopter_state)')
    g.note_state(1.0)
    assert g.request_start(1.2)[0] == 'refused'          # 200 ms old
    assert 'lio_anchor' in g.request_start(1.01)[1]
    g.anchor_ready = True
    assert g.start_blocker(1.01) is None
    assert g.request_start(1.01) == ('start', 'operator start')
    assert g.running
    assert g.request_start(1.02) is None                 # already running


def test_no_anchor_needed_when_not_required():
    g = OperatorGate(mode='button', require_anchor=False)
    g.note_state(0.0)
    assert g.request_start(0.01)[0] == 'start'


def test_start_button_press_is_a_request_on_its_edge_only():
    g = ready_gate()
    assert g.joy(pad(), 10.0) is None
    assert g.joy(pad(start=True), 10.01) == ('request', 'start button')
    assert g.joy(pad(start=True), 10.02) is None          # held (autorepeat): no new press
    assert g.joy(pad(), 10.03) is None
    assert g.joy(pad(start=True), 10.04) == ('request', 'start button')
    assert not g.running                                  # a request; the caller starts
    g.request_start(10.04)
    assert g.joy(pad(), 10.05) is None
    assert g.joy(pad(start=True), 10.06) is None          # running: nothing to ask


def test_stop_button_latches():
    g = ready_gate()
    g.request_start(10.0)
    assert g.joy(pad(stop=True), 10.01) == ('stop', 'stop button')
    assert not g.running and g.latched
    assert g.joy(pad(stop=True), 10.02) is None           # held: already stopped
    assert g.joy(pad(start=True), 10.03) == ('request', 'start button')
    g.note_state(10.03)
    assert g.request_start(10.03)[0] == 'refused'         # latched until restart
    assert 'restart' in g.start_blocker(10.03)


def test_stop_before_start_latches_too():
    g = ready_gate()
    assert g.stop('/hopcopter/stop') == ('stop', '/hopcopter/stop (before start)')
    assert g.request_start(10.0)[0] == 'refused'


def test_stop_while_both_buttons_are_down_wins():
    g = ready_gate()
    assert g.joy(pad(start=True, stop=True), 10.0) == ('stop', 'stop button (before start)')


def test_short_button_lists_do_not_crash():
    g = ready_gate()
    assert g.joy([], 10.0) is None
    assert g.joy([1], 10.01) == ('stop', 'stop button (before start)')  # index 0 only


def test_stale_state_stops():
    g = ready_gate()
    g.request_start(10.0)
    assert g.tick(10.04, (0.0, 0.0, 0.4), 0.0) is None
    ev = g.tick(10.06, (0.0, 0.0, 0.4), 0.0)
    assert ev[0] == 'stop' and 'no state for 60 ms' == ev[1]
    assert g.latched


def test_position_jump_stops():
    g = ready_gate()
    g.request_start(10.0)
    for k in range(5):  # 4 m/s: 0.04 m per tick
        g.note_state(10.0 + 0.01 * k)
        assert g.tick(10.0 + 0.01 * k, (0.04 * k, 0.0, 0.4), 0.0) is None
    g.note_state(10.05)
    ev = g.tick(10.05, (0.16 + 0.35, 0.0, 0.4), 0.0)
    assert ev[0] == 'stop' and 'jumped 0.35 m' in ev[1]


def test_first_tick_after_start_has_no_jump():
    g = ready_gate()
    g.tick(10.0, (5.0, 5.0, 5.0), 0.0)        # before start: ignored
    g.request_start(10.0)
    assert g.tick(10.01, (0.0, 0.0, 0.4), 0.0) is None


def test_tilt_stops():
    g = ready_gate()
    g.request_start(10.0)
    assert g.tick(10.01, (0.0, 0.0, 0.4), math.radians(60.0)) is None
    ev = g.tick(10.02, (0.0, 0.0, 0.4), math.radians(80.0))
    assert ev == ('stop', 'tilted 80 deg')


def test_silent_gamepad_stops_only_once_it_has_spoken():
    g = ready_gate(joy_timeout=0.5)
    g.request_start(10.0)
    g.note_state(20.0)
    assert g.tick(20.0, (0.0, 0.0, 0.4), 0.0) is None     # no gamepad ever: not armed
    g.joy(pad(), 20.0)
    g.note_state(20.4)
    assert g.tick(20.4, (0.0, 0.0, 0.4), 0.0) is None
    g.note_state(20.6)
    ev = g.tick(20.6, (0.0, 0.0, 0.4), 0.0)
    assert ev[0] == 'stop' and 'gamepad' in ev[1]


def test_watchdogs_off_at_zero():
    g = OperatorGate(mode='button', max_jump=0.0, max_tilt=0.0, require_anchor=False)
    g.note_state(0.0)
    g.request_start(0.0)
    assert g.tick(0.01, (0.0, 0.0, 0.0), 0.0) is None
    assert g.tick(0.02, (9.0, 0.0, 0.0), math.radians(170.0)) is None


def test_parse_firmware_params():
    assert parse_firmware_params('') == []
    assert parse_firmware_params('sensfusion6.gc=0') == [('sensfusion6.gc', 0)]
    got = parse_firmware_params('stabilizer.kpxy=45000.0, powerDist.mt=2950  stabilizer.kdz=8e1')
    assert got == [('stabilizer.kpxy', 45000.0), ('powerDist.mt', 2950), ('stabilizer.kdz', 80.0)]
    assert isinstance(got[0][1], float) and isinstance(got[1][1], int)
    for bad in ('gc=0', 'a.b.c=1', 'sensfusion6.gc', 'sensfusion6.gc=', 'a.b=x', '.b=1'):
        with pytest.raises(ValueError):
            parse_firmware_params(bad)
