"""SITL scenario tests: one test per requirement, asserting on recorded run data.

Each test evaluates the requirement's acceptance metric (requirements/flight_control.yaml)
on every applicable run and records the per-run values as evidence.
"""

from conftest import verify
import pytest

from vnv import scenario_metrics as sm

pytestmark = pytest.mark.sitl


# ------------------------------------------------------------------ step scenario

@pytest.mark.req('FC-ALT-001')
def test_altitude_hold_steady_state(evidence):
    verify('FC-ALT-001', sm.step_metrics, evidence)


@pytest.mark.req('FC-ALT-002')
def test_altitude_step_rise_time(evidence):
    verify('FC-ALT-002', sm.step_metrics, evidence)


@pytest.mark.req('FC-ALT-003')
def test_altitude_step_overshoot(evidence):
    verify('FC-ALT-003', sm.step_metrics, evidence)


@pytest.mark.req('FC-POS-001')
def test_position_hold_steady_state(evidence):
    verify('FC-POS-001', sm.step_metrics, evidence)


@pytest.mark.req('FC-POS-002')
def test_position_step_rise_time(evidence):
    verify('FC-POS-002', sm.step_metrics, evidence)


@pytest.mark.req('FC-POS-003')
def test_position_step_overshoot(evidence):
    verify('FC-POS-003', sm.step_metrics, evidence)


# ------------------------------------------------------------------ mission tracking

@pytest.mark.req('FC-TRK-001')
def test_mission_rmse(evidence):
    verify('FC-TRK-001', sm.mission_metrics, evidence)


@pytest.mark.req('FC-TRK-002')
def test_mission_max_error(evidence):
    verify('FC-TRK-002', sm.mission_metrics, evidence)


@pytest.mark.req('FC-TRK-003')
def test_mpc_mission_rmse(evidence):
    verify('FC-TRK-003', sm.mission_metrics, evidence)


@pytest.mark.req('FC-TRK-004')
def test_takeoff_rmse(evidence):
    verify('FC-TRK-004', sm.mission_metrics, evidence)


# ------------------------------------------------------------------ timing / solver

@pytest.mark.req('FC-TIM-001')
def test_setpoint_rate(evidence):
    verify('FC-TIM-001', sm.mission_metrics, evidence, 'setpoints.csv')


@pytest.mark.req('FC-TIM-002')
def test_setpoint_jitter(evidence):
    verify('FC-TIM-002', sm.mission_metrics, evidence, 'setpoints.csv')


@pytest.mark.req('FC-TIM-003')
def test_setpoint_max_gap(evidence):
    verify('FC-TIM-003', sm.mission_metrics, evidence, 'setpoints.csv')


@pytest.mark.req('FC-MPC-001')
def test_mpc_solve_time(evidence):
    verify('FC-MPC-001', sm.mpc_metrics, evidence)


@pytest.mark.req('FC-MPC-002')
def test_mpc_solved_fraction(evidence):
    verify('FC-MPC-002', sm.mpc_metrics, evidence)


# ------------------------------------------------------------------ failsafes

@pytest.mark.req('FC-FS-001')
def test_link_loss_px4_lands(evidence):
    verify('FC-FS-001', sm.failsafe_metrics, evidence, 'vehicle_status.csv')


@pytest.mark.req('FC-FS-002')
def test_position_loss_node_reaction(evidence):
    verify('FC-FS-002', sm.failsafe_metrics, evidence, 'events.csv')


@pytest.mark.req('FC-FS-003')
def test_geofence_excursion(evidence):
    verify('FC-FS-003', sm.failsafe_metrics, evidence)


@pytest.mark.req('FC-FS-004')
def test_failsafe_landed_and_disarmed(evidence):
    verify('FC-FS-004', sm.failsafe_metrics, evidence, 'vehicle_status.csv')


@pytest.mark.req('FC-FS-005')
def test_no_setpoints_after_px4_takes_over(evidence):
    verify('FC-FS-005', sm.failsafe_metrics, evidence, 'setpoints.csv')


# ------------------------------------------------------------------ modes / startup

@pytest.mark.req('FC-MODE-001')
def test_offboard_requested_after_priming(evidence):
    verify('FC-MODE-001', sm.mode_metrics, evidence, 'vehicle_status.csv')


@pytest.mark.req('FC-MODE-002')
def test_armed_only_in_offboard(evidence):
    verify('FC-MODE-002', sm.mode_metrics, evidence, 'vehicle_status.csv')


@pytest.mark.req('FC-MODE-003')
def test_nominal_state_sequence(evidence):
    verify('FC-MODE-003', sm.mode_metrics, evidence, 'events.csv')


@pytest.mark.req('FC-START-003')
def test_no_offboard_before_preflight_checks(evidence):
    verify('FC-START-003', sm.mode_metrics, evidence, 'vehicle_status.csv')
