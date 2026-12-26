#!/usr/bin/env python3
"""Unit tests for Prius Prime personality tuning, Relaxed cruise recovery, CurveSpeed, and Steering Arc wiring."""
from pathlib import Path
from types import SimpleNamespace
import ast
import sys
import unittest
from unittest.mock import MagicMock

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]

# Stub compiled/hardware modules unavailable in lightweight host test environments
for _mod in (
  "openpilot.cereal.messaging",
  "openpilot.common.params",
  "openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.acados_ocp_solver_pyx",
):
  if _mod not in sys.modules:
    sys.modules[_mod] = MagicMock()

from openpilot.cereal import log
from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost, get_accel_boost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, MAX_CURVE_DECEL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_jerk_factor, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import (
  get_cruise_accel,
  get_cruise_jerk_vals,
  get_cruise_max_accel_vals,
)
from openpilot.selfdrive.modeld.constants import ModelConstants


def _make_sm(personality, v_ego, plan_avg_v, should_stop=False, end_v=None, lead=None):
  t = [0.0, 10.0]
  x = [0.0, plan_avg_v * 10.0]
  vel = [v_ego, v_ego if end_v is None else end_v]
  if lead is None:
    lead = SimpleNamespace(present=False, dRel=0.0, vLead=0.0, vRel=0.0)
  return {
    "selfdriveState": SimpleNamespace(personality=personality),
    "carState": SimpleNamespace(vEgo=v_ego),
    "radarState": SimpleNamespace(leadOne=lead),
    "modelV2": SimpleNamespace(
      position=SimpleNamespace(t=t, x=x),
      velocity=SimpleNamespace(x=vel),
      action=SimpleNamespace(shouldStop=should_stop),
    ),
  }


def _make_curve_model(v_ego, curvatures, velocities=None):
  t = np.array(ModelConstants.T_IDXS, dtype=float)
  if velocities is None:
    v = np.full_like(t, v_ego)
  else:
    v = np.array(velocities, dtype=float)
  x = np.cumsum(np.diff(t, prepend=0.0) * v)
  yaw_rate = np.array(curvatures, dtype=float) * v
  return SimpleNamespace(
    position=SimpleNamespace(t=t.tolist(), x=x.tolist()),
    velocity=SimpleNamespace(x=v.tolist()),
    orientationRate=SimpleNamespace(z=yaw_rate.tolist()),
  )


class TestPersonalityTuningAndRelaxedRecovery(unittest.TestCase):
  def test_personality_hierarchy(self):
    rel_bias, rel_gain, rel_floor = get_accel_boost(log.LongitudinalPersonality.relaxed)
    std_bias, std_gain, std_floor = get_accel_boost(log.LongitudinalPersonality.standard)
    agg_bias, agg_gain, agg_floor = get_accel_boost(log.LongitudinalPersonality.aggressive)

    # Aggressive takes previous Standard boost (0.15, 0.10); Standard is dialed back; Relaxed has zero punch boost
    self.assertAlmostEqual(agg_bias, 0.15)
    self.assertAlmostEqual(agg_gain, 0.10)
    self.assertLess(std_bias, agg_bias)
    self.assertLess(std_gain, agg_gain)
    self.assertEqual(rel_bias, 0.0)
    self.assertEqual(rel_gain, 0.0)
    self.assertGreater(rel_floor, 0.3)

    # Cruise jerk and max accel strictly increase from Relaxed -> Standard -> Aggressive
    self.assertLess(get_cruise_jerk_vals(log.LongitudinalPersonality.relaxed)[0],
                    get_cruise_jerk_vals(log.LongitudinalPersonality.standard)[0])
    self.assertLess(get_cruise_jerk_vals(log.LongitudinalPersonality.standard)[0],
                    get_cruise_jerk_vals(log.LongitudinalPersonality.aggressive)[0])
    self.assertLess(get_cruise_max_accel_vals(log.LongitudinalPersonality.relaxed)[2],
                    get_cruise_max_accel_vals(log.LongitudinalPersonality.standard)[2])
    self.assertLess(get_cruise_max_accel_vals(log.LongitudinalPersonality.standard)[2],
                    get_cruise_max_accel_vals(log.LongitudinalPersonality.aggressive)[2])

    # Standard MPC jerk_factor dialed back compared to Aggressive (0.9)
    self.assertAlmostEqual(get_jerk_factor(log.LongitudinalPersonality.aggressive), 0.9)
    self.assertGreater(get_jerk_factor(log.LongitudinalPersonality.standard), 0.9)
    self.assertGreater(get_jerk_factor(log.LongitudinalPersonality.relaxed),
                       get_jerk_factor(log.LongitudinalPersonality.standard))
    self.assertAlmostEqual(get_T_FOLLOW(log.LongitudinalPersonality.relaxed), 1.75)

  def test_cruise_accel_respects_personality_ceiling(self):
    # At 40 mph (18 m/s) accelerating from 0 toward 75 mph cruise, steady-state cruise accel respects each ceiling
    def ramp_cruise(personality):
      a = 0.0
      for _ in range(100):  # 5 s
        a = get_cruise_accel(33.5, 18.0, a, a, DT_MDL, personality=personality)
      return a

    a_rel = ramp_cruise(log.LongitudinalPersonality.relaxed)
    a_std = ramp_cruise(log.LongitudinalPersonality.standard)
    a_agg = ramp_cruise(log.LongitudinalPersonality.aggressive)
    self.assertAlmostEqual(a_rel, 0.9, places=3)
    self.assertAlmostEqual(a_std, 1.2, places=3)
    self.assertAlmostEqual(a_agg, ACCEL_MAX, places=3)
    self.assertLess(a_rel, a_std)
    self.assertLess(a_std, a_agg)

  def test_relaxed_recovers_from_60mph_to_75mph_on_clear_highway(self):
    ab = AccelBoost(dt=DT_MDL)
    v_ego = 26.8  # 60 mph
    # E2E model is neutral (0.0 m/s^2, holding 60 mph) on clear highway after lead moves away
    sm = _make_sm(log.LongitudinalPersonality.relaxed, v_ego=v_ego, plan_avg_v=v_ego)
    out = 0.0
    for _ in range(60):  # 3 seconds
      out = ab.update(sm, output_a_target_e2e=0.0, curve_offset=0.0)
    self.assertGreater(out, 0.30)  # cleanly above Toyota's 0.30 permit_off threshold
    self.assertLessEqual(out, 0.36)  # stays smooth and relaxed

    # When model already accelerates strongly (+1.0 m/s^2), Relaxed adds zero extra punch
    strong = ab.update(sm, output_a_target_e2e=1.0, curve_offset=0.0)
    self.assertAlmostEqual(strong, 1.0, places=5)

    # Instant drop when model predicts a slowdown (red light / slow traffic ahead)
    sm_slow = _make_sm(log.LongitudinalPersonality.relaxed, v_ego=v_ego, plan_avg_v=v_ego - 2.0)
    out_slow = ab.update(sm_slow, output_a_target_e2e=-0.4, curve_offset=0.0)
    self.assertAlmostEqual(out_slow, -0.4, places=5)

    # Instant drop when approaching a red light / slowing velocity plan even if raw accel momentarily floats to 0
    ab.reset()
    for _ in range(40):
      ab.update(sm, output_a_target_e2e=0.0, curve_offset=0.0)
    sm_red_light = _make_sm(log.LongitudinalPersonality.relaxed, v_ego=18.0, plan_avg_v=18.0, end_v=5.0)
    self.assertAlmostEqual(ab.update(sm_red_light, output_a_target_e2e=0.0, curve_offset=0.0), 0.0, places=5)

    # Instant drop when closing on a stopped/slow car ahead at a red light
    ab.reset()
    for _ in range(40):
      ab.update(sm, output_a_target_e2e=0.0, curve_offset=0.0)
    stopped_lead = SimpleNamespace(present=True, dRel=85.0, vLead=1.0, vRel=-17.0)
    sm_closing = _make_sm(log.LongitudinalPersonality.relaxed, v_ego=18.0, plan_avg_v=18.0, lead=stopped_lead)
    self.assertAlmostEqual(ab.update(sm_closing, output_a_target_e2e=0.0, curve_offset=0.0), 0.0, places=5)

    # Instant drop when curve deceleration is active
    ab.reset()
    for _ in range(40):
      ab.update(sm, output_a_target_e2e=0.0, curve_offset=0.0)
    out_curve = ab.update(sm, output_a_target_e2e=0.0, curve_offset=-0.5)
    self.assertAlmostEqual(out_curve, 0.0, places=5)

  def test_lead_departing_guard_only_fires_on_low_speed_launch(self):
    # Verify longitudinal_planner's moving-lead guard won't override red-light braking at 40 mph
    lp_src = (REPO_ROOT / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
    self.assertIn("v_ego < 4.5", lp_src)
    self.assertIn("lead_one.dRel < 25.0", lp_src)
    self.assertIn("lead_one.vLead > 0.5", lp_src)
    self.assertIn("lead_one.vRel > 0.2", lp_src)


class TestCurveSpeed(unittest.TestCase):
  def test_early_kinematic_slowdown_at_far_horizon(self):
    cs = CurveSpeed(dt=DT_MDL)
    v_ego = 31.3  # 70 mph
    t = np.array(ModelConstants.T_IDXS, dtype=float)
    # Tight R = 250 m highway curve starting at t >= 5.5 s (lat_accel = 3.9 m/s^2 >> 2.2 m/s^2)
    curv = np.where(t >= 5.5, 1.0 / 250.0, 0.0)
    model = _make_curve_model(v_ego, curv)

    a_lim = ACCEL_MAX
    for _ in range(25):  # 1.25 s
      a_lim = cs.update(model, roll=0.0, v_ego=v_ego, a_prev=0.0)
    self.assertTrue(cs.active)
    self.assertLess(a_lim, -0.8)  # strong early braking well before entering curve
    self.assertGreaterEqual(a_lim, MAX_CURVE_DECEL)

  def test_catches_curve_even_when_model_velocity_dips(self):
    cs = CurveSpeed(dt=DT_MDL)
    v_ego = 29.0  # 65 mph
    t = np.array(ModelConstants.T_IDXS, dtype=float)
    # Model predicts lower v=21 m/s in a tight R = 250 m curve,
    # but at our current speed 29 m/s, 29^2 / 250 = 3.36 m/s^2 >> 2.18 m/s^2 ceiling
    v_pred = np.where(t >= 4.5, 21.0, v_ego)
    curv = np.where(t >= 4.5, 1.0 / 250.0, 0.0)
    model = _make_curve_model(v_ego, curv, velocities=v_pred)

    a_lim = ACCEL_MAX
    for _ in range(20):
      a_lim = cs.update(model, roll=0.0, v_ego=v_ego, a_prev=0.0)
    self.assertTrue(cs.active)
    self.assertLess(a_lim, -0.5)

  def test_rejects_single_point_noise_spike(self):
    cs = CurveSpeed(dt=DT_MDL)
    v_ego = 31.3
    curv = np.zeros(ModelConstants.IDX_N)
    curv[25] = 0.01  # single noisy horizon sample
    model = _make_curve_model(v_ego, curv)
    a_lim = cs.update(model, roll=0.0, v_ego=v_ego, a_prev=0.0)
    self.assertFalse(cs.active)
    self.assertAlmostEqual(a_lim, ACCEL_MAX)

  def test_no_false_slowdown_on_freeway_sweep_or_low_speed(self):
    cs = CurveSpeed(dt=DT_MDL)
    # Normal banked freeway sweep R = 520 m at 75 mph (33.5 m/s) -> 2.16 m/s^2 < 2.20 m/s^2 ceiling
    curv = np.full(ModelConstants.IDX_N, 1.0 / 520.0)
    model = _make_curve_model(33.5, curv)
    a_lim = cs.update(model, roll=0.0, v_ego=33.5, a_prev=0.0)
    self.assertFalse(cs.active)
    self.assertAlmostEqual(a_lim, ACCEL_MAX)

    # Tight turn at low city speed (4 m/s) -> skipped
    tight = np.full(ModelConstants.IDX_N, 0.1)
    model_slow = _make_curve_model(4.0, tight)
    a_lim = cs.update(model_slow, roll=0.0, v_ego=4.0, a_prev=0.0)
    self.assertFalse(cs.active)
    self.assertAlmostEqual(a_lim, ACCEL_MAX)

  def test_releases_smoothly_after_curve(self):
    cs = CurveSpeed(dt=DT_MDL)
    v_ego = 30.0
    t = np.array(ModelConstants.T_IDXS, dtype=float)
    curve_model = _make_curve_model(v_ego, np.where(t >= 4.0, 1.0 / 250.0, 0.0))
    straight_model = _make_curve_model(v_ego, np.zeros(ModelConstants.IDX_N))

    for _ in range(30):
      cs.update(curve_model, roll=0.0, v_ego=v_ego, a_prev=0.0)
    self.assertTrue(cs.active)
    self.assertLess(cs.a_limit, -0.5)

    for _ in range(120):
      cs.update(straight_model, roll=0.0, v_ego=v_ego, a_prev=0.0)
    self.assertFalse(cs.active)
    self.assertAlmostEqual(cs.a_limit, ACCEL_MAX)


class TestSteeringArcWiring(unittest.TestCase):
  def test_params_and_ui_files_parse_and_wire_torque_bar(self):
    params_h = (REPO_ROOT / "openpilot/common/params_keys.h").read_text()
    self.assertIn('{"TorqueBar", {PERSISTENT, BOOL, "1"}}', params_h)
    self.assertIn('{"OffroadMode", {CLEAR_ON_MANAGER_START, BOOL, "0"}}', params_h)

    for rel in (
      "openpilot/selfdrive/ui/ui_state.py",
      "openpilot/selfdrive/ui/layouts/settings/toggles.py",
      "openpilot/selfdrive/ui/layouts/settings/device.py",
      "openpilot/selfdrive/ui/layouts/settings/software.py",
      "openpilot/selfdrive/ui/onroad/hud_renderer.py",
      "openpilot/selfdrive/ui/mici/onroad/torque_bar.py",
      "openpilot/system/hardware/hardwared.py",
    ):
      src = (REPO_ROOT / rel).read_text()
      ast.parse(src, filename=rel)

    hud_src = (REPO_ROOT / "openpilot/selfdrive/ui/onroad/hud_renderer.py").read_text()
    self.assertIn("TorqueBar(scale=3.0)", hud_src)
    self.assertIn("ui_state.torque_bar", hud_src)

    tb_src = (REPO_ROOT / "openpilot/selfdrive/ui/mici/onroad/torque_bar.py").read_text()
    self.assertIn("ui_state.mads_active", tb_src)

    hw_src = (REPO_ROOT / "openpilot/system/hardware/hardwared.py").read_text()
    self.assertIn('params.get_bool("OffroadMode")', hw_src)
    self.assertIn('onroad_conditions["not_offroad_mode"]', hw_src)


class TestTurnDesireStandstillAndRepulse(unittest.TestCase):
  def test_turn_desire_active_at_standstill_and_repulses_on_launch(self):
    from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

    sys.modules["openpilot.common.params"].Params.return_value.get_bool.return_value = True
    dh = DesireHelper()
    dh.lane_turn_desire = True

    cs = SimpleNamespace(
      vEgo=0.0,
      leftBlinker=True,
      rightBlinker=False,
      leftBlindspot=False,
      rightBlindspot=False,
      steeringPressed=False,
      steeringTorque=0.0,
    )

    # Stopped at a red light (lateral_active=False) -> turnLeft still fires immediately!
    for _ in range(45):  # 2.25 s stopped
      dh.update(cs, lateral_active=False, lane_change_prob=0.0)
      self.assertEqual(dh.desire, log.Desire.turnLeft)

    # Launching from the stop -> 1-frame drop to none so modeld sees a fresh rising edge
    cs.vEgo = 1.0
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, log.Desire.none)

    # Next frame -> turnLeft pulses cleanly into the intersection
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, log.Desire.turnLeft)

    # Re-nudging left while already armed refreshes the rising-edge pulse on demand
    cs.steeringPressed = True
    cs.steeringTorque = 40.0
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, log.Desire.none)
    cs.steeringPressed = False
    cs.steeringTorque = 0.0
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, log.Desire.turnLeft)

  def test_rolling_turn_lane_waits_for_directional_nudge(self):
    from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

    sys.modules["openpilot.common.params"].Params.return_value.get_bool.return_value = True
    dh = DesireHelper()
    dh.lane_turn_desire = True

    cs = SimpleNamespace(
      vEgo=7.0,  # ~15.7 mph rolling down a long left-turn lane
      leftBlinker=True,
      rightBlinker=False,
      leftBlindspot=False,
      rightBlindspot=False,
      steeringPressed=False,
      steeringTorque=0.0,
    )
    # Without nudge -> stays straight, does not dive into early driveways
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, log.Desire.none)

    # Opposite-direction torque does NOT arm left turn
    cs.steeringPressed = True
    cs.steeringTorque = -50.0
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, log.Desire.none)

    # Matching left nudge arms turnLeft immediately
    cs.steeringTorque = 50.0
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, log.Desire.turnLeft)


class TestStandstillAlerts(unittest.TestCase):
  def _make_params(self, green=True, lead=True):
    p = MagicMock()
    p.get_bool.side_effect = lambda k: {"GreenLightAlert": green, "LeadDepartAlert": lead}[k]
    return p

  def _make_cs(self, v_ego=0.0, standstill=True, gas=False, gear=None):
    from opendbc.car.structs import car
    return SimpleNamespace(
      vEgo=v_ego,
      standstill=standstill,
      gasPressed=gas,
      gearShifter=car.CarState.GearShifter.drive if gear is None else gear,
    )

  def _make_model(self, max_x=5.0, should_stop=True):
    return SimpleNamespace(
      position=SimpleNamespace(x=[0.0, max_x]),
      action=SimpleNamespace(shouldStop=should_stop),
    )

  def _make_radar(self, present=False, d_rel=0.0, v_lead=0.0):
    return SimpleNamespace(leadOne=SimpleNamespace(present=present, dRel=d_rel, vLead=v_lead))

  def test_green_light_chime_in_red_light_hold_and_disengaged(self):
    from openpilot.selfdrive.selfdrived.standstill_alerts import StandstillAlerts
    sa = StandstillAlerts(self._make_params(), dt=0.1)
    cs = self._make_cs()
    no_lead = self._make_radar(present=False)

    # Stopped at red light with HoldAtRedLight active (enabled=True, red_light_hold=True)
    red_model = self._make_model(max_x=5.0, should_stop=True)
    for _ in range(25):  # 2.5 s stopped
      self.assertEqual(sa.update(cs, red_model, no_lead, enabled=True, red_light_hold=True), [])

    # Light turns green -> chimes ONCE after 0.35 s debounce
    green_model = self._make_model(max_x=50.0, should_stop=False)
    fired = []
    for _ in range(10):
      fired.extend(sa.update(cs, green_model, no_lead, enabled=True, red_light_hold=True))
    self.assertEqual(fired, [log.OnroadEvent.EventName.greenLightAlert])

  def test_no_false_green_light_chime_on_open_road_or_park(self):
    from opendbc.car.structs import car
    from openpilot.selfdrive.selfdrived.standstill_alerts import StandstillAlerts
    sa = StandstillAlerts(self._make_params(), dt=0.1)
    no_lead = self._make_radar(present=False)
    open_model = self._make_model(max_x=80.0, should_stop=False)

    # Stopped on an open road with no red light ever seen -> never arms or chimes
    for _ in range(40):
      self.assertEqual(sa.update(self._make_cs(), open_model, no_lead, enabled=False, red_light_hold=False), [])

    # Stopped in Park at a red light that turns green -> never chimes
    red_model = self._make_model(max_x=5.0, should_stop=True)
    park_cs = self._make_cs(gear=car.CarState.GearShifter.park)
    for _ in range(30):
      self.assertEqual(sa.update(park_cs, red_model, no_lead, enabled=False, red_light_hold=False), [])
    for _ in range(10):
      self.assertEqual(sa.update(park_cs, open_model, no_lead, enabled=False, red_light_hold=False), [])

  def test_lead_depart_chime_when_disengaged_and_not_when_engaged(self):
    from openpilot.selfdrive.selfdrived.standstill_alerts import StandstillAlerts
    sa = StandstillAlerts(self._make_params(), dt=0.1)
    cs = self._make_cs()
    red_model = self._make_model(max_x=5.0, should_stop=True)
    stopped_lead = self._make_radar(present=True, d_rel=5.0, v_lead=0.0)

    # Stopped behind a lead car for 3.5 s while disengaged (or MADS-only)
    for _ in range(35):
      self.assertEqual(sa.update(cs, red_model, stopped_lead, enabled=False, red_light_hold=False), [])

    # Lead pulls away (> 1.2 m delta, > 0.5 m/s) -> chimes ONCE
    moving_lead = self._make_radar(present=True, d_rel=7.5, v_lead=2.0)
    fired = []
    for _ in range(10):
      fired.extend(sa.update(cs, red_model, moving_lead, enabled=False, red_light_hold=False))
    self.assertEqual(fired, [log.OnroadEvent.EventName.leadDepartAlert])

    # When ACC is enabled behind a lead, openpilot auto-follows so Lead Depart chime stays silent
    sa2 = StandstillAlerts(self._make_params(), dt=0.1)
    for _ in range(35):
      self.assertEqual(sa2.update(cs, red_model, stopped_lead, enabled=True, red_light_hold=False), [])
    for _ in range(10):
      self.assertEqual(sa2.update(cs, red_model, moving_lead, enabled=True, red_light_hold=False), [])


if __name__ == "__main__":
  unittest.main()
