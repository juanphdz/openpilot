#!/usr/bin/env python3
import numpy as np

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MAX_BP = [0., 9.0, 18.0, 25.0, 40.0]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
RED_LIGHT_HOLD_LEAD_DIST = 15.0   # m; cars farther than this (e.g. across intersection) don't count as a lead ahead
RED_LIGHT_HOLD_CLEAR_SPEED = 1.5  # m/s (~3.4 mph); clears gas-release & lead-stop latches once rolling


def get_cruise_jerk_vals(personality=log.LongitudinalPersonality.standard):
  if personality == log.LongitudinalPersonality.relaxed:
    return [1.3, 0.95, 0.65, 0.45]
  elif personality == log.LongitudinalPersonality.standard:
    return [1.8, 1.25, 0.8, 0.55]
  elif personality == log.LongitudinalPersonality.aggressive:
    return [2.5, 1.6, 0.9, 0.6]
  else:
    raise NotImplementedError("Longitudinal personality not supported")


def get_cruise_max_accel_vals(personality=log.LongitudinalPersonality.standard):
  if personality == log.LongitudinalPersonality.relaxed:
    return [1.4, 1.2, 0.9, 0.7, 0.55]
  elif personality == log.LongitudinalPersonality.standard:
    return [1.8, 1.6, 1.2, 0.9, 0.7]
  elif personality == log.LongitudinalPersonality.aggressive:
    return [ACCEL_MAX, ACCEL_MAX, ACCEL_MAX, ACCEL_MAX, ACCEL_MAX]
  else:
    raise NotImplementedError("Longitudinal personality not supported")


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN,
                     personality=log.LongitudinalPersonality.standard):
  a_cruise_max = float(np.interp(v_ego, A_CRUISE_MAX_BP, get_cruise_max_accel_vals(personality)))
  target_accel = np.clip(v_cruise - v_ego, a_min, a_cruise_max)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, get_cruise_jerk_vals(personality))
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    self.params = Params()
    self.autospeed_enabled = self.params.get_bool("AutospeedEnabled")
    self.hold_at_red_light_enabled = self.params.get_bool("HoldAtRedLight")
    self.red_light_hold = False
    self.hold_cleared_by_gas = False
    self.stopped_behind_lead = False
    self._param_frame = 0

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _update_red_light_hold(self, sm, v_ego: float, lead_one, output_should_stop_e2e: bool) -> None:
    if not self.hold_at_red_light_enabled or not self.autospeed_enabled or not sm['selfdriveState'].enabled:
      self.red_light_hold = False
      self.hold_cleared_by_gas = False
      self.stopped_behind_lead = False
      return

    has_close_lead = bool(lead_one.present and lead_one.dRel < RED_LIGHT_HOLD_LEAD_DIST)
    stopped = bool(sm['carState'].standstill or v_ego < 0.3)

    if v_ego > RED_LIGHT_HOLD_CLEAR_SPEED:
      self.hold_cleared_by_gas = False
      self.stopped_behind_lead = False

    if sm['carState'].gasPressed:
      self.red_light_hold = False
      self.hold_cleared_by_gas = True
      return

    if stopped:
      if has_close_lead:
        self.stopped_behind_lead = True
        if lead_one.vLead > 0.5 or lead_one.vRel > 0.2:
          self.red_light_hold = False
      elif output_should_stop_e2e and not self.stopped_behind_lead and not self.hold_cleared_by_gas:
        self.red_light_hold = True

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_a_limit = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll, v_ego=v_ego, a_prev=a_prev)
    curve_offset = min(curve_a_limit - 0.1, 0.0) if self.curve_speed.active else 0.0
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min,
                                     personality=personality)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    self._param_frame += 1
    if self._param_frame % 20 == 0:
      self.autospeed_enabled = self.params.get_bool("AutospeedEnabled")
      self.hold_at_red_light_enabled = self.params.get_bool("HoldAtRedLight")

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    # Moving-lead launch protection: ONLY when stopped/creeping (< 10 mph) behind a close
    # departing lead (pulling away, not a slow/stopping car ahead at a red light!).
    lead_one = sm['radarState'].leadOne
    lead_departing = (
      v_ego < 4.5
      and lead_one.present
      and lead_one.dRel < 25.0
      and lead_one.vLead > 0.5
      and lead_one.vRel > 0.2
    )
    if lead_departing and output_a_target_mpc > 0.1:
      output_a_target_e2e = max(output_a_target_e2e, output_a_target_mpc)
      output_should_stop_e2e = False

    # Hold at red lights when stopped first in line (no close lead) until driver taps gas
    self._update_red_light_hold(sm, v_ego, lead_one, output_should_stop_e2e)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    if self.autospeed_enabled:
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))
    if self.curve_speed.active:
      candidates.append((curve_a_limit, LongitudinalPlanSource.cruise, False))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    if self.red_light_hold:
      self.output_should_stop = True
      output_a_target = min(output_a_target, 0.0)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.redLightHold = bool(self.red_light_hold)

    pm.send('longitudinalPlan', plan_send)
