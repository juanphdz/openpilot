import numpy as np
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL

PLAN_GATE = [-0.5, 1.0]  # m/s the plan runs ahead of holding the current speed: no boost at 0.5 behind, full boost at 1 ahead
# Clear-road cruise recovery gate: prevents E2E from stalling below set speed on open highway
# (e.g. stuck at 60 mph after a slower lead moves away when max speed is 75 mph).
# Drops immediately to 0 whenever the model plans to slow down, is braking, or a curve is ahead.
CLEAR_ROAD_PLAN_GATE = [-0.35, 0.0]
CLEAR_ROAD_BRAKE_GATE = [-0.10, -0.01]
CLEAR_ROAD_MIN_SPEED = 15.0  # m/s (~34 mph); highway/fast-arterial cruise recovery only
CLEAR_ROAD_LEAD_DIST = 60.0  # m; don't push gas while approaching a detected lead car


def get_accel_boost(personality=log.LongitudinalPersonality.standard):
  # (bias [m/s^2], gain [fraction], clear_road_floor [m/s^2])
  # Aggressive uses previous Standard settings; Standard is dialed back;
  # Relaxed has zero punch boost but gently recovers toward set speed on clear roads.
  if personality == log.LongitudinalPersonality.relaxed:
    return 0.0, 0.0, 0.35
  elif personality == log.LongitudinalPersonality.standard:
    return 0.08, 0.04, 0.40
  elif personality == log.LongitudinalPersonality.aggressive:
    return 0.15, 0.10, 0.50
  else:
    raise NotImplementedError("Longitudinal personality not supported")


class AccelBoost:
  def __init__(self, dt=DT_MDL):
    self.plan_ahead_filter = FirstOrderFilter(0.0, 0.3, dt, initialized=False)  # smooths 1-3 frame blips in the plan
    self.bias_filter = FirstOrderFilter(0.0, 1.0, dt)  # the bias drops at once when the plan slows and comes back over ~1 s
    self.floor_filter = FirstOrderFilter(0.0, 1.0, dt)  # smooth ramp for clear-road cruise recovery, instant drop on slowdown

  def reset(self):
    self.plan_ahead_filter.initialized = False
    self.bias_filter.x = 0.0
    self.floor_filter.x = 0.0

  def update(self, sm, output_a_target_e2e, curve_offset):
    bias, gain, clear_road_floor = get_accel_boost(sm['selfdriveState'].personality)
    pos = sm['modelV2'].position
    v_ego = sm['carState'].vEgo
    # m/s the plan's average speed over the next 10 s (distance / time) runs ahead of the current speed
    plan_ahead = pos.x[-1] / pos.t[-1] - max(v_ego, 1.0) if len(pos.x) else PLAN_GATE[0]
    self.plan_ahead_filter.update(plan_ahead)
    curve_clear = curve_offset == 0.0
    gate = np.interp(self.plan_ahead_filter.x, PLAN_GATE, [0.0, 1.0]) if curve_clear else 0.0  # clear road ahead, none while slowing for a curve
    self.bias_filter.x = min(self.bias_filter.x, bias * gate)  # drop at once when a slowdown shows up in the plan
    self.bias_filter.update(bias * gate)  # come back slowly once it clears

    gas_boost = gate * gain * max(output_a_target_e2e, 0.0)  # boost gas only while the road ahead is clear, braking is left to the model
    boosted = output_a_target_e2e + gas_boost + self.bias_filter.x

    # Gentle open-road cruise recovery floor so neutral E2E cruising (~0 m/s^2) never traps
    # the car below set speed (especially in Relaxed mode after a slower lead moves away).
    # Disabled whenever a closing/close lead is ahead or the 10 s velocity plan slows down
    # (e.g. approaching a red light or stopped traffic queue).
    vel = sm['modelV2'].velocity.x
    plan_slowing_ahead = len(vel) > 0 and min(vel) < v_ego - 0.5
    lead_one = sm['radarState'].leadOne
    closing_or_close_lead = bool(
      lead_one.present
      and (lead_one.dRel < CLEAR_ROAD_LEAD_DIST or lead_one.vRel < -1.0)
    )
    if (
      curve_clear
      and v_ego >= CLEAR_ROAD_MIN_SPEED
      and not sm['modelV2'].action.shouldStop
      and not plan_slowing_ahead
      and not closing_or_close_lead
    ):
      clear_gate = np.interp(self.plan_ahead_filter.x, CLEAR_ROAD_PLAN_GATE, [0.0, 1.0])
      brake_gate = np.interp(output_a_target_e2e, CLEAR_ROAD_BRAKE_GATE, [0.0, 1.0])
      floor_target = clear_road_floor * clear_gate * brake_gate
    else:
      floor_target = 0.0
    self.floor_filter.x = min(self.floor_filter.x, floor_target)
    self.floor_filter.update(floor_target)

    if self.floor_filter.x > 0.0:
      boosted = max(boosted, self.floor_filter.x)
    return float(boosted)
