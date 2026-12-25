import numpy as np

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

# Tuned for 2020 Prius Prime TSS-P EPS ceiling (~1.60 m/s^2).
# Target 1.45 m/s^2 keeps ~0.15 m/s^2 steering headroom before EPS torque saturation.
MAX_LAT_ACCEL = 1.45
MAX_CURVE_DECEL = -1.8     # m/s^2; maximum comfortable curve braking authority
MAX_DECEL_JERK = 1.2       # m/s^3; responsive onset when a curve enters lookahead
MAX_RELEASE_JERK = 0.8     # m/s^3; smooth release exiting a curve
LOOKAHEAD_TIME = 9.5       # s; nearly full 10 s modelV2 horizon (was 6.0 s)
CURVE_ENTRY_BUFFER_T = 1.5 # s; finish decelerating ~1.5 s before curve point
MIN_CURVE_SPEED = 6.0      # m/s (~13.4 mph); skip low-speed city/parking maneuvers
MIN_MODEL_SPEED = 3.0      # m/s; guard yaw_rate / v curvature calculation
MIN_CURVATURE = 1e-4       # 1/m (R < 10 km)
MAX_ROLL_ASSIST = 0.5      # m/s^2; clamp road-bank roll compensation against noise


class CurveSpeed:
  def __init__(self, dt):
    self.dt = dt
    self.a_limit = ACCEL_MAX
    self.active = False

  def reset(self):
    self.a_limit = ACCEL_MAX
    self.active = False

  def update(self, model, roll, v_ego=None, a_prev=0.0):
    if v_ego is None:
      v_ego = float(model.velocity.x[0]) if len(model.velocity.x) else 0.0

    raw_target = None
    if v_ego >= MIN_CURVE_SPEED:
      g_roll = float(np.clip(ACCELERATION_DUE_TO_GRAVITY * roll, -MAX_ROLL_ASSIST, MAX_ROLL_ASSIST))
      req_accels = []
      for t, x, v, yaw_rate in zip(model.position.t, model.position.x, model.velocity.x, model.orientationRate.z, strict=False):
        if t > LOOKAHEAD_TIME:
          break
        if v < MIN_MODEL_SPEED:
          continue
        curvature = yaw_rate / v
        abs_k = abs(curvature)
        if abs_k < MIN_CURVATURE:
          continue

        # Net allowable lateral accel accounting for road banking (positive when banking helps the turn)
        lat_avail = max(MAX_LAT_ACCEL + np.sign(curvature) * g_roll, 0.4)
        v_safe_sq = lat_avail / abs_k
        v_eval = max(v_ego, v)

        if v_eval * v_eval > v_safe_sq:
          d_eff = max(x - v_ego * CURVE_ENTRY_BUFFER_T, 5.0)
          a_req = (v_safe_sq - v_ego * v_ego) / (2.0 * d_eff)
          req_accels.append(a_req)
        elif x < v_ego * 3.0 and v_safe_sq <= (v_ego + 1.5) ** 2:
          # Near/inside the curve and close to its speed ceiling: cap acceleration so we don't speed up into the apex
          d_eff = max(x, 10.0)
          a_req = (v_safe_sq - v_ego * v_ego) / (2.0 * d_eff)
          req_accels.append(a_req)

      # Require at least 2 horizon points to reject single-point far-horizon noise spikes
      if len(req_accels) >= 2:
        req_accels.sort()
        second_worst = req_accels[1]
        if second_worst < ACCEL_MAX:
          raw_target = float(np.clip(second_worst, MAX_CURVE_DECEL, ACCEL_MAX))

    if raw_target is not None:
      if not self.active:
        # Anchor ramp start to current accel (avoid wasting >1 s ramping down from ACCEL_MAX)
        self.a_limit = min(self.a_limit, max(float(a_prev), raw_target))
      self.active = True
      self.a_limit = float(np.clip(
        raw_target,
        self.a_limit - MAX_DECEL_JERK * self.dt,
        self.a_limit + MAX_RELEASE_JERK * self.dt,
      ))
    else:
      if self.active:
        self.a_limit = min(ACCEL_MAX, self.a_limit + MAX_RELEASE_JERK * self.dt)
        if self.a_limit >= ACCEL_MAX - 1e-3:
          self.active = False
      else:
        self.a_limit = ACCEL_MAX

    return self.a_limit
