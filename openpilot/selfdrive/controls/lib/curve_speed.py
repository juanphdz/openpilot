import numpy as np

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

# Speed-aware lateral accel target:
# - Flat lower-speed roads / ramps (<= 34 mph): 1.85 m/s^2
# - Banked freeways (>= 67 mph): 2.20 m/s^2 (takes normal 70-75 mph freeway sweeps at speed,
#   while still slowing early for tight interchanges and off-ramps)
MAX_LAT_ACCEL_BP = [15.0, 30.0]
MAX_LAT_ACCEL_VALS = [1.85, 2.20]
MAX_CURVE_DECEL = -1.8      # m/s^2; maximum comfortable curve braking authority
MAX_DECEL_JERK = 1.2        # m/s^3; responsive onset when a sharp curve enters lookahead
MAX_RELEASE_JERK = 1.0      # m/s^3; clean release exiting a curve
LOOKAHEAD_TIME = 8.0        # s; earlier than stock 6.0 s while avoiding noisy 9-10 s tail
CURVE_ENTRY_BUFFER_T = 1.2  # s; finish decelerating ~1.2 s before curve point
MIN_CURVE_SPEED = 8.0       # m/s (~18 mph); skip low-speed city/parking maneuvers
MIN_MODEL_SPEED = 3.0       # m/s; guard yaw_rate / v curvature calculation
MIN_CURVATURE = 2e-4        # 1/m (R < 5 km)
MAX_ROLL_ASSIST = 0.5       # m/s^2; clamp road-bank roll compensation against noise
MIN_HORIZON_POINTS = 3      # require 3 horizon samples to reject far-horizon blips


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
      max_lat_accel = float(np.interp(v_ego, MAX_LAT_ACCEL_BP, MAX_LAT_ACCEL_VALS))
      g_roll = float(np.clip(ACCELERATION_DUE_TO_GRAVITY * roll, -MAX_ROLL_ASSIST, MAX_ROLL_ASSIST))
      req_accels = []
      v_ego_sq = v_ego * v_ego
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
        lat_avail = max(max_lat_accel + np.sign(curvature) * g_roll, 0.5)
        v_safe_sq = lat_avail / abs_k

        if v_ego_sq > v_safe_sq:
          d_eff = max(x - v_ego * CURVE_ENTRY_BUFFER_T, 5.0)
          a_req = (v_safe_sq - v_ego_sq) / (2.0 * d_eff)
          req_accels.append(a_req)

      # Require multiple horizon points to reject far-horizon curvature blips
      if len(req_accels) >= MIN_HORIZON_POINTS:
        req_accels.sort()
        robust_target = req_accels[MIN_HORIZON_POINTS - 1]
        if robust_target < ACCEL_MAX:
          raw_target = float(np.clip(robust_target, MAX_CURVE_DECEL, ACCEL_MAX))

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
