from enum import IntEnum

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL

EventName = log.OnroadEvent.EventName
GearShifter = car.CarState.GearShifter

FORWARD_GEARS = (GearShifter.drive, GearShifter.sport, GearShifter.low)

STOPPED_SPEED_THRESHOLD = 0.15    # m/s
MIN_STOPPED_TIME = 2.0            # s stopped before arming chimes
CLOSE_LEAD_BLOCK_DIST = 15.0      # m; lead closer than this is handled by Lead Depart, not Green Light

# Green Light Chime thresholds
GREEN_LIGHT_ARM_MAX_X = 20.0      # m; model trajectory short enough to confirm a stop/red light
GREEN_LIGHT_GO_MIN_X = 30.0       # m; model trajectory extends past intersection on green
GREEN_LIGHT_TRIGGER_TIME = 0.35   # s continuous green signal before chiming

# Lead Vehicle Departing Chime thresholds
LEAD_ARM_MAX_DIST = 10.0          # m; close stopped lead directly ahead
LEAD_ARM_MAX_SPEED = 1.0          # m/s; lead must be stopped/crawling to arm
LEAD_ARM_TIME = 1.0               # s continuous stopped lead before arming
LEAD_DEPART_DIST_DELTA = 1.2      # m lead pulls away from closest stopped distance
LEAD_DEPART_MIN_SPEED = 0.5       # m/s lead speed confirming departure
LEAD_DEPART_TRIGGER_TIME = 0.30   # s continuous departure before chiming


class AlertState(IntEnum):
  INACTIVE = 0
  ARMED = 1
  CONSUMED = 2


class StandstillAlerts:
  """Chimes when a red light turns green or a stopped lead vehicle pulls away."""

  def __init__(self, params, dt: float = DT_CTRL):
    self.params = params
    self.dt = dt
    self._frame = 0

    self.green_light_enabled = self.params.get_bool("GreenLightAlert")
    self.lead_depart_enabled = self.params.get_bool("LeadDepartAlert")

    self.stopped_time = 0.0
    self.green_state = AlertState.INACTIVE
    self.green_trigger_time = 0.0

    self.lead_state = AlertState.INACTIVE
    self.lead_arm_time = 0.0
    self.lead_trigger_time = 0.0
    self.min_lead_dist = -1.0
    self.lead_seen_moving = False

  def _refresh_params(self) -> None:
    if self._frame % max(1, round(1.0 / self.dt)) == 0:
      self.green_light_enabled = self.params.get_bool("GreenLightAlert")
      self.lead_depart_enabled = self.params.get_bool("LeadDepartAlert")

  def _reset_green(self) -> None:
    self.green_state = AlertState.INACTIVE
    self.green_trigger_time = 0.0

  def _reset_lead(self) -> None:
    self.lead_state = AlertState.INACTIVE
    self.lead_arm_time = 0.0
    self.lead_trigger_time = 0.0
    self.min_lead_dist = -1.0
    self.lead_seen_moving = False

  def update(self, CS, model_v2, radar_state, enabled: bool, red_light_hold: bool) -> list[int]:
    self._refresh_params()
    self._frame += 1

    in_forward_gear = CS.gearShifter in FORWARD_GEARS
    stopped = bool(CS.standstill or abs(CS.vEgo) < STOPPED_SPEED_THRESHOLD)

    if in_forward_gear and stopped and not CS.gasPressed:
      self.stopped_time += self.dt
    else:
      self.stopped_time = 0.0
      self._reset_green()
      self._reset_lead()
      return []

    if self.stopped_time < MIN_STOPPED_TIME:
      return []

    triggered_events: list[int] = []
    lead_one = radar_state.leadOne
    has_close_lead = bool(lead_one.present and lead_one.dRel < CLOSE_LEAD_BLOCK_DIST)

    # --- 1. Green Light Chime ---
    # Runs when driver is stopped manually (disengaged / MADS-only) OR when HoldAtRedLight is holding the car.
    green_allowed = self.green_light_enabled and (not enabled or red_light_hold) and not has_close_lead
    pos_x = model_v2.position.x
    model_max_x = float(pos_x[-1]) if len(pos_x) else 0.0
    model_should_stop = bool(model_v2.action.shouldStop)

    if not green_allowed:
      self._reset_green()
    elif self.green_state == AlertState.INACTIVE:
      if red_light_hold or model_should_stop or model_max_x < GREEN_LIGHT_ARM_MAX_X:
        self.green_state = AlertState.ARMED
        self.green_trigger_time = 0.0
    elif self.green_state == AlertState.ARMED:
      if not model_should_stop and model_max_x > GREEN_LIGHT_GO_MIN_X:
        self.green_trigger_time += self.dt
        if self.green_trigger_time >= GREEN_LIGHT_TRIGGER_TIME:
          self.green_state = AlertState.CONSUMED
          triggered_events.append(EventName.greenLightAlert)
      else:
        self.green_trigger_time = 0.0

    # --- 2. Lead Vehicle Departing Chime ---
    # Runs when openpilot longitudinal is NOT enabled (disengaged or MADS-only).
    lead_allowed = self.lead_depart_enabled and not enabled
    if not lead_allowed:
      self._reset_lead()
    elif self.lead_state == AlertState.INACTIVE:
      if lead_one.present and lead_one.dRel < LEAD_ARM_MAX_DIST and lead_one.vLead < LEAD_ARM_MAX_SPEED:
        self.lead_arm_time += self.dt
        if self.lead_arm_time >= LEAD_ARM_TIME:
          self.lead_state = AlertState.ARMED
          self.min_lead_dist = float(lead_one.dRel)
          self.lead_trigger_time = 0.0
          self.lead_seen_moving = False
      else:
        self.lead_arm_time = 0.0
    elif self.lead_state == AlertState.ARMED:
      if lead_one.present:
        d_rel = float(lead_one.dRel)
        if self.min_lead_dist < 0.0 or d_rel < self.min_lead_dist:
          self.min_lead_dist = d_rel
        if lead_one.vLead > LEAD_DEPART_MIN_SPEED:
          self.lead_seen_moving = True

        departing = (d_rel - self.min_lead_dist > LEAD_DEPART_DIST_DELTA) and (lead_one.vLead > LEAD_DEPART_MIN_SPEED)
        if departing:
          self.lead_trigger_time += self.dt
          if self.lead_trigger_time >= LEAD_DEPART_TRIGGER_TIME:
            self.lead_state = AlertState.CONSUMED
            triggered_events.append(EventName.leadDepartAlert)
        else:
          self.lead_trigger_time = 0.0
      elif self.lead_seen_moving:
        # Lead departed and left radar FOV after moving away
        self.lead_state = AlertState.CONSUMED
        triggered_events.append(EventName.leadDepartAlert)
      else:
        # Lead vanished without ever moving (e.g. radar glitch) -> disarm cleanly
        self._reset_lead()

    return triggered_events
