from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5
TURN_LAUNCH_REPULSE_STOP_TIME = 2.0  # s stopped with blinker before refreshing turn desire pulse on launch
TURN_STANDSTILL_SPEED = 0.3          # m/s

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none
    self.params = Params()
    self.lane_turn_desire = self.params.get_bool("LaneTurnDesire")
    self._param_frame = 0
    self._turn_stopped_time = 0.0
    self._turn_confirmed = False
    self._turn_direction = log.Desire.none
    self._prev_turn_nudge = False

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # only count steering presses that start after engaging
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif torque_applied and not blindspot_detected:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active

    self._param_frame += 1
    if self._param_frame % 50 == 0:
      self.lane_turn_desire = self.params.get_bool("LaneTurnDesire")

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      self._turn_stopped_time = 0.0
      self._turn_confirmed = False
      self._turn_direction = log.Desire.none
      self._prev_turn_nudge = False
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
    elif self.lane_turn_desire and one_blinker and below_lane_change_speed:
      turn_desire = log.Desire.none
      if carstate.leftBlinker and not carstate.leftBlindspot:
        turn_desire = log.Desire.turnLeft
      elif carstate.rightBlinker and not carstate.rightBlindspot:
        turn_desire = log.Desire.turnRight

      if turn_desire != self._turn_direction:
        self._turn_confirmed = False
        self._turn_stopped_time = 0.0
        self._turn_direction = turn_desire

      # Hybrid trigger:
      # - From a full stop (v_ego <= 0.3 m/s): auto-arms turn desire (and re-pulses on launch if stopped >= 2 s)
      # - While rolling (0.3 m/s .. 20 mph): requires a gentle steering nudge in the blinker direction
      #   so long left/right turn lanes don't dive early into driveways or gaps.
      # - A fresh nudge while already armed re-pulses the rising edge in modeld right when the driver wants it.
      turn_nudge = bool(
        carstate.steeringPressed
        and (
          (turn_desire == log.Desire.turnLeft and carstate.steeringTorque > 0)
          or (turn_desire == log.Desire.turnRight and carstate.steeringTorque < 0)
        )
      )
      nudge_rising = turn_nudge and not self._prev_turn_nudge
      self._prev_turn_nudge = turn_nudge

      if turn_desire != log.Desire.none:
        if v_ego <= TURN_STANDSTILL_SPEED:
          self._turn_stopped_time += DT_MDL
          self._turn_confirmed = True
          self.desire = turn_desire
        else:
          was_confirmed = self._turn_confirmed
          if nudge_rising:
            self._turn_confirmed = True

          if self._turn_confirmed:
            if self._turn_stopped_time >= TURN_LAUNCH_REPULSE_STOP_TIME or (was_confirmed and nudge_rising):
              # 1-frame drop to none so modeld receives a fresh rising-edge pulse on the next frame
              self._turn_stopped_time = 0.0
              self.desire = log.Desire.none
            else:
              self._turn_stopped_time = 0.0
              self.desire = turn_desire
      else:
        self._turn_stopped_time = 0.0
        self._turn_confirmed = False
        self._prev_turn_nudge = False
    else:
      self._turn_stopped_time = 0.0
      self._turn_confirmed = False
      self._turn_direction = log.Desire.none
      self._prev_turn_nudge = False
