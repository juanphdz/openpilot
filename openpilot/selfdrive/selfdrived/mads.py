from enum import IntEnum

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import Events, ET
from openpilot.selfdrive.selfdrived.state import SOFT_DISABLE_TIME

MadsState = log.SelfdriveState.MadsState
EventName = log.OnroadEvent.EventName
GearShifter = car.CarState.GearShifter
SafetyModel = car.CarParams.SafetyModel
ButtonType = car.CarState.ButtonEvent.Type

ACTIVE_STATES = (MadsState.enabled, MadsState.softDisabling, MadsState.overriding)
ENABLED_STATES = (MadsState.paused, *ACTIVE_STATES)
IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)

PAUSE_ALLOWED_EVENTS = (
  EventName.wrongGear,
  EventName.reverseGear,
  EventName.doorOpen,
  EventName.seatbeltNotLatched,
  EventName.brakeHold,
  EventName.parkBrake,
)

PAUSE_ALLOWED_SILENT_EVENTS = (
  EventName.silentWrongGear,
  EventName.silentReverseGear,
  EventName.silentDoorOpen,
  EventName.silentSeatbeltNotLatched,
  EventName.silentBrakeHold,
  EventName.silentParkBrake,
)

# Events that affect longitudinal/ACC only and must not tear down MADS lateral
LONG_ONLY_EVENTS = (
  EventName.pcmEnable,
  EventName.pcmDisable,
  EventName.buttonEnable,
  EventName.buttonCancel,
  EventName.pedalPressed,
  EventName.wrongCruiseMode,
  EventName.preEnableStandstill,
  EventName.belowEngageSpeed,
  EventName.speedTooLow,
  EventName.cruiseDisabled,
  EventName.espActive,
  EventName.resumeBlocked,
)


class MadsBrakeMode(IntEnum):
  REMAIN_ACTIVE = 0
  PAUSE = 1
  DISENGAGE = 2


class MadsStateMachine:
  def __init__(self, selfdrive):
    self.selfdrive = selfdrive
    self.state = MadsState.disabled

  def _add_alert_type(self, alert_type: str) -> None:
    if not self.selfdrive.enabled and alert_type not in self.selfdrive.state_machine.current_alert_types:
      self.selfdrive.state_machine.current_alert_types.append(alert_type)

  def update(self, events: Events) -> tuple[bool, bool]:
    ss_sm = self.selfdrive.state_machine

    if self.state != MadsState.disabled:
      if events.contains(ET.IMMEDIATE_DISABLE):
        self.state = MadsState.disabled
        self._add_alert_type(ET.IMMEDIATE_DISABLE)

      elif events.contains(ET.USER_DISABLE):
        if events.has(EventName.silentMadsDisable):
          self.state = MadsState.paused
        else:
          self.state = MadsState.disabled
          if ET.USER_DISABLE not in ss_sm.current_alert_types:
            ss_sm.current_alert_types.append(ET.USER_DISABLE)

      else:
        if self.state == MadsState.enabled:
          if events.contains(ET.SOFT_DISABLE):
            self.state = MadsState.softDisabling
            if not self.selfdrive.enabled:
              ss_sm.soft_disable_timer = int(SOFT_DISABLE_TIME / DT_CTRL)
              self._add_alert_type(ET.SOFT_DISABLE)
          elif events.contains(ET.OVERRIDE_LATERAL):
            self.state = MadsState.overriding
            self._add_alert_type(ET.OVERRIDE_LATERAL)

        elif self.state == MadsState.softDisabling:
          if not events.contains(ET.SOFT_DISABLE):
            self.state = MadsState.enabled
          elif ss_sm.soft_disable_timer > 0:
            self._add_alert_type(ET.SOFT_DISABLE)
          else:
            self.state = MadsState.disabled

        elif self.state == MadsState.paused:
          if events.contains(ET.ENABLE):
            if events.contains(ET.NO_ENTRY):
              self._add_alert_type(ET.NO_ENTRY)
            else:
              self.state = MadsState.overriding if events.contains(ET.OVERRIDE_LATERAL) else MadsState.enabled
              self._add_alert_type(ET.ENABLE)

        elif self.state == MadsState.overriding:
          if events.contains(ET.SOFT_DISABLE):
            self.state = MadsState.softDisabling
            if not self.selfdrive.enabled:
              ss_sm.soft_disable_timer = int(SOFT_DISABLE_TIME / DT_CTRL)
              self._add_alert_type(ET.SOFT_DISABLE)
          elif not events.contains(ET.OVERRIDE_LATERAL):
            self.state = MadsState.enabled
          else:
            self._add_alert_type(ET.OVERRIDE_LATERAL)

    elif self.state == MadsState.disabled:
      if events.contains(ET.ENABLE):
        if events.contains(ET.NO_ENTRY):
          if any(events.has(e) for e in (*PAUSE_ALLOWED_EVENTS, *PAUSE_ALLOWED_SILENT_EVENTS)):
            self.state = MadsState.paused
          self._add_alert_type(ET.NO_ENTRY)
        else:
          self.state = MadsState.overriding if events.contains(ET.OVERRIDE_LATERAL) else MadsState.enabled
          if ET.ENABLE not in ss_sm.current_alert_types:
            ss_sm.current_alert_types.append(ET.ENABLE)

    enabled = self.state in ENABLED_STATES
    active = self.state in ACTIVE_STATES
    if active:
      self._add_alert_type(ET.WARNING)
    return enabled, active


class MadsController:
  """Toyota-focused Modular Assistive Driving System (independent lateral control)."""

  def __init__(self, selfdrive):
    self.selfdrive = selfdrive
    self.CP = selfdrive.CP
    self.params = selfdrive.params

    self.enabled = False
    self.active = False
    self.lateral_mismatch_counter = 0
    self.selfdrive_enabled_prev = False

    self.state_machine = MadsStateMachine(selfdrive)

    self.enabled_toggle = self.params.get_bool("MadsEnabled")
    self.main_cruise_allowed = self.params.get_bool("MadsMainCruiseAllowed")
    self.brake_mode = MadsBrakeMode(int(self.params.get("MadsBrakeMode", return_default=True)))
    self.unified_engagement = self.params.get_bool("MadsUnifiedEngagement")

  def read_params(self) -> None:
    self.main_cruise_allowed = self.params.get_bool("MadsMainCruiseAllowed")
    self.unified_engagement = self.params.get_bool("MadsUnifiedEngagement")

  def _is_non_gas_pedal_press(self, CS: car.CarState) -> bool:
    if not self.selfdrive.events.has(EventName.pedalPressed):
      return False
    gas_only = CS.gasPressed and not self.selfdrive.CS_prev.gasPressed and self.selfdrive.disengage_on_accelerator and not CS.brakePressed and not CS.regenBraking
    return not gas_only

  def _build_mads_events(self, CS: car.CarState) -> Events:
    mads_events = Events()
    for e in self.selfdrive.events.names:
      if e not in LONG_ONLY_EVENTS:
        mads_events.add(e)

    # Convert standstill / gear events into silent pauses when longitudinal is off
    if not self.selfdrive.enabled and self.enabled:
      replacements = []
      if CS.standstill:
        replacements.extend([
          (EventName.doorOpen, EventName.silentDoorOpen),
          (EventName.seatbeltNotLatched, EventName.silentSeatbeltNotLatched),
        ])
      if CS.vEgo < 2.5 or CS.gearShifter == GearShifter.reverse:
        replacements.append((EventName.wrongGear, EventName.silentWrongGear))
      replacements.extend([
        (EventName.reverseGear, EventName.silentReverseGear),
        (EventName.brakeHold, EventName.silentBrakeHold),
        (EventName.parkBrake, EventName.silentParkBrake),
      ])

      for old_ev, new_ev in replacements:
        if mads_events.has(old_ev):
          mads_events.remove(old_ev)
          mads_events.add(new_ev)
          if self.state_machine.state != MadsState.paused:
            mads_events.add(EventName.silentMadsDisable)

    non_gas_pedal = self._is_non_gas_pedal_press(CS)

    # ACC Main rising edge enables MADS when allowed
    if self.main_cruise_allowed and CS.cruiseState.available and not self.selfdrive.CS_prev.cruiseState.available:
      mads_events.add(EventName.madsEnable)

    # Unified engagement: enabling openpilot ACC also enables MADS
    if self.unified_engagement and self.selfdrive.enabled and not self.selfdrive_enabled_prev and not self.enabled:
      mads_events.add(EventName.madsEnable)

    # ACC Main falling edge always disengages MADS
    if not CS.cruiseState.available and self.selfdrive.CS_prev.cruiseState.available:
      mads_events.add(EventName.madsDisable)

    # Cancel button while longitudinal disengages notifies user they have gas/brake
    if any(be.type == ButtonType.cancel for be in CS.buttonEvents):
      if not self.selfdrive.enabled and self.selfdrive_enabled_prev and self.enabled:
        mads_events.add(EventName.manualLongitudinalRequired)

    # Brake behavior under MADS
    if self.brake_mode == MadsBrakeMode.DISENGAGE and non_gas_pedal:
      if self.enabled:
        mads_events.add(EventName.madsDisable)
      else:
        mads_events.remove(EventName.madsEnable)
    elif self.brake_mode == MadsBrakeMode.PAUSE:
      if non_gas_pedal and self.enabled and self.state_machine.state != MadsState.paused:
        mads_events.add(EventName.silentMadsDisable)

    # Auto-resume from paused once pause blockers clear
    if self.state_machine.state == MadsState.paused:
      brake_blocking = self.brake_mode == MadsBrakeMode.PAUSE and (non_gas_pedal or CS.brakePressed)
      gear_blocking = any(mads_events.has(e) for e in PAUSE_ALLOWED_SILENT_EVENTS)
      if not brake_blocking and not gear_blocking and CS.cruiseState.available:
        mads_events.add(EventName.silentMadsEnable)

    # Panda lateral controls mismatch check
    if self.lateral_mismatch_counter >= 200:
      mads_events.add(EventName.controlsMismatchLateral)

    return mads_events

  def update(self, CS: car.CarState) -> None:
    if not self.enabled_toggle or self.CP.passive or self.CP.notCar:
      self.enabled = False
      self.active = False
      self.state_machine.state = MadsState.disabled
      self.lateral_mismatch_counter = 0
      self.selfdrive_enabled_prev = self.selfdrive.enabled
      return

    # Track panda lateral mismatch only when MADS lateral is active without longitudinal
    if not self.active or self.selfdrive.enabled:
      self.lateral_mismatch_counter = 0
    elif any(not ps.controlsAllowedLateral for ps in self.selfdrive.sm['pandaStates']
             if ps.safetyModel not in IGNORED_SAFETY_MODES):
      self.lateral_mismatch_counter += 1
    else:
      self.lateral_mismatch_counter = 0

    mads_events = self._build_mads_events(CS)

    if self.selfdrive.initialized:
      self.enabled, self.active = self.state_machine.update(mads_events)

    # Propagate MADS-only alert events into selfdrive.events for AlertManager
    for ev in (EventName.madsEnable, EventName.madsDisable, EventName.manualLongitudinalRequired, EventName.controlsMismatchLateral):
      if mads_events.has(ev) and not self.selfdrive.events.has(ev):
        self.selfdrive.events.add(ev)

    self.selfdrive_enabled_prev = self.selfdrive.enabled
