#!/usr/bin/env python3
"""Unit tests for MADS cereal schema, MadsStateMachine, and MadsController."""
import os
from pathlib import Path
from types import SimpleNamespace
import unittest

import capnp

REPO_ROOT = Path(__file__).resolve().parents[4]


def _load_log_schema():
  capnp.remove_import_hook()
  return capnp.load(
    str(REPO_ROOT / "openpilot/cereal/log.capnp"),
    imports=[str(REPO_ROOT / "opendbc_repo/opendbc/car")],
  )


class TestCerealAndMadsLogic(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.log = _load_log_schema()

  def test_log_capnp_mads_fields(self):
    ps = self.log.PandaState.new_message()
    ps.controlsAllowedLateral = True
    self.assertTrue(ps.controlsAllowedLateral)

    ss = self.log.SelfdriveState.new_message()
    ss.madsEnabled = True
    ss.madsActive = True
    ss.madsState = self.log.SelfdriveState.MadsState.paused
    self.assertTrue(ss.madsEnabled)
    self.assertTrue(ss.madsActive)
    self.assertEqual(ss.madsState, self.log.SelfdriveState.MadsState.paused)

    for ev_name in (
      "madsEnable",
      "madsDisable",
      "silentMadsEnable",
      "silentMadsDisable",
      "manualLongitudinalRequired",
      "controlsMismatchLateral",
      "silentWrongGear",
      "silentReverseGear",
      "silentDoorOpen",
      "silentSeatbeltNotLatched",
      "silentBrakeHold",
      "silentParkBrake",
      "turningLeft",
      "turningRight",
    ):
      self.assertIn(ev_name, self.log.OnroadEvent.EventName.schema.enumerants)

    md = self.log.ModelDataV2.new_message()
    md.meta.desire = self.log.Desire.turnLeft
    self.assertEqual(md.meta.desire, self.log.Desire.turnLeft)

  def test_mads_controller_transitions(self):
    # Stub Cython-only IPC/hardware modules not built on macOS so we can test the real
    # events.py, state.py, and mads.py modules end-to-end.
    import sys
    from unittest.mock import MagicMock
    for mod_name in ("openpilot.cereal.messaging", "openpilot.common.params"):
      if mod_name not in sys.modules:
        sys.modules[mod_name] = MagicMock()

    from opendbc.car.structs import car
    from openpilot.selfdrive.selfdrived.events import Events
    from openpilot.selfdrive.selfdrived.mads import MadsBrakeMode, MadsController, MadsState
    from openpilot.selfdrive.selfdrived.state import StateMachine

    EventName = self.log.OnroadEvent.EventName

    class FakeParams:
      def __init__(self, values):
        self._v = dict(values)

      def get_bool(self, k):
        return bool(self._v.get(k, False))

      def get(self, k, return_default=False):
        return self._v.get(k, 0)

    def make_cs(main_on=False, brake=False, standstill=False, v_ego=10.0, gear=car.CarState.GearShifter.drive):
      cs = car.CarState.new_message()
      cs.cruiseState.available = main_on
      cs.brakePressed = brake
      cs.standstill = standstill
      cs.vEgo = v_ego
      cs.gearShifter = gear
      return cs

    def make_sd(brake_mode=MadsBrakeMode.REMAIN_ACTIVE, mads_enabled=True, controls_allowed_lat=True):
      ps = self.log.PandaState.new_message()
      ps.safetyModel = car.CarParams.SafetyModel.toyota
      ps.controlsAllowedLateral = controls_allowed_lat
      sd = SimpleNamespace(
        CP=SimpleNamespace(passive=False, notCar=False),
        params=FakeParams({
          "MadsEnabled": mads_enabled,
          "MadsMainCruiseAllowed": True,
          "MadsBrakeMode": int(brake_mode),
          "MadsUnifiedEngagement": True,
        }),
        events=Events(),
        state_machine=StateMachine(),
        sm={"pandaStates": [ps]},
        enabled=False,
        initialized=True,
        disengage_on_accelerator=False,
        CS_prev=make_cs(main_on=False),
      )
      return sd, ps

    # 1. ACC Main ON -> enables MADS; brake in REMAIN_ACTIVE keeps MADS active; ACC Main OFF -> disables
    sd, _ = make_sd(MadsBrakeMode.REMAIN_ACTIVE)
    mads = MadsController(sd)
    cs = make_cs(main_on=True)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertTrue(mads.enabled)
    self.assertTrue(mads.active)
    self.assertEqual(mads.state_machine.state, MadsState.enabled)

    sd.events.clear()
    sd.events.add(EventName.pedalPressed)
    cs = make_cs(main_on=True, brake=True)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertTrue(mads.enabled)
    self.assertTrue(mads.active)

    sd.events.clear()
    cs = make_cs(main_on=False)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertFalse(mads.enabled)
    self.assertFalse(mads.active)

    # 2. Brake PAUSE pauses on brake and auto-resumes on release
    sd, _ = make_sd(MadsBrakeMode.PAUSE)
    mads = MadsController(sd)
    cs = make_cs(main_on=True)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertTrue(mads.active)

    sd.events.clear()
    sd.events.add(EventName.pedalPressed)
    cs = make_cs(main_on=True, brake=True)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertTrue(mads.enabled)
    self.assertFalse(mads.active)
    self.assertEqual(mads.state_machine.state, MadsState.paused)

    sd.events.clear()
    cs = make_cs(main_on=True, brake=False)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertTrue(mads.enabled)
    self.assertTrue(mads.active)
    self.assertEqual(mads.state_machine.state, MadsState.enabled)

    # 3. Brake DISENGAGE disables MADS and does NOT auto-resume on release
    sd, _ = make_sd(MadsBrakeMode.DISENGAGE)
    mads = MadsController(sd)
    cs = make_cs(main_on=True)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertTrue(mads.active)

    sd.events.clear()
    sd.events.add(EventName.pedalPressed)
    cs = make_cs(main_on=True, brake=True)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertFalse(mads.enabled)
    self.assertFalse(mads.active)

    sd.events.clear()
    cs = make_cs(main_on=True, brake=False)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertFalse(mads.enabled)
    self.assertFalse(mads.active)

    # 4. Panda lateral mismatch triggers immediate disable after 200 frames
    sd, ps = make_sd(MadsBrakeMode.REMAIN_ACTIVE, controls_allowed_lat=True)
    mads = MadsController(sd)
    cs = make_cs(main_on=True)
    mads.update(cs)
    sd.CS_prev = cs
    self.assertTrue(mads.active)

    ps.controlsAllowedLateral = False
    for _ in range(199):
      sd.events.clear()
      mads.update(cs)
    self.assertTrue(mads.active)
    sd.events.clear()
    mads.update(cs)
    self.assertFalse(mads.enabled)
    self.assertFalse(mads.active)

  def test_lane_turn_desire(self):
    import sys
    from unittest.mock import MagicMock
    for mod_name in ("openpilot.cereal.messaging", "openpilot.common.params"):
      if mod_name not in sys.modules:
        sys.modules[mod_name] = MagicMock()
    sys.modules["openpilot.common.params"].Params.return_value.get_bool.return_value = True

    from opendbc.car.structs import car
    from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

    dh = DesireHelper()
    cs = car.CarState.new_message()
    cs.vEgo = 5.0  # ~11 mph (< 20 mph)
    cs.leftBlinker = True
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, self.log.Desire.turnLeft)

    cs.leftBlinker = False
    cs.rightBlinker = True
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, self.log.Desire.turnRight)

    # Above 20 mph, turn desire must not trigger without lane change steering nudge
    cs.vEgo = 15.0
    dh.update(cs, lateral_active=True, lane_change_prob=0.0)
    self.assertEqual(dh.desire, self.log.Desire.none)


if __name__ == "__main__":
  unittest.main()
