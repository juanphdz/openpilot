# Custom `openpilot` (v1.0.1) — 2020 Toyota Prius Prime (TSS-P + SmartDSU + MADS)

Custom fork of `commaai/openpilot` v1.0.1 (`jphxprius` branch across `openpilot`, `opendbc`, and `panda`) tailored for a **2020 Toyota Prius Prime (TSS-P + SmartDSU)** on a **comma 3X (`tizi`)**.

## Summary of Features

### 1. Toyota-Focused MADS (Panda-Enforced, `SafetyCopy`-Safe)
- **Panda & `opendbc` Safety (`juanphdz/opendbc`, `juanphdz/panda`)**:
  - `PCM_CRUISE_2` (`0x1D3`, `MAIN_ON`) RX check & parsing in `opendbc/safety/modes/toyota.h`.
  - MADS lateral gating (`controls_allowed_lateral`) integrated directly inside `SafetyState` / `SafetySetup` (`SafetyCopy safety_a` / `safety_b`) so upstream dual-copy redundancy and MPU protection remain 100% intact.
  - USB heartbeat (`0xf3` `param2`) carries `heartbeat_engaged_mads` (3-tick timeout safety cutoff).
  - `HEALTH_FLAG_CONTROLS_ALLOWED_LATERAL` (`1 << 10`) reported in `health_t.flags_pkt` -> `PandaState.controlsAllowedLateral` (using upstream's reserved capnp slot `@38`).
- **`selfdrived`, `controlsd`, Driver Monitoring, UI (`juanphdz/openpilot`)**:
  - `openpilot/selfdrive/selfdrived/mads.py`: ACC Main engage/disengage, Unified Engagement Mode, 3 brake behaviors (`Remain`, `Pause`, `Disengage`), silent pause on standstill gear/door/brakeHold, and 2s panda lateral mismatch check.
  - `controlsd.py`: Decouples `CC.latActive` (`madsActive`) from `CC.longActive` (`CC.enabled`).
  - Driver monitoring (`monitoring/policy.py`) and `soundd.py` stay active whenever MADS is steering.
  - Raylib UI (`toggles.py`, `augmented_road_view.py`): MADS settings toggles + teal lateral-only border color.

### 2. 2020 Prius Prime (TSS-P + SmartDSU) & Stutter-Free 1.0.1 Tuning
- **SmartDSU (`0x2FF`) + `STOP_AND_GO_HACK`** restored in `opendbc/car/toyota/interface.py`, `carstate.py`, and `carcontroller.py`.
- **Hardware limits & stop/start**: `RAISED_ACCEL_LIMIT` (`2.0 m/s²`), `stopAccel=-1.2`, `longitudinalActuatorDelay=0.05`, `ACCEL_WINDUP_LIMIT=6.0`, `permit_braking` `0.10 / 0.15`.
- **Stutter-free 1.0.1 Longitudinal (`longitudinal_planner.py`)**:
  - Uses openpilot 1.0.1's native gated `AccelBoost` (no unconditional `E2E_SPEED_BIAS` pulsing on highway).
  - Moving-lead launch protection overrides `output_should_stop_e2e` when radar detects a departing lead (`vLead > 0.5` or `vRel > 0.2`) and MPC requests launch (`> 0.1 m/s²`).
  - Live `AutospeedEnabled` toggle in Settings (fallback to pure radar ACC anytime).
- **MPC, Radar, Lateral**: `STOP_DISTANCE=5.0`, smoothed `jerk_factor` (`1.2/0.9/0.9`) & `T_FOLLOW` (`1.75/1.45/1.45`), `radard.py` `abs(yRel) < 0.7` + fast `lead_prob < 0.2` drop, `latcontrol_torque.py` `KP_INTERP` 15 m/s `2.0 -> 1.4`.

---

## Pushing Your 3 Forks & Installing on Comma 3X

1. Fork these 3 repositories under `juanphdz` on GitHub:
   - `https://github.com/commaai/openpilot` -> `juanphdz/openpilot`
   - `https://github.com/commaai/opendbc` -> `juanphdz/opendbc`
   - `https://github.com/commaai/panda` -> `juanphdz/panda`
2. Push all 3 `jphxprius` branches (order matters: submodules first, then `openpilot`!):
   ```bash
   cd /Users/juanpablo_o/Workspace/openpilot/opendbc_repo && git push -u origin jphxprius
   cd /Users/juanpablo_o/Workspace/openpilot/panda && git push -u origin jphxprius
   cd /Users/juanpablo_o/Workspace/openpilot && git push -u origin jphxprius
   ```
3. On the comma 3X, install custom software URL:
   `https://installer.comma.ai/juanphdz/jphxprius` (or clone/checkout `jphxprius` via SSH and run `scons -j$(nproc)`).
4. First boot compiles openpilot + custom panda firmware (~10–15 min) and `pandad.py` flashes the internal panda automatically.

## First-Drive Safety Checklist
1. **Stationary Driveway Check**: Confirm `CarParams` fingerprints `TOYOTA_PRIUS` with `SMART_DSU` (`openpilotLongitudinalControl = True`) and zero `SAFETY_REDUNDANCY`, `controlsMismatch`, or EPS faults.
2. **MADS Gating Check**: Toggle ACC Main ON/OFF while parked -> confirm teal onroad border appears/clears cleanly and `PandaState.controlsAllowedLateral` matches.
3. **Neighborhood Test**: Test MADS lateral steering without ACC, test brake behavior (`Remain` / `Pause` / `Disengage`), test green-light launch behind a lead car, then progress to highway.
