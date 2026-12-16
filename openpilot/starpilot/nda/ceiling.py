"""Plannerd integration helpers for converting NdaState into a qualified CruiseCeiling."""

import math
from dataclasses import replace

from openpilot.starpilot.longitudinal.cruise_ceiling import CruiseCeiling
from openpilot.starpilot.speed_limits import acceptance as acc

try:
  from opendbc.car.structs import car
  LongCtrlState = car.CarControl.Actuators.LongControlState
except ImportError:
  class LongCtrlState:  # type: ignore[no-redef]
    off = "off"
    pid = "pid"
    stopping = "stopping"
    starting = "starting"


NDA_MAX_AGE_NS = 2_000_000_000  # 2.0s freshness guard alongside sm.alive['ndaState']
DEFAULT_SERVICE_FREQS = {
  "carState": 100.0,
  "controlsState": 100.0,
  "selfdriveState": 100.0,
  "carControl": 100.0,
  "ndaState": 20.0,
}


def _service_fresh(sm, service: str, now_ns: int, *, frequency: float | None = None) -> bool:
  timestamp = int(sm.logMonoTime.get(service, 0))
  freq = frequency if frequency is not None else DEFAULT_SERVICE_FREQS.get(service, 0.0)
  max_age_ns = int(10e9 / freq) if freq > 0 else 0
  return (bool(sm.valid.get(service, False)) and bool(sm.alive.get(service, False)) and
          0 < timestamp <= now_ns and now_ns - timestamp <= max_age_ns)


def _build_authority_from_flags(CP, sm, host_long: bool, lateral: bool, *, long_enabled: bool) -> acc.Authority:
  """Mirror starpilot/speed_limits/runtime.py:_authority (lines 66-76)."""
  car_state = sm["carState"]
  stock = not bool(CP.openpilotLongitudinalControl) and bool(car_state.cruiseState.enabled)
  if bool(CP.openpilotLongitudinalControl) and (host_long or long_enabled):
    return acc.Authority(acc.Mode.COMBINED if lateral else acc.Mode.LONGITUDINAL_ONLY,
                         acc.LongitudinalOwner.SYSTEM, lateral, host_long, False, False)
  if stock:
    return acc.Authority(acc.Mode.LATERAL_ONLY if lateral else acc.Mode.OFF,
                         acc.LongitudinalOwner.STOCK, lateral, False, True, False)
  return acc.Authority(acc.Mode.LATERAL_ONLY if lateral else acc.Mode.OFF,
                       acc.LongitudinalOwner.NONE, lateral, False, False, not lateral)


def build_nda_authority(CP, sm, now_ns: int) -> acc.Authority:
  """Construct per-frame Authority from live vehicle state following SLC runtime.py."""
  car_fresh = _service_fresh(sm, "carState", now_ns) and not bool(sm["carState"].canTimeout)
  controls_fresh = _service_fresh(sm, "controlsState", now_ns)
  selfdrive_fresh = _service_fresh(sm, "selfdriveState", now_ns)
  car_control_fresh = _service_fresh(sm, "carControl", now_ns)

  car_state = sm["carState"]
  controls = sm["controlsState"]
  selfdrive = sm["selfdriveState"]
  car_control = sm["carControl"]

  long_active = controls.longControlState != LongCtrlState.off if controls_fresh else False
  host_long = bool(CP.openpilotLongitudinalControl and long_active and car_control_fresh and
                   car_control.longActive and selfdrive.enabled and car_fresh and selfdrive_fresh)
  long_enabled = bool(car_fresh and controls_fresh and selfdrive_fresh and car_control_fresh and
                      selfdrive.enabled and car_control.enabled)
  lateral = bool(car_control_fresh and car_control.latActive and selfdrive_fresh)

  authority = _build_authority_from_flags(CP, sm, host_long, lateral, long_enabled=long_enabled)
  if authority.owner is acc.LongitudinalOwner.SYSTEM:
    authority = replace(
      authority,
      accelerator_override=bool(CP.openpilotLongitudinalControl and long_enabled and car_state.gasPressed),
    )
  return authority


def nda_cruise_ceiling(CP, sm, now_ns: int) -> CruiseCeiling | None:
  """Return a CruiseCeiling from ndaState when fresh, live, non-dry-run, and OP-long active."""
  if "ndaState" not in sm.alive:
    return None
  if not bool(sm.alive["ndaState"]) or not bool(sm.valid["ndaState"]):
    return None

  nda_ts = int(sm.logMonoTime.get("ndaState", 0))
  if nda_ts <= 0 or nda_ts > now_ns or (now_ns - nda_ts) > NDA_MAX_AGE_NS:
    return None

  nda = sm["ndaState"]
  if bool(nda.dryRun):
    return None

  ceiling_mps = float(nda.ceilingMps)
  if not math.isfinite(ceiling_mps) or ceiling_mps <= 0.0:
    return None

  authority = build_nda_authority(CP, sm, now_ns)
  if not acc.authority_is_valid(authority):
    return None
  if authority.owner is not acc.LongitudinalOwner.SYSTEM or not authority.can_control:
    return None

  return CruiseCeiling(speed_mps=ceiling_mps, authority=authority)


def combine_cruise_ceilings(slc_ceiling: CruiseCeiling | None,
                            nda_ceiling: CruiseCeiling | None) -> CruiseCeiling | None:
  """Return the stricter (lower speed_mps) ceiling between SLC and NDA."""
  if slc_ceiling is None:
    return nda_ceiling
  if nda_ceiling is None:
    return slc_ceiling
  return nda_ceiling if nda_ceiling.speed_mps < slc_ceiling.speed_mps else slc_ceiling
