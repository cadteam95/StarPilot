"""Pure-Python SDI parser, distance integrator, dual-slot state machine, and deceleration profile."""

from dataclasses import dataclass
import math
from typing import Any


CAMERA_SDI_TYPES = frozenset({0, 1, 2, 3, 4, 8})
BLOCK_ACTIVE_TYPES = frozenset({2, 3})
BUMP_SDI_TYPE = 22

SDI_PACKET_KEYS = frozenset({
  "nRoadLimitSpeed",
  "nSdiType",
  "nSdiSpeedLimit",
  "nSdiDist",
  "nSdiBlockType",
  "nSdiBlockSpeed",
  "nSdiBlockDist",
  "nSdiPlusType",
  "nSdiPlusSpeedLimit",
  "nSdiPlusDist",
})

CAM_DIST_MAX_M = 5000.0
SECTION_DIST_MAX_M = 50000.0
BUMP_DIST_MAX_M = 1000.0
SPEED_LIMIT_MAX_KPH = 200.0
PROFILE_MAX_SPEED_KPH = 250.0

NEAR_CLEAR_HOLD_DIST_M = 30.0
PASS_HOLD_DIST_M = -15.0
PASS_HOLD_TIME_S = 1.0
JSON_TIMEOUT_S = 3.0
MIN_LEFT_DIST_M = -1000.0
MAX_FRAME_DELTA_DIST_M = 50.0

# Optional 1Hz GPS jitter smoothing (disabled by default for initial dry-run).
# When enabled, upward distance reversals smaller than DIST_SMOOTHING_REVERSAL_M
# keep the integrated left_dist instead of jumping backward.
ENABLE_DIST_SMOOTHING = False
DIST_SMOOTHING_REVERSAL_M = 30.0


def clamp(value: float, low: float, high: float) -> float:
  return max(low, min(high, value))


def _safe_float(value: Any) -> float | None:
  if value is None or isinstance(value, bool):
    return None
  try:
    result = float(value)
  except (TypeError, ValueError):
    return None
  if not math.isfinite(result):
    return None
  return result


def _safe_int(value: Any, default: int | None = None) -> int | None:
  parsed = _safe_float(value)
  if parsed is None:
    return default
  try:
    return int(parsed)
  except (OverflowError, ValueError):
    return default


def normalize_road_limit_speed(value: Any) -> float | None:
  """Apply CarrotPilot road limit speed encoding normalization."""
  speed = _safe_float(value)
  if speed is None:
    return None
  if speed <= 0:
    return 30.0
  if speed > 200.0:
    return (speed - 20.0) / 10.0
  if speed == 120.0:
    return 115.0
  return speed


def calculate_current_speed(left_dist: float, safe_speed_kph: float,
                            safe_time: float, safe_decel_rate: float) -> float:
  """Constant-deceleration kinematic profile ported from CarrotPilot carrot_serv.py."""
  safe_speed = safe_speed_kph / 3.6
  safe_dist = safe_speed * safe_time
  decel_dist = left_dist - safe_dist

  if decel_dist <= 0.0:
    return safe_speed_kph

  temp = safe_speed ** 2 + 2.0 * safe_decel_rate * decel_dist
  speed_mps = safe_speed if temp < 0.0 else math.sqrt(temp)
  return clamp(speed_mps * 3.6, safe_speed_kph, PROFILE_MAX_SPEED_KPH)


@dataclass(frozen=True)
class NdaConfig:
  enabled: bool = False
  dry_run: bool = True
  ctrl_end_s: float = 7.0
  decel_rate_mps2: float = 1.0
  bump_speed_kph: float = 35.0
  bump_time_s: float = 1.0
  safety_factor: float = 1.05

  @classmethod
  def from_raw(cls, *, enabled: bool = False, dry_run: bool = True,
               ctrl_end_s: float = 7.0, decel_rate_pct: float = 100.0,
               bump_speed_kph: float = 35.0, bump_time_s: float = 1.0,
               safety_factor_pct: float = 105.0) -> "NdaConfig":
    return cls(
      enabled=bool(enabled),
      dry_run=bool(dry_run),
      ctrl_end_s=clamp(float(ctrl_end_s), 1.0, 15.0),
      decel_rate_mps2=clamp(float(decel_rate_pct) * 0.01, 0.3, 2.0),
      bump_speed_kph=clamp(float(bump_speed_kph), 15.0, 60.0),
      bump_time_s=clamp(float(bump_time_s), 0.0, 5.0),
      safety_factor=clamp(float(safety_factor_pct) * 0.01, 0.8, 1.3),
    )


class DistanceTracker:
  """Integrates carState.vEgo over carState logMonoTime to track frame delta distance."""

  def __init__(self) -> None:
    self._last_mono_ns: int | None = None
    self.total_distance_m: float = 0.0

  def reset(self) -> None:
    self._last_mono_ns = None
    self.total_distance_m = 0.0

  def update(self, v_ego_mps: float, mono_ns: int) -> float:
    speed = _safe_float(v_ego_mps)
    if speed is None or not isinstance(mono_ns, int) or mono_ns <= 0:
      return 0.0

    if self._last_mono_ns is None:
      self._last_mono_ns = mono_ns
      return 0.0

    dt_ns = mono_ns - self._last_mono_ns
    self._last_mono_ns = mono_ns
    if dt_ns <= 0:
      return 0.0

    delta_m = max(0.0, speed) * (dt_ns * 1e-9)
    if delta_m < 0.0 or delta_m > MAX_FRAME_DELTA_DIST_M:
      return 0.0

    self.total_distance_m += delta_m
    return delta_m


@dataclass
class SdiSlot:
  active: bool = False
  sdi_type: int = -1
  limit_kph: float = 0.0
  left_dist: float = 0.0
  section_active: bool = False
  passed_mono: float | None = None
  holding_after_clear: bool = False

  def clear(self) -> None:
    self.active = False
    self.sdi_type = -1
    self.limit_kph = 0.0
    self.left_dist = 0.0
    self.section_active = False
    self.passed_mono = None
    self.holding_after_clear = False

  def set_event(self, *, sdi_type: int, limit_kph: float, dist_m: float,
                section_active: bool) -> None:
    next_dist = float(dist_m)
    if (ENABLE_DIST_SMOOTHING and self.active and not self.holding_after_clear and
        self.sdi_type == sdi_type and self.section_active == section_active):
      reversal = next_dist - self.left_dist
      if 0.0 < reversal < DIST_SMOOTHING_REVERSAL_M:
        next_dist = self.left_dist

    self.active = True
    self.sdi_type = int(sdi_type)
    self.limit_kph = float(limit_kph)
    self.left_dist = next_dist
    self.section_active = bool(section_active)
    self.holding_after_clear = False
    if self.left_dist > 0.0:
      self.passed_mono = None

  def handle_absent(self) -> None:
    if not self.active:
      return
    if self.left_dist < NEAR_CLEAR_HOLD_DIST_M:
      self.holding_after_clear = True
    else:
      self.clear()

  def advance(self, delta_dist: float, now_mono: float) -> None:
    if not self.active:
      return
    self.left_dist = max(self.left_dist - delta_dist, MIN_LEFT_DIST_M)
    if self.left_dist <= 0.0:
      if self.passed_mono is None:
        self.passed_mono = now_mono
      if self.left_dist <= PASS_HOLD_DIST_M or (now_mono - self.passed_mono) >= PASS_HOLD_TIME_S:
        self.clear()
    else:
      self.passed_mono = None


@dataclass(frozen=True)
class NdaSnapshot:
  active: bool = False
  sdi_type: int = -1
  limit_kph: float = 0.0
  dist_m: float = 0.0
  ceiling_mps: float = 0.0
  section_active: bool = False
  dry_run: bool = True
  source: str = ""
  sdi_dist_m: float = 0.0


class NdaStateMachine:
  """Dual-slot (cam/section + bump) SDI state machine with per-source validation."""

  def __init__(self) -> None:
    self.cam_state = SdiSlot()
    self.bump_state = SdiSlot()
    self.last_json_mono: float | None = None
    self.road_limit_kph: float = 0.0

  def reset(self) -> None:
    self.cam_state.clear()
    self.bump_state.clear()
    self.last_json_mono = None
    self.road_limit_kph = 0.0

  def _parse_cam_source(self, payload: dict[str, Any], config: NdaConfig) -> tuple[int, float, float, bool] | None:
    sdi_type = _safe_int(payload.get("nSdiType"), -1)
    sdi_speed = _safe_float(payload.get("nSdiSpeedLimit"))
    sdi_dist = _safe_float(payload.get("nSdiDist")) if "nSdiDist" in payload else -1.0

    block_type = _safe_int(payload.get("nSdiBlockType"), -1)
    block_speed = _safe_float(payload.get("nSdiBlockSpeed"))
    block_dist = _safe_float(payload.get("nSdiBlockDist"))

    # Section control in progress / ending (BlockType 2 or 3).
    if block_type in BLOCK_ACTIVE_TYPES:
      if (block_speed is not None and 0.0 < block_speed <= SPEED_LIMIT_MAX_KPH and
          block_dist is not None and 0.0 <= block_dist <= SECTION_DIST_MAX_M):
        return 4, block_speed * config.safety_factor, block_dist, True
      # Invalid section values fall back to regular camera branch.

    # Fixed / section-start / zone cameras (explicitly excludes mobile 7 and rear 75/76).
    if sdi_type is not None and sdi_type in CAMERA_SDI_TYPES:
      if (sdi_speed is not None and 0.0 < sdi_speed <= SPEED_LIMIT_MAX_KPH and
          sdi_dist is not None and 0.0 <= sdi_dist <= CAM_DIST_MAX_M):
        return sdi_type, sdi_speed * config.safety_factor, sdi_dist, False

    return None

  def _parse_bump_source(self, payload: dict[str, Any], config: NdaConfig) -> tuple[int, float, float] | None:
    roadcate = _safe_int(payload.get("roadcate"), 0)
    if roadcate is None or roadcate <= 1:
      return None

    sdi_type = _safe_int(payload.get("nSdiType"), -1)
    sdi_plus_type = _safe_int(payload.get("nSdiPlusType"), -1)

    if sdi_plus_type == BUMP_SDI_TYPE:
      bump_dist = _safe_float(payload.get("nSdiPlusDist"))
    elif sdi_type == BUMP_SDI_TYPE:
      bump_dist = _safe_float(payload.get("nSdiDist")) if "nSdiDist" in payload else -1.0
    else:
      return None

    if bump_dist is None or not (0.0 <= bump_dist <= BUMP_DIST_MAX_M):
      return None

    return BUMP_SDI_TYPE, config.bump_speed_kph, bump_dist

  def ingest_json(self, payload: Any, now_mono: float, config: NdaConfig) -> bool:
    """Ingest a parsed JSON object. Returns True if payload was a valid JSON dict."""
    if not isinstance(payload, dict):
      return False

    self.last_json_mono = now_mono

    if "nRoadLimitSpeed" in payload:
      normalized = normalize_road_limit_speed(payload.get("nRoadLimitSpeed"))
      if normalized is not None:
        self.road_limit_kph = normalized

    # Non-SDI packets (e.g., pure GPS keepalive) refresh connection timeout without clearing SDI slots.
    if not any(key in payload for key in SDI_PACKET_KEYS):
      return True

    cam_event = self._parse_cam_source(payload, config)
    if cam_event is not None:
      sdi_type, limit_kph, dist_m, section_active = cam_event
      self.cam_state.set_event(
        sdi_type=sdi_type,
        limit_kph=limit_kph,
        dist_m=dist_m,
        section_active=section_active,
      )
    else:
      self.cam_state.handle_absent()

    bump_event = self._parse_bump_source(payload, config)
    if bump_event is not None:
      sdi_type, limit_kph, dist_m = bump_event
      self.bump_state.set_event(
        sdi_type=sdi_type,
        limit_kph=limit_kph,
        dist_m=dist_m,
        section_active=False,
      )
    else:
      self.bump_state.handle_absent()

    return True

  def step(self, *, delta_dist: float, now_mono: float, config: NdaConfig,
           gas_pressed: bool = False) -> NdaSnapshot:
    if not config.enabled:
      self.reset()
      return NdaSnapshot(active=False, dry_run=config.dry_run)

    # Rule 3: force clear both slots if no valid JSON received for 3 seconds.
    if self.last_json_mono is None or (now_mono - self.last_json_mono) >= JSON_TIMEOUT_S:
      self.cam_state.clear()
      self.bump_state.clear()
      return NdaSnapshot(active=False, dry_run=config.dry_run)

    safe_delta = delta_dist if (math.isfinite(delta_dist) and 0.0 <= delta_dist <= MAX_FRAME_DELTA_DIST_M) else 0.0
    self.cam_state.advance(safe_delta, now_mono)
    self.bump_state.advance(safe_delta, now_mono)

    candidates: list[tuple[float, SdiSlot, str]] = []

    if self.cam_state.active:
      if self.cam_state.section_active:
        cam_kph = self.cam_state.limit_kph
        source_name = "section"
      else:
        cam_kph = calculate_current_speed(
          self.cam_state.left_dist,
          self.cam_state.limit_kph,
          config.ctrl_end_s,
          config.decel_rate_mps2,
        )
        source_name = "cam"
      candidates.append((cam_kph / 3.6, self.cam_state, source_name))

    # Gas override applies only to speed bumps, never to cameras or section control.
    if self.bump_state.active and not gas_pressed:
      bump_kph = calculate_current_speed(
        self.bump_state.left_dist,
        self.bump_state.limit_kph,
        config.bump_time_s,
        config.decel_rate_mps2,
      )
      candidates.append((bump_kph / 3.6, self.bump_state, "bump"))

    active_dists = [slot.left_dist for slot in (self.cam_state, self.bump_state) if slot.active]
    sdi_dist_m = min(active_dists) if active_dists else 0.0

    if not candidates:
      return NdaSnapshot(active=True, dry_run=config.dry_run, sdi_dist_m=sdi_dist_m)

    ceiling_mps, winner, source_name = min(candidates, key=lambda item: item[0])
    return NdaSnapshot(
      active=True,
      sdi_type=winner.sdi_type,
      limit_kph=winner.limit_kph,
      dist_m=winner.left_dist,
      ceiling_mps=ceiling_mps,
      section_active=winner.section_active,
      dry_run=config.dry_run,
      source=source_name,
      sdi_dist_m=sdi_dist_m,
    )
