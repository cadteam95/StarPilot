#!/usr/bin/env python3
"""StarPilot NDA daemon: receives TmapNda/RusiWay UDP data and publishes ndaState at 20Hz."""

import signal
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.nda.state import DistanceTracker, NdaConfig, NdaStateMachine
from openpilot.starpilot.nda.transport import BROADCAST_INTERVAL_S, NdaUdpTransport, TransportStartBackoff


PARAM_REFRESH_INTERVAL_S = 1.0


def _read_bool_param(params: Params, key: str, default: bool) -> bool:
  try:
    value = params.get(key, return_default=True)
    if value is None:
      return default
    if isinstance(value, bool):
      return value
    if isinstance(value, bytes):
      return value.strip() == b"1"
    return str(value).strip() in ("1", "true", "True")
  except Exception:
    return default


def _read_int_param(params: Params, key: str, default: int) -> int:
  try:
    value = params.get(key, return_default=True)
    if value is None:
      return default
    if isinstance(value, bytes):
      value = value.decode("utf-8", errors="ignore").strip()
    return int(float(value))
  except Exception:
    return default


def _read_str_param(params: Params, key: str, default: str = "") -> str:
  try:
    value = params.get(key, return_default=True)
    if value is None:
      return default
    if isinstance(value, bytes):
      value = value.decode("utf-8", errors="ignore")
    return str(value).strip() or default
  except Exception:
    return default


def read_nda_config(params: Params) -> NdaConfig:
  return NdaConfig.from_raw(
    enabled=_read_bool_param(params, "NdaEnabled", False),
    dry_run=_read_bool_param(params, "NdaDryRun", True),
    ctrl_end_s=_read_int_param(params, "NdaSpeedCtrlEnd", 7),
    decel_rate_pct=_read_int_param(params, "NdaSpeedDecelRate", 100),
    bump_speed_kph=_read_int_param(params, "NdaSpeedBumpSpeed", 35),
    bump_time_s=_read_int_param(params, "NdaSpeedBumpTime", 1),
    safety_factor_pct=_read_int_param(params, "NdaSpeedSafetyFactor", 105),
  )


class NdaDaemon:
  def __init__(self) -> None:
    self.params = Params()
    self.sm = messaging.SubMaster(
      ["carState", "selfdriveState"],
      ignore_alive=["carState", "selfdriveState"],
      ignore_valid=["carState", "selfdriveState"],
      ignore_avg_freq=["carState", "selfdriveState"],
    )
    self.pm = messaging.PubMaster(["ndaState"])
    self.distance_tracker = DistanceTracker()
    self.state_machine = NdaStateMachine()
    self.transport = NdaUdpTransport()

    self.config = NdaConfig()
    self.version = "StarPilot-NDA"
    self.is_onroad = True
    self._last_param_refresh_mono = 0.0
    self._next_broadcast_mono = 0.0
    self._start_backoff = TransportStartBackoff()
    self._running = True

  def stop(self, *_args) -> None:
    self._running = False

  def _ensure_transport_started(self, now_mono: float) -> bool:
    return self._start_backoff.ensure_started(
      self.transport,
      now_mono,
      on_error=lambda e: cloudlog.warning(f"ndad: failed to start UDP transport: {e}"),
    )

  def _refresh_params(self, now_mono: float) -> None:
    if self._last_param_refresh_mono > 0.0 and (now_mono - self._last_param_refresh_mono) < PARAM_REFRESH_INTERVAL_S:
      return
    self._last_param_refresh_mono = now_mono
    self.config = read_nda_config(self.params)
    self.version = _read_str_param(self.params, "Version", "StarPilot-NDA")
    self.is_onroad = self.params.get_bool("IsOnroad")

  def run(self) -> None:
    rk = Ratekeeper(20, print_delay_threshold=None)
    try:
      while self._running:
        now_mono = time.monotonic()
        self._refresh_params(now_mono)
        self.sm.update(0)

        car_alive = bool(self.sm.alive["carState"])
        selfdrive_alive = bool(self.sm.alive["selfdriveState"])
        car_state = self.sm["carState"] if car_alive else None

        if not self.config.enabled:
          if self.transport.running:
            self.transport.stop()
          self._start_backoff.reset()
          self.distance_tracker.reset()
          snapshot = self.state_machine.step(delta_dist=0.0, now_mono=now_mono, config=self.config)
        else:
          self._ensure_transport_started(now_mono)

          delta_dist = 0.0
          gas_pressed = False
          if car_state is not None:
            delta_dist = self.distance_tracker.update(
              float(car_state.vEgo),
              int(self.sm.logMonoTime["carState"]),
            )
            gas_pressed = bool(car_state.gasPressed)

          latest = self.transport.poll_latest()
          if latest is not None:
            payload, rx_mono = latest
            self.state_machine.ingest_json(payload, rx_mono, self.config)

          snapshot = self.state_machine.step(
            delta_dist=delta_dist,
            now_mono=now_mono,
            config=self.config,
            gas_pressed=gas_pressed,
          )

          if now_mono >= self._next_broadcast_mono:
            self._next_broadcast_mono = now_mono + BROADCAST_INTERVAL_S
            v_ego_cluster_kph = int(float(car_state.vEgoCluster) * 3.6 + 0.5) if car_state is not None else 0
            v_cruise_kph = float(car_state.vCruise) if car_state is not None else 0.0
            car_cruise_kph = float(car_state.cruiseState.speed) * 3.6 if car_state is not None else 0.0
            controls_active = bool(self.sm["selfdriveState"].active) if selfdrive_alive else False
            self.transport.send_broadcast(
              now_mono=now_mono,
              version=self.version,
              is_onroad=self.is_onroad,
              v_cruise_kph=v_cruise_kph,
              car_cruise_speed_kph=car_cruise_kph,
              v_ego_cluster_kph=v_ego_cluster_kph,
              sdi_dist=snapshot.sdi_dist_m,
              controls_active=controls_active,
            )

        msg = messaging.new_message("ndaState")
        msg.valid = True
        msg.ndaState.active = snapshot.active
        msg.ndaState.sdiType = snapshot.sdi_type
        msg.ndaState.limitKph = snapshot.limit_kph
        msg.ndaState.distM = snapshot.dist_m
        msg.ndaState.ceilingMps = snapshot.ceiling_mps
        msg.ndaState.sectionActive = snapshot.section_active
        msg.ndaState.dryRun = snapshot.dry_run
        msg.ndaState.source = snapshot.source
        self.pm.send("ndaState", msg)

        rk.keep_time()
    finally:
      self.transport.stop()


def main() -> None:
  daemon = NdaDaemon()
  signal.signal(signal.SIGTERM, daemon.stop)
  signal.signal(signal.SIGINT, daemon.stop)
  daemon.run()


if __name__ == "__main__":
  main()
