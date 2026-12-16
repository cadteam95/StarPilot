"""Unit tests for StarPilot NDA state machine, UDP transport, and plannerd ceiling integration."""

import json
import math
import socket
import time
from types import SimpleNamespace
import unittest

from openpilot.starpilot.longitudinal.cruise_ceiling import CruiseCeiling, select_cruise_ceiling
from openpilot.starpilot.nda.ceiling import (
  LongCtrlState,
  NDA_MAX_AGE_NS,
  build_nda_authority,
  combine_cruise_ceilings,
  nda_cruise_ceiling,
)
from openpilot.starpilot.nda.state import (
  DistanceTracker,
  NdaConfig,
  NdaStateMachine,
  calculate_current_speed,
  normalize_road_limit_speed,
)
from openpilot.starpilot.nda.transport import NdaUdpTransport, TransportStartBackoff, make_broadcast_message
from openpilot.starpilot.speed_limits.acceptance import Authority, LongitudinalOwner, Mode, authority_is_valid


def _enabled_config(**overrides) -> NdaConfig:
  base = dict(
    enabled=True,
    dry_run=False,
    ctrl_end_s=7.0,
    decel_rate_pct=100.0,
    bump_speed_kph=35.0,
    bump_time_s=1.0,
    safety_factor_pct=105.0,
  )
  base.update(overrides)
  return NdaConfig.from_raw(**base)


def _make_fake_sm(*, now_ns: int, nda_alive: bool = True, nda_valid: bool = True,
                  nda_age_ns: int = 50_000_000, nda_ceiling_mps: float = 25.0,
                  nda_dry_run: bool = False, op_long: bool = True,
                  long_control_state=LongCtrlState.pid, car_long_active: bool = True,
                  car_lat_active: bool = True, selfdrive_enabled: bool = True,
                  car_control_enabled: bool = True, stock_cruise_enabled: bool = False,
                  gas_pressed: bool = False):
  cp = SimpleNamespace(openpilotLongitudinalControl=op_long)
  car_state = SimpleNamespace(
    canTimeout=False,
    cruiseState=SimpleNamespace(enabled=stock_cruise_enabled),
    gasPressed=gas_pressed,
  )
  controls_state = SimpleNamespace(longControlState=long_control_state)
  selfdrive_state = SimpleNamespace(enabled=selfdrive_enabled)
  car_control = SimpleNamespace(
    longActive=car_long_active,
    latActive=car_lat_active,
    enabled=car_control_enabled,
  )
  nda_state = SimpleNamespace(
    active=True,
    sdiType=1,
    limitKph=105.0,
    distM=150.0,
    ceilingMps=nda_ceiling_mps,
    sectionActive=False,
    dryRun=nda_dry_run,
    source="cam",
  )

  data = {
    "carState": car_state,
    "controlsState": controls_state,
    "selfdriveState": selfdrive_state,
    "carControl": car_control,
    "ndaState": nda_state,
  }
  alive = {
    "carState": True,
    "controlsState": True,
    "selfdriveState": True,
    "carControl": True,
    "ndaState": nda_alive,
  }
  valid = {
    "carState": True,
    "controlsState": True,
    "selfdriveState": True,
    "carControl": True,
    "ndaState": nda_valid,
  }
  log_mono = {
    "carState": now_ns - 10_000_000,
    "controlsState": now_ns - 10_000_000,
    "selfdriveState": now_ns - 10_000_000,
    "carControl": now_ns - 10_000_000,
    "ndaState": now_ns - nda_age_ns if nda_age_ns is not None else 0,
  }

  class FakeSM:
    def __init__(self):
      self.alive = alive
      self.valid = valid
      self.logMonoTime = log_mono

    def __getitem__(self, key):
      return data[key]

  return cp, FakeSM()


class TestNdaCoreLogic(unittest.TestCase):
  def test_config_clamps(self):
    cfg = NdaConfig.from_raw(
      enabled=True,
      dry_run=True,
      ctrl_end_s=99,
      decel_rate_pct=500,
      bump_speed_kph=5,
      bump_time_s=-3,
      safety_factor_pct=200,
    )
    self.assertEqual(cfg.ctrl_end_s, 15.0)
    self.assertEqual(cfg.decel_rate_mps2, 2.0)
    self.assertEqual(cfg.bump_speed_kph, 15.0)
    self.assertEqual(cfg.bump_time_s, 0.0)
    self.assertEqual(cfg.safety_factor, 1.3)

    low_cfg = NdaConfig.from_raw(
      ctrl_end_s=0,
      decel_rate_pct=5,
      bump_speed_kph=120,
      bump_time_s=20,
      safety_factor_pct=10,
    )
    self.assertEqual(low_cfg.ctrl_end_s, 1.0)
    self.assertEqual(low_cfg.decel_rate_mps2, 0.3)
    self.assertEqual(low_cfg.bump_speed_kph, 60.0)
    self.assertEqual(low_cfg.bump_time_s, 5.0)
    self.assertEqual(low_cfg.safety_factor, 0.8)

  def test_road_limit_normalization(self):
    self.assertEqual(normalize_road_limit_speed(1020), 100.0)
    self.assertEqual(normalize_road_limit_speed(120), 115.0)
    self.assertEqual(normalize_road_limit_speed(0), 30.0)
    self.assertEqual(normalize_road_limit_speed(80), 80.0)
    self.assertIsNone(normalize_road_limit_speed(None))
    self.assertIsNone(normalize_road_limit_speed(float("nan")))

  def test_calculate_current_speed_profile(self):
    # Inside safe_dist => exact target speed
    self.assertAlmostEqual(calculate_current_speed(100.0, 100.0, 7.0, 1.0), 100.0)
    # Beyond safe_dist => kinematic formula sqrt(v_f^2 + 2*a*d)
    safe_speed = 100.0 / 3.6
    safe_dist = safe_speed * 7.0
    left_dist = safe_dist + 200.0
    expected_kph = math.sqrt(safe_speed ** 2 + 2.0 * 1.0 * 200.0) * 3.6
    self.assertAlmostEqual(calculate_current_speed(left_dist, 100.0, 7.0, 1.0), expected_kph, places=6)

  def test_distance_tracker(self):
    tracker = DistanceTracker()
    # First frame produces 0 delta
    self.assertEqual(tracker.update(20.0, 1_000_000_000), 0.0)
    # 50ms at 20 m/s => 1.0m
    self.assertAlmostEqual(tracker.update(20.0, 1_050_000_000), 1.0, places=6)
    # Duplicate timestamp => 0.0
    self.assertEqual(tracker.update(20.0, 1_050_000_000), 0.0)
    # Negative dt => 0.0
    self.assertEqual(tracker.update(20.0, 1_040_000_000), 0.0)
    # > 50m jump clamped to 0.0
    self.assertEqual(tracker.update(30.0, 5_000_000_000), 0.0)

  def test_bump_passes_with_zero_sdi_speed_and_negative_sdi_dist(self):
    sm = NdaStateMachine()
    cfg = _enabled_config()
    payload = {
      "nRoadLimitSpeed": 50,
      "nSdiType": -1,
      "nSdiSpeedLimit": 0,
      "nSdiDist": -1,
      "nSdiPlusType": 22,
      "nSdiPlusDist": 45,
      "roadcate": 2,
    }
    self.assertTrue(sm.ingest_json(payload, 10.0, cfg))
    snap = sm.step(delta_dist=0.0, now_mono=10.05, config=cfg)
    self.assertTrue(snap.active)
    self.assertEqual(snap.source, "bump")
    self.assertEqual(snap.sdi_type, 22)
    # Bump target speed must NOT apply safety_factor
    self.assertEqual(snap.limit_kph, 35.0)
    self.assertAlmostEqual(snap.dist_m, 45.0)
    self.assertGreater(snap.ceiling_mps, 0.0)

  def test_bump_ignored_on_highway_and_missing_roadcate(self):
    cfg = _enabled_config()
    for roadcate in (None, 0, 1):
      sm = NdaStateMachine()
      payload = {"nRoadLimitSpeed": 100, "nSdiPlusType": 22, "nSdiPlusDist": 60}
      if roadcate is not None:
        payload["roadcate"] = roadcate
      sm.ingest_json(payload, 10.0, cfg)
      snap = sm.step(delta_dist=0.0, now_mono=10.05, config=cfg)
      self.assertTrue(snap.active)
      self.assertEqual(snap.ceiling_mps, 0.0)

  def test_long_distance_section_control_over_10km(self):
    sm = NdaStateMachine()
    cfg = _enabled_config(safety_factor_pct=105)
    payload = {
      "nRoadLimitSpeed": 100,
      "nSdiType": 2,
      "nSdiSpeedLimit": 100,
      "nSdiDist": 0,
      "nSdiBlockType": 2,
      "nSdiBlockSpeed": 100,
      "nSdiBlockDist": 15000,  # 15 km section control
      "roadcate": 0,
    }
    sm.ingest_json(payload, 10.0, cfg)
    snap = sm.step(delta_dist=0.0, now_mono=10.05, config=cfg)
    self.assertEqual(snap.source, "section")
    self.assertTrue(snap.section_active)
    self.assertEqual(snap.sdi_type, 4)
    self.assertAlmostEqual(snap.limit_kph, 105.0)
    # Section control fixes ceiling directly to limit without profile calculation
    self.assertAlmostEqual(snap.ceiling_mps, 105.0 / 3.6, places=6)
    self.assertAlmostEqual(snap.dist_m, 15000.0)

  def test_section_block_type_1_uses_camera_profile_and_invalid_section_falls_back(self):
    cfg = _enabled_config(safety_factor_pct=105)

    # BlockType 1 (approaching section start) -> camera profile
    sm1 = NdaStateMachine()
    sm1.ingest_json({
      "nRoadLimitSpeed": 100,
      "nSdiType": 2,
      "nSdiSpeedLimit": 100,
      "nSdiDist": 400,
      "nSdiBlockType": 1,
      "nSdiBlockSpeed": 100,
      "nSdiBlockDist": 5000,
    }, 10.0, cfg)
    snap1 = sm1.step(delta_dist=0.0, now_mono=10.05, config=cfg)
    self.assertEqual(snap1.source, "cam")
    self.assertFalse(snap1.section_active)
    self.assertGreater(snap1.ceiling_mps, 105.0 / 3.6)

    # Invalid section values (nSdiBlockSpeed=0) -> fall back to valid camera
    sm2 = NdaStateMachine()
    sm2.ingest_json({
      "nRoadLimitSpeed": 100,
      "nSdiType": 1,
      "nSdiSpeedLimit": 80,
      "nSdiDist": 300,
      "nSdiBlockType": 2,
      "nSdiBlockSpeed": 0,
      "nSdiBlockDist": -5,
    }, 10.0, cfg)
    snap2 = sm2.step(delta_dist=0.0, now_mono=10.05, config=cfg)
    self.assertEqual(snap2.source, "cam")
    self.assertFalse(snap2.section_active)
    self.assertAlmostEqual(snap2.limit_kph, 84.0)

  def test_mobile_and_rear_cameras_ignored(self):
    cfg = _enabled_config()
    for sdi_type in (7, 75, 76, -1, 99):
      sm = NdaStateMachine()
      sm.ingest_json({
        "nRoadLimitSpeed": 100,
        "nSdiType": sdi_type,
        "nSdiSpeedLimit": 80,
        "nSdiDist": 200,
      }, 10.0, cfg)
      snap = sm.step(delta_dist=0.0, now_mono=10.05, config=cfg)
      self.assertEqual(snap.ceiling_mps, 0.0)

  def test_dual_slot_independence_and_min_selection(self):
    sm = NdaStateMachine()
    cfg = _enabled_config()
    # Both camera (300m, 80km/h) and bump (20m, 35km/h) active together
    sm.ingest_json({
      "nRoadLimitSpeed": 80,
      "nSdiType": 1,
      "nSdiSpeedLimit": 80,
      "nSdiDist": 300,
      "nSdiPlusType": 22,
      "nSdiPlusDist": 20,
      "roadcate": 2,
    }, 10.0, cfg)

    snap1 = sm.step(delta_dist=0.0, now_mono=10.05, config=cfg)
    self.assertEqual(snap1.source, "bump")

    # Advance 40m: bump reaches -20m (<= -15m => cleared), camera remains at 260m!
    snap2 = sm.step(delta_dist=40.0, now_mono=10.5, config=cfg)
    self.assertEqual(snap2.source, "cam")
    self.assertAlmostEqual(snap2.dist_m, 260.0)
    self.assertFalse(sm.bump_state.active)
    self.assertTrue(sm.cam_state.active)

  def test_sdi_clear_rules_near_hold_vs_far_clear_vs_timeout(self):
    cfg = _enabled_config()

    # 1. Near clear (< 30m): hold until -15m or 1.0s past 0m
    sm = NdaStateMachine()
    sm.ingest_json({"nRoadLimitSpeed": 100, "nSdiType": 1, "nSdiSpeedLimit": 100, "nSdiDist": 20}, 10.0, cfg)
    sm.step(delta_dist=0.0, now_mono=10.05, config=cfg)
    # App clears camera early at 20m
    sm.ingest_json({"nRoadLimitSpeed": 100, "nSdiType": -1, "nSdiSpeedLimit": 0, "nSdiDist": -1}, 10.5, cfg)
    snap_hold = sm.step(delta_dist=25.0, now_mono=11.0, config=cfg)  # left_dist = -5m, passed_mono = 11.0
    self.assertEqual(snap_hold.source, "cam")
    self.assertAlmostEqual(snap_hold.dist_m, -5.0)
    # After 0.5s still holding (-10m > -15m, 0.5s < 1.0s)
    snap_hold2 = sm.step(delta_dist=5.0, now_mono=11.5, config=cfg)
    self.assertEqual(snap_hold2.source, "cam")
    # After 1.0s past 0m -> cleared
    snap_done = sm.step(delta_dist=1.0, now_mono=12.0, config=cfg)
    self.assertEqual(snap_done.ceiling_mps, 0.0)

    # 2. Far clear (>= 30m): immediate release (e.g. exiting IC during section control)
    sm_far = NdaStateMachine()
    sm_far.ingest_json({
      "nRoadLimitSpeed": 100,
      "nSdiBlockType": 2,
      "nSdiBlockSpeed": 100,
      "nSdiBlockDist": 1200,
    }, 10.0, cfg)
    self.assertEqual(sm_far.step(delta_dist=0.0, now_mono=10.1, config=cfg).source, "section")
    sm_far.ingest_json({
      "nRoadLimitSpeed": 60,
      "nSdiType": -1,
      "nSdiBlockType": 0,
      "nSdiBlockSpeed": 0,
      "nSdiBlockDist": 0,
    }, 10.5, cfg)
    snap_ic = sm_far.step(delta_dist=0.0, now_mono=10.6, config=cfg)
    self.assertTrue(snap_ic.active)
    self.assertEqual(snap_ic.ceiling_mps, 0.0)

    # 3. JSON timeout (3.0s): force clear both slots and active=False
    sm_to = NdaStateMachine()
    sm_to.ingest_json({"nRoadLimitSpeed": 100, "nSdiType": 1, "nSdiSpeedLimit": 100, "nSdiDist": 200}, 10.0, cfg)
    self.assertGreater(sm_to.step(delta_dist=0.0, now_mono=12.9, config=cfg).ceiling_mps, 0.0)
    snap_expired = sm_to.step(delta_dist=0.0, now_mono=13.0, config=cfg)
    self.assertFalse(snap_expired.active)
    self.assertEqual(snap_expired.ceiling_mps, 0.0)

  def test_gas_override_bump_only_and_preserves_camera(self):
    sm = NdaStateMachine()
    cfg = _enabled_config()
    sm.ingest_json({
      "nRoadLimitSpeed": 80,
      "nSdiType": 1,
      "nSdiSpeedLimit": 80,
      "nSdiDist": 150,
      "nSdiPlusType": 22,
      "nSdiPlusDist": 30,
      "roadcate": 2,
    }, 10.0, cfg)

    # Without gas -> bump wins (35 km/h < 84 km/h)
    snap_no_gas = sm.step(delta_dist=0.0, now_mono=10.1, config=cfg, gas_pressed=False)
    self.assertEqual(snap_no_gas.source, "bump")

    # With gas -> bump overridden, camera remains as ceiling floor!
    snap_gas = sm.step(delta_dist=0.0, now_mono=10.2, config=cfg, gas_pressed=True)
    self.assertEqual(snap_gas.source, "cam")
    self.assertAlmostEqual(snap_gas.limit_kph, 84.0)

    # Release gas -> bump resumes on remaining distance
    snap_release = sm.step(delta_dist=0.0, now_mono=10.3, config=cfg, gas_pressed=False)
    self.assertEqual(snap_release.source, "bump")

  def test_disabled_config_clears_and_returns_zero_ceiling(self):
    sm = NdaStateMachine()
    on_cfg = _enabled_config(enabled=True)
    off_cfg = _enabled_config(enabled=False, dry_run=True)
    sm.ingest_json({"nRoadLimitSpeed": 100, "nSdiType": 1, "nSdiSpeedLimit": 100, "nSdiDist": 100}, 10.0, on_cfg)
    snap = sm.step(delta_dist=0.0, now_mono=10.1, config=off_cfg)
    self.assertFalse(snap.active)
    self.assertEqual(snap.ceiling_mps, 0.0)
    self.assertTrue(snap.dry_run)


class TestNdaUdpTransport(unittest.TestCase):
  def test_broadcast_payload_contains_all_carrot_keys(self):
    raw = make_broadcast_message(
      version="7.1.2-nda",
      is_onroad=True,
      ip_address="172.20.10.3",
      listen_port=7706,
      v_cruise_kph=110.0,
      car_cruise_speed_kph=110.0,
      v_ego_cluster_kph=108,
      sdi_dist=250.0,
      controls_active=True,
    )
    data = json.loads(raw)
    expected_keys = {
      "Carrot2", "IsOnroad", "CarrotRouteActive", "ip", "port",
      "navi_debug", "navi_http_port", "log_carrot", "v_cruise_kph",
      "carcruiseSpeed", "v_ego_kph", "tbt_dist", "sdi_dist",
      "active", "xState", "trafficState",
    }
    self.assertEqual(set(data.keys()), expected_keys)
    self.assertFalse(data["CarrotRouteActive"])
    self.assertEqual(data["tbt_dist"], 0)
    self.assertEqual(data["port"], 7706)

  def test_udp_loopback_receive_unicast_and_fallback_to_broadcast(self):
    transport = NdaUdpTransport(bind_host="127.0.0.1", listen_port=0, unicast_fallback_s=5.0)
    transport.start()
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        # Invalid JSON is silently ignored
        sender.sendto(b"{broken json", ("127.0.0.1", transport.listen_port))
        # Valid JSON arrives
        sample = {"nRoadLimitSpeed": 100, "nSdiType": 1, "nSdiSpeedLimit": 100, "nSdiDist": 320}
        sender.sendto(json.dumps(sample).encode("utf-8"), ("127.0.0.1", transport.listen_port))

      received = None
      deadline = time.monotonic() + 2.0
      while time.monotonic() < deadline:
        received = transport.poll_latest()
        if received is not None:
          break
        time.sleep(0.02)

      self.assertIsNotNone(received)
      payload, rx_mono = received
      self.assertEqual(payload["nSdiDist"], 320)
      self.assertIsNotNone(transport.remote_addr)
      self.assertEqual(transport.remote_addr[0], "127.0.0.1")

      # Before 5s timeout -> unicast to sender IP
      _, target_unicast = transport.resolve_target_ip(rx_mono + 2.0, local_ip="127.0.0.1")
      self.assertEqual(target_unicast, "127.0.0.1")

      # After 5s timeout without packets -> remote_addr cleared, falls back to broadcast
      _, target_broadcast = transport.resolve_target_ip(rx_mono + 5.1, local_ip="127.0.0.1")
      self.assertIsNone(transport.remote_addr)
      self.assertNotEqual(target_broadcast, "127.0.0.1")

      # Re-establish unicast, then simulate local IP change (hotspot reconnect) -> clears remote_addr
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        sender.sendto(json.dumps(sample).encode("utf-8"), ("127.0.0.1", transport.listen_port))
      deadline = time.monotonic() + 2.0
      while time.monotonic() < deadline and transport.remote_addr is None:
        time.sleep(0.02)
      self.assertIsNotNone(transport.remote_addr)
      _, target_after_ip_change = transport.resolve_target_ip(time.monotonic(), local_ip="172.20.10.4")
      self.assertIsNone(transport.remote_addr)
      self.assertNotEqual(target_after_ip_change, "127.0.0.1")
    finally:
      transport.stop()

  def test_transport_start_backoff_and_one_shot_warning(self):
    class FlakyTransport:
      def __init__(self):
        self.running = False
        self.attempts = 0
        self.should_fail = True

      def start(self):
        self.attempts += 1
        if self.should_fail:
          raise OSError("Address already in use")
        self.running = True

    transport = FlakyTransport()
    backoff = TransportStartBackoff(initial_delay_s=1.0, max_delay_s=4.0)
    warnings = []

    # First attempt at t=10.0 fails -> warns once, next retry at 11.0
    self.assertFalse(backoff.ensure_started(transport, 10.0, on_error=warnings.append))
    self.assertEqual(transport.attempts, 1)
    self.assertEqual(len(warnings), 1)

    # Immediate next frames (< 11.0) are skipped (no per-frame retry)
    self.assertFalse(backoff.ensure_started(transport, 10.05, on_error=warnings.append))
    self.assertFalse(backoff.ensure_started(transport, 10.95, on_error=warnings.append))
    self.assertEqual(transport.attempts, 1)

    # At t=11.0 retries -> fails without repeating warning, next retry at 13.0 (2.0s)
    self.assertFalse(backoff.ensure_started(transport, 11.0, on_error=warnings.append))
    self.assertEqual(transport.attempts, 2)
    self.assertEqual(len(warnings), 1)
    self.assertFalse(backoff.ensure_started(transport, 12.9, on_error=warnings.append))
    self.assertEqual(transport.attempts, 2)

    # At t=13.0 succeeds -> resets backoff & warning flag
    transport.should_fail = False
    self.assertTrue(backoff.ensure_started(transport, 13.0, on_error=warnings.append))
    self.assertEqual(transport.attempts, 3)
    self.assertFalse(backoff.warned)
    self.assertEqual(backoff.delay_s, 1.0)


class TestNdaPlannerdIntegration(unittest.TestCase):
  def test_authority_validity_for_three_vehicle_cases(self):
    now_ns = 10_000_000_000

    # 1. Engaged / OP longitudinal ON (combined)
    cp1, sm1 = _make_fake_sm(now_ns=now_ns, op_long=True, car_long_active=True, car_lat_active=True)
    auth1 = build_nda_authority(cp1, sm1, now_ns)
    self.assertTrue(authority_is_valid(auth1))
    self.assertEqual(auth1.mode, Mode.COMBINED)
    self.assertEqual(auth1.owner, LongitudinalOwner.SYSTEM)
    self.assertTrue(auth1.can_control)

    # 1b. OP longitudinal ON without lateral (longitudinal_only)
    cp1b, sm1b = _make_fake_sm(now_ns=now_ns, op_long=True, car_long_active=True, car_lat_active=False)
    auth1b = build_nda_authority(cp1b, sm1b, now_ns)
    self.assertTrue(authority_is_valid(auth1b))
    self.assertEqual(auth1b.mode, Mode.LONGITUDINAL_ONLY)
    self.assertTrue(auth1b.can_control)

    # 1c. OP longitudinal with LongCtrlState.off -> host_long is False
    cp1c, sm1c = _make_fake_sm(now_ns=now_ns, op_long=True, long_control_state=LongCtrlState.off,
                               car_long_active=True, car_lat_active=True)
    auth1c = build_nda_authority(cp1c, sm1c, now_ns)
    self.assertTrue(authority_is_valid(auth1c))
    self.assertFalse(auth1c.longitudinal_active)
    self.assertFalse(auth1c.can_control)
    self.assertIsNone(nda_cruise_ceiling(cp1c, sm1c, now_ns))

    # 2. Lateral only (OP long off, stock cruise off)
    cp2, sm2 = _make_fake_sm(now_ns=now_ns, op_long=False, car_long_active=False,
                             car_lat_active=True, stock_cruise_enabled=False)
    auth2 = build_nda_authority(cp2, sm2, now_ns)
    self.assertTrue(authority_is_valid(auth2))
    self.assertEqual(auth2.mode, Mode.LATERAL_ONLY)
    self.assertEqual(auth2.owner, LongitudinalOwner.NONE)
    self.assertFalse(auth2.can_control)
    self.assertIsNone(nda_cruise_ceiling(cp2, sm2, now_ns))

    # 3. Stock SCC (OP long off, stock cruise enabled)
    cp3, sm3 = _make_fake_sm(now_ns=now_ns, op_long=False, car_long_active=False,
                             car_lat_active=True, stock_cruise_enabled=True)
    auth3 = build_nda_authority(cp3, sm3, now_ns)
    self.assertTrue(authority_is_valid(auth3))
    self.assertEqual(auth3.owner, LongitudinalOwner.STOCK)
    self.assertTrue(auth3.stock_acc_active)
    self.assertFalse(auth3.can_control)
    self.assertIsNone(nda_cruise_ceiling(cp3, sm3, now_ns))

  def test_nda_ceiling_alive_stale_dryrun_and_select_cruise_ceiling(self):
    now_ns = 10_000_000_000

    # Active & fresh -> CruiseCeiling accepted by StarPilot's select_cruise_ceiling
    cp, sm = _make_fake_sm(now_ns=now_ns, nda_ceiling_mps=25.0)
    ceiling = nda_cruise_ceiling(cp, sm, now_ns)
    self.assertIsInstance(ceiling, CruiseCeiling)
    decision = select_cruise_ceiling(
      ceiling,
      driver_v_cruise_kph=110.0,
      driver_cruise_mps=110.0 / 3.6,
      system_long_available=True,
      long_control_active=True,
      selfdrive_enabled=True,
      force_decel=False,
    )
    self.assertEqual(decision.status, "applied")
    self.assertAlmostEqual(decision.effective_mps, 25.0)

    # ndad dead / replay absent (alive=False) -> None
    cp_dead, sm_dead = _make_fake_sm(now_ns=now_ns, nda_alive=False)
    self.assertIsNone(nda_cruise_ceiling(cp_dead, sm_dead, now_ns))

    # Stale logMonoTime (> 2s) -> None even if alive flag were stale-true
    cp_stale, sm_stale = _make_fake_sm(now_ns=now_ns, nda_age_ns=NDA_MAX_AGE_NS + 1)
    self.assertIsNone(nda_cruise_ceiling(cp_stale, sm_stale, now_ns))

    # Dry-run=True -> None
    cp_dry, sm_dry = _make_fake_sm(now_ns=now_ns, nda_dry_run=True)
    self.assertIsNone(nda_cruise_ceiling(cp_dry, sm_dry, now_ns))

  def test_combine_slc_and_nda_ceilings(self):
    auth = Authority(Mode.COMBINED, LongitudinalOwner.SYSTEM, True, True, False, False)
    slc = CruiseCeiling(speed_mps=28.0, authority=auth)
    nda = CruiseCeiling(speed_mps=22.0, authority=auth)

    self.assertEqual(combine_cruise_ceilings(None, nda), nda)
    self.assertEqual(combine_cruise_ceilings(slc, None), slc)
    self.assertEqual(combine_cruise_ceilings(slc, nda), nda)
    self.assertEqual(combine_cruise_ceilings(nda, slc), nda)
    self.assertIsNone(combine_cruise_ceilings(None, None))


if __name__ == "__main__":
  unittest.main()
