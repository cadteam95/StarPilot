"""UDP transport for CarrotPilot-compatible TmapNda / RusiWay apps (ports 7705/7706)."""

import errno
import ipaddress
import json
import socket
import threading
import time
from typing import Any

try:
  import psutil
except ImportError:
  psutil = None


BROADCAST_PORT = 7705
LISTEN_PORT = 7706
NAVI_HTTP_PORT = 7711
BROADCAST_INTERVAL_S = 1.0
UNICAST_FALLBACK_TIMEOUT_S = 5.0
RECV_SOCKET_TIMEOUT_S = 0.5
RECV_BUFFER_SIZE = 4096
START_RETRY_INITIAL_S = 1.0
START_RETRY_MAX_S = 30.0


def get_local_ip() -> str | None:
  """Determine the local IPv4 address on the interface carrying the default route."""
  try:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
      s.connect(("8.8.8.8", 80))
      return s.getsockname()[0]
  except OSError:
    return None


def get_broadcast_address(local_ip: str | None = None) -> str:
  """Resolve subnet broadcast IPv4 address for the active interface (carrot_man.py pattern)."""
  try:
    if local_ip is None:
      local_ip = get_local_ip()
    if psutil is not None:
      ipv4_addrs = [
        addr
        for addresses in psutil.net_if_addrs().values()
        for addr in addresses
        if addr.family == socket.AF_INET and not addr.address.startswith("127.")
      ]
      ipv4_addrs.sort(key=lambda addr: addr.address != local_ip)
      for addr in ipv4_addrs:
        if addr.broadcast:
          return addr.broadcast
        if addr.netmask:
          return str(ipaddress.ip_network(f"{addr.address}/{addr.netmask}", strict=False).broadcast_address)
  except Exception:
    pass
  return "255.255.255.255"


def make_broadcast_message(*, version: str, is_onroad: bool, ip_address: str,
                           listen_port: int = LISTEN_PORT, v_cruise_kph: float = 0.0,
                           car_cruise_speed_kph: float = 0.0, v_ego_cluster_kph: int = 0,
                           sdi_dist: float = 0.0, controls_active: bool = False) -> str:
  """Build CarrotPilot-compatible 7705 discovery/status JSON payload."""
  msg = {
    "Carrot2": version,
    "IsOnroad": bool(is_onroad),
    "CarrotRouteActive": False,
    "ip": ip_address,
    "port": int(listen_port),
    "navi_debug": 0,
    "navi_http_port": NAVI_HTTP_PORT,
    "log_carrot": "",
    "v_cruise_kph": v_cruise_kph,
    "carcruiseSpeed": car_cruise_speed_kph,
    "v_ego_kph": int(v_ego_cluster_kph),
    "tbt_dist": 0,
    "sdi_dist": sdi_dist,
    "active": bool(controls_active),
    "xState": 0,
    "trafficState": 0,
  }
  return json.dumps(msg)


class NdaUdpTransport:
  """Manages UDP 7706 receiver thread and UDP 7705 broadcast/unicast sender."""

  def __init__(self, *, bind_host: str = "0.0.0.0", listen_port: int = LISTEN_PORT,
               broadcast_port: int = BROADCAST_PORT,
               unicast_fallback_s: float = UNICAST_FALLBACK_TIMEOUT_S) -> None:
    self.bind_host = bind_host
    self.listen_port = int(listen_port)
    self.broadcast_port = int(broadcast_port)
    self.unicast_fallback_s = float(unicast_fallback_s)

    self._lock = threading.Lock()
    self._stop_event = threading.Event()
    self._recv_thread: threading.Thread | None = None
    self._recv_sock: socket.socket | None = None
    self._send_sock: socket.socket | None = None

    self._running = False
    self._ip_address = "0.0.0.0"
    self._remote_addr: tuple[str, int] | None = None
    self._last_rx_mono: float | None = None
    self._latest_payload: dict[str, Any] | None = None
    self._latest_payload_mono: float | None = None
    self._latest_seq = 0
    self._consumed_seq = 0

  @property
  def running(self) -> bool:
    return self._running

  @property
  def remote_addr(self) -> tuple[str, int] | None:
    with self._lock:
      return self._remote_addr

  def start(self) -> None:
    if self._running:
      return
    self._stop_event.clear()

    recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    recv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    recv_sock.settimeout(RECV_SOCKET_TIMEOUT_S)
    recv_sock.bind((self.bind_host, self.listen_port))
    self.listen_port = recv_sock.getsockname()[1]

    send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    send_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    self._recv_sock = recv_sock
    self._send_sock = send_sock
    self._running = True

    self._recv_thread = threading.Thread(target=self._recv_loop, name="nda_udp_rx", daemon=True)
    self._recv_thread.start()

  def stop(self) -> None:
    if not self._running and self._recv_sock is None and self._send_sock is None:
      return
    self._running = False
    self._stop_event.set()

    for sock in (self._recv_sock, self._send_sock):
      if sock is not None:
        try:
          sock.close()
        except OSError:
          pass
    self._recv_sock = None
    self._send_sock = None

    thread = self._recv_thread
    self._recv_thread = None
    if thread is not None and thread.is_alive():
      thread.join(timeout=1.5)

    with self._lock:
      self._remote_addr = None
      self._last_rx_mono = None
      self._latest_payload = None
      self._latest_payload_mono = None
      self._consumed_seq = self._latest_seq

  def _recv_loop(self) -> None:
    while not self._stop_event.is_set():
      sock = self._recv_sock
      if sock is None:
        break
      try:
        data, addr = sock.recvfrom(RECV_BUFFER_SIZE)
      except socket.timeout:
        continue
      except OSError:
        if self._stop_event.is_set():
          break
        time.sleep(0.1)
        continue

      if not data:
        continue

      try:
        obj = json.loads(data.decode("utf-8"))
      except (UnicodeDecodeError, json.JSONDecodeError, ValueError):
        continue

      if not isinstance(obj, dict):
        continue

      now_mono = time.monotonic()
      with self._lock:
        self._remote_addr = addr
        self._last_rx_mono = now_mono
        self._latest_payload = obj
        self._latest_payload_mono = now_mono
        self._latest_seq += 1

  def poll_latest(self) -> tuple[dict[str, Any], float] | None:
    """Return (payload, received_mono) if a new valid JSON packet arrived since last poll."""
    with self._lock:
      if self._latest_seq == self._consumed_seq or self._latest_payload is None or self._latest_payload_mono is None:
        return None
      self._consumed_seq = self._latest_seq
      return self._latest_payload, self._latest_payload_mono

  def resolve_target_ip(self, now_mono: float, *, local_ip: str | None = None) -> tuple[str, str]:
    """Resolve (local_ip, destination_ip), falling back from unicast to broadcast after timeout."""
    resolved_local_ip = local_ip if local_ip is not None else get_local_ip()
    if resolved_local_ip is None:
      raise OSError(errno.ENETUNREACH, "Network is unreachable")

    with self._lock:
      if resolved_local_ip != self._ip_address:
        ip_changed = self._ip_address != "0.0.0.0"
        self._ip_address = resolved_local_ip
        if ip_changed:
          self._remote_addr = None
          self._last_rx_mono = None

      if (self._remote_addr is not None and self._last_rx_mono is not None and
          (now_mono - self._last_rx_mono) >= self.unicast_fallback_s):
        self._remote_addr = None

      remote = self._remote_addr

    target_ip = remote[0] if remote is not None else get_broadcast_address(resolved_local_ip)
    return resolved_local_ip, target_ip

  def send_broadcast(self, *, now_mono: float, version: str, is_onroad: bool,
                     v_cruise_kph: float = 0.0, car_cruise_speed_kph: float = 0.0,
                     v_ego_cluster_kph: int = 0, sdi_dist: float = 0.0,
                     controls_active: bool = False, local_ip: str | None = None) -> str | None:
    """Send one discovery/status UDP datagram to port 7705. Returns target IP if sent."""
    if not self._running or self._send_sock is None:
      return None

    try:
      resolved_ip, target_ip = self.resolve_target_ip(now_mono, local_ip=local_ip)
      payload = make_broadcast_message(
        version=version,
        is_onroad=is_onroad,
        ip_address=resolved_ip,
        listen_port=self.listen_port,
        v_cruise_kph=v_cruise_kph,
        car_cruise_speed_kph=car_cruise_speed_kph,
        v_ego_cluster_kph=v_ego_cluster_kph,
        sdi_dist=sdi_dist,
        controls_active=controls_active,
      )
      self._send_sock.sendto(payload.encode("utf-8"), (target_ip, self.broadcast_port))
      return target_ip
    except OSError:
      return None


class TransportStartBackoff:
  """Exponential retry backoff with one-shot warning callback for UDP socket bind failures."""

  def __init__(self, *, initial_delay_s: float = START_RETRY_INITIAL_S,
               max_delay_s: float = START_RETRY_MAX_S) -> None:
    self.initial_delay_s = float(initial_delay_s)
    self.max_delay_s = float(max_delay_s)
    self.next_retry_mono = 0.0
    self.delay_s = self.initial_delay_s
    self.warned = False

  def reset(self) -> None:
    self.next_retry_mono = 0.0
    self.delay_s = self.initial_delay_s
    self.warned = False

  def ensure_started(self, transport: Any, now_mono: float, *, on_error=None) -> bool:
    if transport.running:
      return True
    if now_mono < self.next_retry_mono:
      return False
    try:
      transport.start()
    except OSError as exc:
      if not self.warned:
        if on_error is not None:
          on_error(exc)
        self.warned = True
      self.next_retry_mono = now_mono + self.delay_s
      self.delay_s = min(self.delay_s * 2.0, self.max_delay_s)
      return False
    self.reset()
    return True
