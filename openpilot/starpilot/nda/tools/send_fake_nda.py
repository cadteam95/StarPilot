#!/usr/bin/env python3
"""PC test helper: send fake CarrotPilot/TmapNda JSON packets to ndad UDP port 7706."""

import argparse
import json
import socket
import time


def build_packet(scenario: str, dist_m: int) -> dict:
  if scenario == "camera":
    return {
      "nRoadLimitSpeed": 100,
      "nSdiType": 1,
      "nSdiSpeedLimit": 100,
      "nSdiDist": dist_m,
      "nSdiBlockType": -1,
      "nSdiBlockSpeed": 0,
      "nSdiBlockDist": 0,
      "nSdiPlusType": -1,
      "nSdiPlusDist": 0,
      "roadcate": 0,
    }
  if scenario == "section":
    return {
      "nRoadLimitSpeed": 100,
      "nSdiType": 2,
      "nSdiSpeedLimit": 100,
      "nSdiDist": 0,
      "nSdiBlockType": 2,
      "nSdiBlockSpeed": 100,
      "nSdiBlockDist": dist_m,
      "nSdiPlusType": -1,
      "nSdiPlusDist": 0,
      "roadcate": 0,
    }
  if scenario == "bump":
    return {
      "nRoadLimitSpeed": 50,
      "nSdiType": -1,
      "nSdiSpeedLimit": 0,
      "nSdiDist": -1,
      "nSdiBlockType": -1,
      "nSdiBlockSpeed": 0,
      "nSdiBlockDist": 0,
      "nSdiPlusType": 22,
      "nSdiPlusDist": dist_m,
      "roadcate": 2,
    }
  raise ValueError(f"Unknown scenario: {scenario}")


def main() -> None:
  parser = argparse.ArgumentParser(description="Send simulated TmapNda UDP JSON packets to ndad.")
  parser.add_argument("--host", default="127.0.0.1", help="Target comma/PC IP (default: 127.0.0.1)")
  parser.add_argument("--port", type=int, default=7706, help="Target UDP port (default: 7706)")
  parser.add_argument("--scenario", choices=("camera", "section", "bump"), default="camera")
  parser.add_argument("--start-dist", type=int, default=400, help="Initial distance in meters")
  parser.add_argument("--step-dist", type=int, default=25, help="Meters subtracted per packet")
  parser.add_argument("--count", type=int, default=20, help="Number of packets to send")
  parser.add_argument("--interval", type=float, default=1.0, help="Seconds between packets")
  args = parser.parse_args()

  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    for i in range(args.count):
      dist_m = max(0, args.start_dist - i * args.step_dist)
      pkt = build_packet(args.scenario, dist_m)
      sock.sendto(json.dumps(pkt).encode("utf-8"), (args.host, args.port))
      print(f"[{i + 1}/{args.count}] -> {args.host}:{args.port} {pkt}")
      time.sleep(args.interval)


if __name__ == "__main__":
  main()
