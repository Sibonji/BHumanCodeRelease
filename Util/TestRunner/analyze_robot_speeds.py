#!/usr/bin/env python3
"""Summarize per-robot positions and speeds from a SimRobot speed telemetry CSV."""

import argparse
import csv
import math
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
import statistics


@dataclass
class RobotStats:
  team: int
  number: int
  samples: int = 0
  duration_ms: int = 0
  distance_mm: float = 0.0
  falls: int = 0
  upright_samples: int = 0
  speeds_phys: list[float] = field(default_factory=list)
  speeds_fd: list[float] = field(default_factory=list)
  fwd_speeds: list[float] = field(default_factory=list)
  side_speeds: list[float] = field(default_factory=list)
  ang_speeds_deg: list[float] = field(default_factory=list)


def percentile(sorted_values: list[float], p: float) -> float:
  if not sorted_values:
    return 0.0
  idx = (len(sorted_values) - 1) * p
  lo = int(math.floor(idx))
  hi = int(math.ceil(idx))
  if lo == hi:
    return sorted_values[lo]
  frac = idx - lo
  return sorted_values[lo] * (1.0 - frac) + sorted_values[hi] * frac


def wrap_angle(angle: float) -> float:
  while angle > math.pi:
    angle -= 2.0 * math.pi
  while angle < -math.pi:
    angle += 2.0 * math.pi
  return angle


def analyze_csv(path: Path, min_speed_mm_s: float, max_fd_speed_mm_s: float) -> dict[str, RobotStats]:
  rows_by_robot: dict[str, list[dict[str, str]]] = defaultdict(list)
  with path.open(newline="", encoding="utf-8") as f:
    reader = csv.DictReader(f)
    for row in reader:
      rows_by_robot[row["robot"]].append(row)

  results: dict[str, RobotStats] = {}
  for robot, rows in sorted(rows_by_robot.items()):
    rows.sort(key=lambda r: int(r["time_ms"]))
    stats = RobotStats(team=int(rows[0]["team"]), number=int(rows[0]["number"]))
    stats.samples = len(rows)
    stats.duration_ms = int(rows[-1]["time_ms"]) - int(rows[0]["time_ms"])

    prev_t: int | None = None
    prev_x: float | None = None
    prev_y: float | None = None
    prev_rot: float | None = None
    prev_upright: int | None = None

    for row in rows:
      t = int(row["time_ms"])
      x = float(row["x_mm"])
      y = float(row["y_mm"])
      rot = float(row["rot_rad"])
      vx_phys = float(row["vx_phys_mm_s"])
      vy_phys = float(row["vy_phys_mm_s"])
      s_phys = float(row["speed_phys_mm_s"])
      s_fd = float(row["speed_fd_mm_s"])
      upright = int(row["upright"])

      stats.upright_samples += upright
      if prev_upright == 1 and upright == 0:
        stats.falls += 1
      prev_upright = upright

      is_teleport = prev_t is not None and s_fd > max_fd_speed_mm_s

      if not is_teleport and s_phys >= min_speed_mm_s:
        stats.speeds_phys.append(s_phys)
        c = math.cos(rot)
        s = math.sin(rot)
        v_fwd = vx_phys * c + vy_phys * s
        v_side = -vx_phys * s + vy_phys * c
        stats.fwd_speeds.append(v_fwd)
        stats.side_speeds.append(abs(v_side))

      if prev_t is not None and t > prev_t and not is_teleport:
        if s_fd >= min_speed_mm_s:
          stats.speeds_fd.append(s_fd)
        dx = x - prev_x
        dy = y - prev_y
        stats.distance_mm += math.hypot(dx, dy)
        dt = (t - prev_t) * 0.001
        drot = wrap_angle(rot - prev_rot)
        omega_deg = abs(math.degrees(drot / dt))
        if s_phys >= min_speed_mm_s or omega_deg >= 5.0:
          stats.ang_speeds_deg.append(omega_deg)

      prev_t, prev_x, prev_y, prev_rot = t, x, y, rot

    results[robot] = stats
  return results


def main() -> None:
  parser = argparse.ArgumentParser(description="Analyze SimRobot speed telemetry CSV.")
  parser.add_argument("csv_path", type=Path, help="Path to speed telemetry CSV.")
  parser.add_argument(
      "--min-speed",
      type=float,
      default=0.0,
      help="Filter moving samples with speed >= threshold in mm/s (default: 0).",
  )
  parser.add_argument(
      "--max-fd-speed",
      type=float,
      default=5000.0,
      help="Ignore samples whose finite-difference speed exceeds this threshold (e.g. teleports/resets, default: 5000 mm/s).",
  )
  args = parser.parse_args()

  results = analyze_csv(args.csv_path, args.min_speed, args.max_fd_speed)
  if not results:
    print("No samples found.")
    return

  header = (
      f"{'Robot':<9} {'Team':>4} {'#':>2} {'Samples':>7} {'Dist(m)':>7} "
      f"{'Mean(mm/s)':>10} {'P95(mm/s)':>9} {'MaxPhys':>8} {'MaxFD':>8} "
      f"{'MaxFwd':>8} {'MaxBack':>8} {'MaxSide':>8} {'MaxRot(°/s)':>11} {'Falls':>5}"
  )
  print(header)
  print("-" * len(header))
  for robot, st in results.items():
    sp = sorted(st.speeds_phys)
    sf = sorted(st.speeds_fd)
    mean_v = statistics.fmean(sp) if sp else 0.0
    p95_v = percentile(sp, 0.95)
    max_phys = sp[-1] if sp else 0.0
    max_fd = sf[-1] if sf else 0.0
    max_fwd = max((v for v in st.fwd_speeds if v > 0.0), default=0.0)
    max_back = max((-v for v in st.fwd_speeds if v < 0.0), default=0.0)
    max_side = max(st.side_speeds, default=0.0)
    max_rot = max(st.ang_speeds_deg, default=0.0)
    print(
        f"{robot:<9} {st.team:>4} {st.number:>2} {st.samples:>7} {st.distance_mm / 1000.0:>7.2f} "
        f"{mean_v:>10.1f} {p95_v:>9.1f} {max_phys:>8.1f} {max_fd:>8.1f} "
        f"{max_fwd:>8.1f} {max_back:>8.1f} {max_side:>8.1f} {max_rot:>11.1f} {st.falls:>5}"
    )


if __name__ == "__main__":
  main()
