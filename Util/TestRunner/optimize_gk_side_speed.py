#!/usr/bin/env python3
"""Minimum-iteration coarse-to-fine optimizer for K1 goalkeeper sideways speed in GoalkeeperDrill.ros3."""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import re
import signal
import selectors
import os
import subprocess
import sys
import tempfile
import time
from typing import Callable


REPO_ROOT = Path(__file__).resolve().parents[2]
SIM_K1_WALKING_CFG = REPO_ROOT / "Config/Robots/SimulatedK1/walkingEngine.cfg"
DEFAULT_SIMROBOT = REPO_ROOT / "Build/Linux/SimRobot/Develop/SimRobot"
DEFAULT_SCENE = REPO_ROOT / "Config/Scenes/K1/GoalkeeperDrill.ros3"

PARAM_RE = re.compile(r"(maxKeeperInterceptSideSpeed\s*=\s*)([0-9]+(?:\.[0-9]+)?)(;)")


@dataclass
class ShotResult:
  shot: int
  speed_mps: float
  aim_y_m: float
  lift_mps: float
  goal: int
  contact: int
  left_goal_area: int
  fall: int
  peak_lat_mps: float


@dataclass
class ClearResult:
  beyond_front_m: float
  contact: int
  cleared_1m: int
  max_outside_m: float
  fall: int


@dataclass
class StartPose:
  attempt: int
  x: float
  y: float
  z: float
  yaw_deg: float
  vx: float
  vy: float
  vz: float
  up_z: float


def check_start_pose(pose: StartPose, previous: list[StartPose]) -> None:
  reference = previous[0] if previous else pose
  if (pose.attempt != len(previous) + 1 or
      not all(math.isfinite(v) for v in asdict(pose).values()) or
      math.dist((pose.x, pose.y, pose.z), (reference.x, reference.y, reference.z)) > 0.001 or
      abs(math.remainder(pose.yaw_deg - reference.yaw_deg, 360.0)) > 0.1 or
      math.hypot(pose.vx, pose.vy, pose.vz) > 0.001 or pose.up_z < 0.9999):
    raise RuntimeError(f"Inconsistent goalkeeper start: {pose} (reference: {reference})")


@dataclass
class TelemetrySummary:
  samples: int
  max_side_mps: float
  p95_moving_side_mps: float
  mean_moving_side_mps: float
  upright_falls: int


@dataclass
class TrialResult:
  iteration: int
  stage: str
  cmd_speed_mps: float
  cmd_speed_mm_s: int
  elapsed_s: float
  starts: list[StartPose]
  shots: list[ShotResult]
  clears: list[ClearResult]
  telemetry: TelemetrySummary
  falls_total: int
  outside_total: int
  goals_conceded: int
  saves: int
  shot_contacts: int
  clears_1m: int
  mean_peak_lat_mps: float
  max_peak_lat_mps: float
  cost: float


def compute_cost(
    cmd_speed_mps: float,
    falls_total: int,
    outside_total: int,
    goals_conceded: int,
    shot_contacts: int,
    clears_1m: int,
    mean_peak_lat_mps: float,
    max_peak_lat_mps: float,
) -> float:
  """Lexicographic objective (lower is better) matching RoboCup GK priorities.

  Hierarchy:
    1. Zero falls (+10000 per fall)
    2. Stay inside goal area on shots & valid clears (+1000 per violation)
    3. Minimize goals conceded / maximize saves (+100 per goal)
    4. Maximize ball contacts on shots & >=1m clears (-10 each)
    5. Maximize realized lateral peak speed, with light penalty for
       unachievable command overshoot on flat plateaus.
  """
  command_overshoot = max(0.0, cmd_speed_mps - max_peak_lat_mps)
  return (
      10000.0 * falls_total
      + 1000.0 * outside_total
      + 100.0 * goals_conceded
      - 10.0 * shot_contacts
      - 10.0 * clears_1m
      - 1.0 * mean_peak_lat_mps
      - 0.2 * max_peak_lat_mps
      + 0.05 * command_overshoot
  )


def set_keeper_side_speed(cfg_path: Path, speed_mm_s: int) -> str:
  original = cfg_path.read_text(encoding="utf-8")
  updated, count = PARAM_RE.subn(rf"\g<1>{speed_mm_s}\g<3>", original, count=1)
  if count != 1:
    raise RuntimeError(f"Expected 1 maxKeeperInterceptSideSpeed entry in {cfg_path}, found {count}")
  cfg_path.write_text(updated, encoding="utf-8")
  return original


def parse_telemetry_csv(csv_path: Path) -> TelemetrySummary:
  if not csv_path.exists():
    return TelemetrySummary(0, 0.0, 0.0, 0.0, 0)

  side_all: list[float] = []
  side_moving: list[float] = []
  falls = 0
  prev_upright: int | None = None

  with csv_path.open(newline="", encoding="utf-8") as f:
    reader = csv.DictReader(f)
    for row in reader:
      if row['robot'] != 'robot1':
        continue
      rot = float(row["rot_rad"])
      vx = float(row["vx_phys_mm_s"])
      vy = float(row["vy_phys_mm_s"])
      s_fd = float(row["speed_fd_mm_s"])
      upright = int(row["upright"])

      if prev_upright == 1 and upright == 0:
        falls += 1
      prev_upright = upright

      if s_fd > 5000.0:
        continue

      v_side_mps = abs(-vx * math.sin(rot) + vy * math.cos(rot)) / 1000.0
      side_all.append(v_side_mps)
      if v_side_mps >= 0.15:
        side_moving.append(v_side_mps)

  if not side_all:
    return TelemetrySummary(0, 0.0, 0.0, 0.0, falls)

  side_moving_sorted = sorted(side_moving)
  p95 = 0.0
  mean_moving = 0.0
  if side_moving_sorted:
    idx = (len(side_moving_sorted) - 1) * 0.95
    lo, hi = math.floor(idx), math.ceil(idx)
    frac = idx - lo
    p95 = side_moving_sorted[lo] * (1.0 - frac) + side_moving_sorted[hi] * frac
    mean_moving = sum(side_moving_sorted) / len(side_moving_sorted)

  return TelemetrySummary(
      samples=len(side_all),
      max_side_mps=max(side_all),
      p95_moving_side_mps=p95,
      mean_moving_side_mps=mean_moving,
      upright_falls=falls,
  )


def run_drill_once(
    simrobot_bin: Path,
    scene_path: Path,
    cfg_path: Path,
    cmd_speed_mps: float,
    iteration: int,
    stage: str,
    timeout_s: int,
    tmp_dir: Path,
) -> TrialResult:
  cmd_speed_mm_s = int(round(cmd_speed_mps * 1000.0))
  set_keeper_side_speed(cfg_path, cmd_speed_mm_s)

  csv_path = tmp_dir / f"gk_speed_{cmd_speed_mm_s}.csv"
  if csv_path.exists():
    csv_path.unlink()

  env = os.environ.copy()
  env["BH_SPEED_LOG_PATH"] = str(csv_path)

  shots: list[ShotResult] = []
  clears: list[ClearResult] = []
  starts: list[StartPose] = []
  done = False
  t0 = time.monotonic()

  proc = subprocess.Popen(
      [str(simrobot_bin), "-noWindow", str(scene_path)],
      cwd=str(REPO_ROOT),
      env=env,
      stdout=subprocess.PIPE,
      stderr=subprocess.STDOUT,
      bufsize=0,
      start_new_session=True,
  )
  try:
    assert proc.stdout is not None
    pending = b''
    with selectors.DefaultSelector() as selector:
      selector.register(proc.stdout, selectors.EVENT_READ)
      while not done:
        if b'\n' not in pending:
          remaining = timeout_s - (time.monotonic() - t0)
          if remaining <= 0 or not selector.select(remaining):
            raise TimeoutError(f"SimRobot timed out after {timeout_s}s at {cmd_speed_mps:.1f} m/s")
          block = os.read(proc.stdout.fileno(), 65536)
          if not block:
            break
          pending += block
          continue
        line, pending = pending.split(b'\n', 1)
        s = line.decode(errors='replace').strip()
        if s.startswith('KEEPER_START,'):
          fields = s.split(',')
          start = StartPose(int(fields[1]), *map(float, fields[2:]))
          check_start_pose(start, starts)
          starts.append(start)
        elif s.startswith('KEEPER_SHOT,'):
          p = s.split(',')
          if int(p[1]) != len(shots) + 1 or len(starts) != len(shots) + 1:
            raise RuntimeError(f'Shot out of sequence: {s}')
          shots.append(ShotResult(int(p[1]), *map(float, p[2:5]), *map(int, p[5:9]), float(p[9])))
        elif s.startswith('KEEPER_CLEAR,'):
          p = s.split(',')
          if len(shots) != 12 or len(starts) != 13 + len(clears):
            raise RuntimeError(f'Clearance out of sequence: {s}')
          clears.append(ClearResult(float(p[1]), int(p[2]), int(p[3]), float(p[4]), int(p[5])))
        elif s == 'KEEPER_DRILL_DONE':
          done = True
          break
  finally:
    if proc.poll() is None:
      try:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=5)
      except Exception:
        try:
          os.killpg(proc.pid, signal.SIGKILL)
          proc.wait()
        except Exception:
          pass
    if proc.stdout is not None:
      proc.stdout.close()

  elapsed_s = time.monotonic() - t0
  if not done or len(starts) != 15 or len(shots) != 12 or len(clears) != 3:
    raise RuntimeError(
        f"Incomplete GoalkeeperDrill run at {cmd_speed_mps:.1f} m/s: "
        f"done={done}, starts={len(starts)}, shots={len(shots)}, clears={len(clears)}"
    )

  telemetry = parse_telemetry_csv(csv_path)
  if csv_path.exists():
    csv_path.unlink()

  falls_total = sum(s.fall for s in shots) + sum(c.fall for c in clears)
  outside_total = sum(s.left_goal_area for s in shots) + sum(
      1 for c in clears if c.max_outside_m > 0.0
  )
  goals_conceded = sum(s.goal for s in shots)
  saves = sum(s.contact > 0 and not s.goal for s in shots)
  shot_contacts = sum(s.contact for s in shots)
  clears_1m = sum(c.contact > 0 and c.cleared_1m > 0 and c.max_outside_m == 0 for c in clears)
  mean_peak_lat = sum(s.peak_lat_mps for s in shots) / len(shots)
  max_peak_lat = max(s.peak_lat_mps for s in shots)

  cost = compute_cost(
      cmd_speed_mps,
      falls_total,
      outside_total,
      goals_conceded,
      shot_contacts,
      clears_1m,
      mean_peak_lat,
      max_peak_lat,
  )

  return TrialResult(
      iteration=iteration,
      stage=stage,
      cmd_speed_mps=cmd_speed_mps,
      cmd_speed_mm_s=cmd_speed_mm_s,
      elapsed_s=elapsed_s,
      starts=starts,
      shots=shots,
      clears=clears,
      telemetry=telemetry,
      falls_total=falls_total,
      outside_total=outside_total,
      goals_conceded=goals_conceded,
      saves=saves,
      shot_contacts=shot_contacts,
      clears_1m=clears_1m,
      mean_peak_lat_mps=mean_peak_lat,
      max_peak_lat_mps=max_peak_lat,
      cost=cost,
  )


def snap_tenth(value: float, lo: float = 0.2, hi: float = 2.0) -> float:
  clamped = min(hi, max(lo, value))
  return round(round(clamped * 10.0) / 10.0, 1)


def coarse_to_fine_search(
    evaluator: Callable[[float, int, str], TrialResult],
    lo: float = 0.2,
    hi: float = 2.0,
) -> tuple[TrialResult, list[TrialResult]]:
  """3-stage discrete search at 0.1 m/s precision in 6-8 evaluations.

  Stage 1 (Global 0.5 m/s grid): [0.5, 1.0, 1.5, 2.0]  -> 4 runs
  Stage 2 (Medium +-0.2 m/s):    {v1 - 0.2, v1 + 0.2}  -> 1-2 runs
  Stage 3 (Fine   +-0.1 m/s):    {v2 - 0.1, v2 + 0.1}  -> 1-2 runs
  """
  cache: dict[float, TrialResult] = {}
  history: list[TrialResult] = []

  def eval_point(v: float, stage: str) -> TrialResult:
    v_q = snap_tenth(v, lo, hi)
    if v_q in cache:
      return cache[v_q]
    it = len(history) + 1
    res = evaluator(v_q, it, stage)
    cache[v_q] = res
    history.append(res)
    print(
        f"[{it}] {stage:<14} v={v_q:.1f} m/s ({res.cmd_speed_mm_s} mm/s) | "
        f"saves={res.saves}/12 goals={res.goals_conceded} contacts={res.shot_contacts} "
        f"clears={res.clears_1m}/3 falls={res.falls_total} out={res.outside_total} "
        f"meanLat={res.mean_peak_lat_mps:.2f} maxLat={res.max_peak_lat_mps:.2f} "
        f"cost={res.cost:.3f} ({res.elapsed_s:.1f}s)",
        flush=True,
    )
    return res

  # Stage 1: Global coarse sweep across [0.5, 2.0] at 0.5 m/s step
  stage1_points = [0.5, 1.0, 1.5, 2.0]
  for v in stage1_points:
    eval_point(v, "stage1_coarse")
  best1 = min(cache.values(), key=lambda r: (r.cost, r.cmd_speed_mps))

  # Stage 2: 0.2 m/s probe around Stage-1 winner
  for delta in (-0.2, 0.2):
    eval_point(best1.cmd_speed_mps + delta, "stage2_med_0.2")
  best2 = min(cache.values(), key=lambda r: (r.cost, r.cmd_speed_mps))

  # Stage 3: 0.1 m/s refinement around Stage-2 winner
  for delta in (-0.1, 0.1):
    eval_point(best2.cmd_speed_mps + delta, "stage3_fine_0.1")
  best = min(cache.values(), key=lambda r: (r.cost, r.cmd_speed_mps))

  return best, history


def main() -> int:
  parser = argparse.ArgumentParser(
      description="Find optimal goalkeeper lateral speed in GoalkeeperDrill.ros3 (<= 0.1 m/s precision)."
  )
  parser.add_argument("--simrobot", type=Path, default=DEFAULT_SIMROBOT)
  parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
  parser.add_argument("--cfg", type=Path, default=SIM_K1_WALKING_CFG)
  parser.add_argument("--timeout", type=int, default=240, help="Per-trial timeout in seconds.")
  parser.add_argument("--json-out", type=Path, default=None, help="Optional JSON output path.")
  parser.add_argument(
      "--keep-best",
      action="store_true",
      help="Leave the best speed written in --cfg instead of restoring the original file.",
  )
  args = parser.parse_args()

  original_cfg = args.cfg.read_text(encoding="utf-8")
  try:
    with tempfile.TemporaryDirectory(prefix="gk_opt_") as tmp:
      tmp_dir = Path(tmp)
      best, history = coarse_to_fine_search(
          lambda v, it, stage: run_drill_once(
              args.simrobot, args.scene, args.cfg, v, it, stage, args.timeout, tmp_dir
          )
      )

    print(
        f"\nOPTIMAL_SPEED: {best.cmd_speed_mps:.1f} m/s ({best.cmd_speed_mm_s} mm/s) "
        f"| saves={best.saves}/12 contacts={best.shot_contacts} clears={best.clears_1m}/3 "
        f"falls={best.falls_total} out={best.outside_total} "
        f"meanLat={best.mean_peak_lat_mps:.2f} maxLat={best.max_peak_lat_mps:.2f} "
        f"cost={best.cost:.3f} in {len(history)} iterations"
    )

    if args.keep_best:
      set_keeper_side_speed(args.cfg, best.cmd_speed_mm_s)

    if args.json_out is not None:
      payload = {
          "algorithm": {
              "name": "3-stage coarse-to-fine discrete grid search with memoization",
              "domain_mps": [0.2, 2.0],
              "precision_mps": 0.1,
              "stages": ["coarse_0.5", "medium_0.2", "fine_0.1"],
              "iterations": len(history),
          },
          "optimal": asdict(best),
          "trials": [asdict(t) for t in history],
      }
      args.json_out.parent.mkdir(parents=True, exist_ok=True)
      args.json_out.write_text(json.dumps(payload, indent=2), encoding="utf-8")
  finally:
    if not args.keep_best:
      args.cfg.write_text(original_cfg, encoding="utf-8")

  return 0


if __name__ == "__main__":
  sys.exit(main())
