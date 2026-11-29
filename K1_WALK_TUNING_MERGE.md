# `k1-walk-tuning` merge into `onnx_walk_integrate_merge_gk_min_speed`

**Git reported no conflicts.** The common base was `7bb2fbe4`, the current branch was `9a84b539`, and the incoming tuning commit was `fc3e5cc0`. Nine paths changed on both sides. In each, the tuning branch changed a different block from the goalkeeper work, so no choice of “ours” or “theirs” was needed.

## Speed limits in the result

These are **command limits**, not measured ground speeds. The incoming branch changes the simulated K1's limits and the physical K1's ankle output, but only the simulator gets the higher speed settings.

| K1 fast command | SimRobot before | SimRobot after | Physical K1 after (unchanged) |
|---|---:|---:|---:|
| Forward | 2.00 m/s | 2.25 m/s | 2.00 m/s |
| Backward | 1.20 m/s | 2.25 m/s | 1.20 m/s |
| Sideways | ±1.00 m/s | ±1.50 m/s | ±1.00 m/s |
| Yaw, parallel velocity command | ±103°/s | −270 to +240°/s | ±103°/s |

For `SimulatedK1`, `fastWalkSpeed` and `maxPossibleSpeed` now both specify 2250 mm/s forward and backward, 1500 mm/s sideways and 240°/s rotation. In particular, the forward **planning** ceiling was previously 2500 mm/s and is now 2250 mm/s, even though the **fast command** ceiling increased. The separate negative yaw limit applies to the parallel velocity path. Nonzero single-axis commands have floors of 650/480 mm/s forward/backward, 450/590 mm/s left/right and 70°/s for turns. A zero command stays zero. The physical profiles keep zero command floors; the simulator calibration was not copied to hardware.

## Review of every shared path

| File | Result and reason |
|---|---|
| [Default K1](Config/Robots/Default/K1/walkingEngine.cfg) | Took the three new tuning keys with their incoming zero defaults. Kept `maxKeeperInterceptSideSpeed = 2000`: it governs goalkeeper interception, not ordinary walking. |
| [Simulated K1](Config/Robots/SimulatedK1/walkingEngine.cfg) | Took the incoming fast and planning limits, asymmetric command floors and negative yaw limit. Kept the independent 2000 mm/s keeper intercept limit so a side step towards a shot is not reduced to the new 1500 mm/s ordinary walking limit. |
| [CompetitionWalk K1](Config/Scenarios/CompetitionWalk/K1/walkingEngine.cfg) | Took the hardware tuning defaults; retained the scenario's kick-switch parameters and configurable keeper limit. |
| [CompetitionWalk11v11 K1](Config/Scenarios/CompetitionWalk11v11/K1/walkingEngine.cfg) | Applied the same schema to the separate 11v11 profile. Selecting this scenario must not apply simulator command floors or discard the keeper limit. |
| [Default T1](Config/Robots/Default/T1/walkingEngine.cfg) | Took neutral values for the shared parameter schema. Kept the existing intercept setting and `T1_walk.onnx`; no K1 tuning is activated. |
| [Simulated T1](Config/Robots/SimulatedT1/walkingEngine.cfg) | Took the neutral keys, not `SimulatedK1`'s calibration. The profile still selects the T1 policy. |
| [CompetitionWalk T1](Config/Scenarios/CompetitionWalk/T1/walkingEngine.cfg) | Kept the T1 competition limits and keeper setting alongside the new neutral schema fields. |
| [WalkingEngine.h](Src/Modules/MotionControl/WalkingEngine/WalkingEngine.h) | Took `minPositiveWalkCommand`, `minNegativeWalkCommand` and `maxNegativeYawRate` in `ConfiguredParameters`. Retained the current branch's loadable `maxKeeperInterceptSideSpeed` instead of reverting it to a constant. |
| [WalkingEngine.cpp](Src/Modules/MotionControl/WalkingEngine/WalkingEngine.cpp) | Took the tuning branch's velocity limits, pose-tracking scaling and physical parallel-ankle request. Kept the current branch's clamp on all remaining keeper-polygon vertices. The polygon determines interception reach; the other changes shape ordinary commands and select motor output. |

## Other incoming changes

- [WalkAtSpeedEngine](Src/Modules/MotionControl/WalkingEngine/WalkGenerators/WalkAtSpeedEngine.cpp), [WalkToPoseEngine](Src/Modules/MotionControl/WalkingEngine/WalkGenerators/WalkToPoseEngine.cpp) and [WalkGenerator](Src/Representations/MotionControl/WalkGenerator.h) distinguish a direct velocity request from pose tracking. On an unobstructed simulated K1 approach the latter scales the dominant translation component and preserves direction before clamping. The fast goalkeeper intercept is explicitly excluded from this path.
- [K1WalkPolicy](Src/Modules/MotionControl/WalkingEngine/K1WalkPolicy.cpp) supplies the filtered left/right A/B targets and their PD gains for physical walking. [JointRequest](Src/Representations/Infrastructure/JointRequest.h) and [MotionEngine](Src/Modules/MotionControl/MotionEngine/MotionEngine.cpp) carry these to [BoosterProvider](Src/Modules/Infrastructure/BoosterProvider/BoosterProvider.cpp), which selects `PARALLEL` with valid feedback. Kicks and simulated joints use the serial targets. Neither parent supplied new ONNX weights in this merge.

## Verification

- Reapplied the incoming commit's full patch to a temporary copy of the first parent's files. All **18** incoming paths matched the staged result byte for byte, including all nine shared paths. All **37** paths changed only on the current branch retained its Git objects. The index contained no unmerged entries.
- The walk ONNX retained its SHA-256 `eccc436911222f917a74bb5a9067c3e498d1de4841e3810a475a83f1b64e34d3`. The [walk runbook](Util/TestRunner/K1ParallelWalk.md) now distinguishes the simulator command floors and the physical motor command mode.

To repeat the standard desktop checks with a configured build directory:

```bash
./Make/Linux/compile Develop SimRobot Tests
./Build/Linux/Tests/Develop/Tests --gtest_death_test_style=threadsafe
```

The earlier restart and 3v3 results predate this merge. They are not measurements of stability or speed for the tuned build.
