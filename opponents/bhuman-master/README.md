# B-Human master opponent

The strategy module, role implementations and ball search in this directory are
a snapshot of `origin/master` at `8ab2b6e5148edf13768c738d90f9d1da2049e897`. The namespace
and module name distinguish them from the home team's implementation.

`Config/Scenarios/K1StockWalk` selects the snapshot and contains the matching
tactics, set plays, role parameters, setup poses and stock K1 walk configuration.
The match runs in `Config/Scenes/K1/GameFast3v3WalkAB.ros3`.

Both teams use the same SimRobot, representation interfaces, perception providers
and skill execution modules.
