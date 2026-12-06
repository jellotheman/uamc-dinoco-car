# AD persistence and the Basic bypass, 2026-12-06

On 2026-12-06, a read-only Chief of Staff study compared ROS 1
[simonli357/AD at `cb73d5a`](https://github.com/simonli357/AD/tree/cb73d5ad6a407273e125e53a8b559687431cc6f0)
with [UAMC Round 2](2026-12-05-review-fix-round-2-bypass.md) at `2a07cd1`.
The question was whether AD's obstacle memory could simplify UAMC's
clearance/steering alignment fix. **Recommendation: keep the Round 2 design.**

- AD's [SQLite persistence tables](https://github.com/simonli357/AD/tree/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/persistence/src/tables)
  store camera parameters, RealSense transforms and a route graph, not
  live tracks. AD remembers obstacles in RAM instead.
- AD's [`Tracking.h`](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/include/Tracking.h#L58-L135)
  stores stamped positions and confidence; its
  [dynamic-object tracker](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/include/Tracking.h#L370-L500)
  filters moving cars and pedestrians, and
  [cleanup](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/include/Tracking.h#L732-L747)
  drops stale tracks. Its
  [car check](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L990-L1048)
  filters by confidence and recency before classifying tracks against map
  waypoints. AD overtakes by
  [editing the global reference](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/include/PathManager.h#L259-L350).
- UAMC at `2a07cd1` instead needed to preserve *which path* the scan had
  cleared and *which lane fit* defined it. Remembering obstacle positions
  would not resolve a changed lane fit at standstill, axle creep, stale
  lane evidence, or drift after departure. It would add track association,
  expiry tuning and conflicts between remembered and live evidence.

AD's tracker may be useful as a reference for future moving-traffic work.
The study did not propose a port or make changes to the Basic bypass.
