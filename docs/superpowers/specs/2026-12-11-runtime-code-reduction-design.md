# Runtime Code Reduction Design

## Goal and measurement

Reduce the checked-in executable source from the current 13,996 physical lines to at most 6,998 lines while preserving the repository's user-visible behavior and deployment contracts. Count `.py`, `.html`, `.js`, `.css`, `.sh`, and `.ps1` files beneath `src/`, `ros2_ws/src/`, `web/`, `ops/`, and `sim/`. Keep tests and documentation outside the size target and retain them as verification and operating references. Do not minify, pack multiple statements onto one line, rename public interfaces for brevity, or move implementation into uncounted data files to game the metric.

Baseline by directory:

| Directory | Files | Lines |
| --- | ---: | ---: |
| `src/` | 34 | 6,125 |
| `ros2_ws/src/` | 23 | 2,463 |
| `web/` | 5 | 1,491 |
| `ops/` | 22 | 1,965 |
| `sim/` | 21 | 1,952 |
| **Total** | **105** | **13,996** |

The baseline was measured on `main` at `31e7ba4` on 2026-12-11. The exact line-count command is:

```console
python3 - <<'PY'
from pathlib import Path
roots = ('src', 'ros2_ws/src', 'web', 'ops', 'sim')
extensions = {'.py', '.html', '.js', '.css', '.sh', '.ps1'}
files = [p for root in roots for p in Path(root).rglob('*')
         if p.is_file() and p.suffix.lower() in extensions]
print(sum(len(p.read_text(errors='ignore').splitlines()) for p in files))
PY
```

## Behavior and compatibility boundary

The refactor preserves the current feature set, including person following and identity recovery, object search and room patrol, teleoperation, room mapping and forbidden areas, lab mapping and MuJoCo export, paper tracking, passage observation, and the existing simulation and operations entry points.

Keep the following contracts stable:

- Flask route paths, request/response fields, status codes, page controls, and camera stream behavior.
- ROS topics, message types, frame names, launch arguments, bridge ports, configuration keys, and resource lookup rules.
- Stop behavior, actuator watchdog, low-voltage latch, freshness checks, speed and clearance limits, and manual stop controls.
- The flat on-robot release layout, deterministic archive behavior, SHA-256 manifest, and extracted-runtime startup.
- Existing command-line entry points and simulation scenarios.

Tests, documentation, model binaries, configuration data, and third-party source files are not candidates for deletion or line-count manipulation. No physical safety claim is made from host-only tests; hardware validation remains a separate requirement for changes that affect vehicle behavior.

## Design

### Phase 1: remove the exact ROS bridge source duplicate

Use `ros2_ws/src/follow_bridges/follow_bridges/` as the single checked-in source of truth. Update `ops/build_release.py` to package those files under the existing flat runtime path `follow_bridges/`. Remove the byte-identical `src/follow_bridges/` copy. Keep the compatibility entry points `src/follow_actuator.py` and `src/follow_sensors.py` unchanged. `src/follow_settings.py`, `src/battery_state.py`, and `src/lidar_geometry.py` become short imports of the matching ROS package modules; `src/follow_bridges/__init__.py` is a source-checkout path shim only.

Replace the test that compares the two source copies with checks that the active ROS package is the release input and that the extracted archive contains the same bytes at each legacy runtime path. The runtime archive's path layout and imported behavior must remain unchanged. This phase removes 1,184 duplicated lines without changing bridge logic.

### Phase 2: audit and consolidate repeated implementation

Build a feature-to-contract inventory from Flask routes, template actions, ROS interfaces, configuration keys, service scripts, and simulation commands. Use code similarity and import/call graphs to identify actual duplicate behavior. Consolidate only blocks with matching validation, error, timing, and state semantics behind shared helpers. The first simulation helper extracted is the shared orange-target detector and pose clamp used by three MuJoCo lessons. Do not rewrite the perception, tracking, motion, mapping, or safety algorithms merely to make them shorter.

For each subsystem, preserve a before/after contract table and make one bounded change at a time. A file split without a net reduction does not count toward the target. Keep tests and add only targeted tests where existing coverage does not capture a public contract or safety invariant.

### Phase 3: close the target with whole-scope accounting

After each phase, rerun the line-count command and report the cumulative reduction. Reach at most 6,998 lines across the defined scope. Do not silently redefine the denominator or relax the target. If the audited unique implementations do not support the target without deleting a feature, weakening a contract, or materially reducing readability, stop before those changes and present the remaining gap and evidence for a new user decision.

## Error handling and rollout

Preserve current error surfaces and fail-safe behavior. Shared helpers must not turn stale or missing sensor data into valid observations, revive a stopped session, or bypass actuator interlocks. Preserve rollback by keeping each subsystem refactor in a separate reviewable commit and validating the generated release archive before pushing it.

## Verification

Run the repository-required checks after implementation changes:

```console
python -B -m pytest -q
python ops/build_release.py
python -m compileall -q src ops tests
```

Also verify that the release archive is deterministic, has the expected paths and checksums, and starts from an extracted directory. Check shell syntax for modified shell files. Run ROS 2 package/SIL validation when the supported ROS 2 environment is available. State explicitly when real-vehicle testing was not performed.

## Review checklist

- The exact scope and 50% line target are unchanged.
- No user-facing feature, route, topic, command, configuration key, or safety behavior is removed.
- The active ROS bridge implementation is the only checked-in copy, while the release still contains the legacy flat layout.
- Tests cover the release source mapping and extracted runtime.
- Every additional reduction comes from shared behavior or removal of true duplication, not minification or moved code.
- Hardware validation limits are documented accurately.
