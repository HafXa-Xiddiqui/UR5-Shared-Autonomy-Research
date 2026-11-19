# UR5 v1.8 — Bounded-clearance shortcutting (MOCK ONLY)

Standalone `ur5_rrt_servo_relaxed` ROS 2 Jazzy package; based on working v1.7.
**Only run against `use_mock_hardware:=true` with the real UR5 disconnected.**
Not a certified safety system; no guaranteed body clearance or continuous sweep checking.

## Precisely what changed from v1.7

v1.7 generated genuine short joint-space shortcut proposals, but rejected
most of them for reducing the *extra* FK joint-origin distance by >2 mm versus
its original RRT route, or reducing original early gain by >5 mm. These are
strict baseline-relative preferences, **not** the primary MoveIt collision
or workspace checks.

v1.8 **keeps the original, uninflated obstacle** and requires for each
proposed shortcut/smoothed path:

1. Independently checked MoveIt state validity against original collision
   geometry along the **entire sampled** path (151–401 samples).
2. TCP/tool0 remains inside original upper workspace (default z >= 0.00 m),
   verified at every sampled state.
3. Original absolute FK-origin heuristic gates unchanged: whole-path >=5 cm,
   early >=2.5 cm, initial dip <=7.5 mm, early gain >=5 mm; original short-path
   detour cap and start-proxy check unchanged.
4. **NEW bounded relative rule:** keep >=65% of the selected original path's
   minimum FK-origin proxy along the whole path and initial 20%. If the original
   proxy was at least 7 cm, never optimize below 7 cm. If the original was
   below 7 cm, do not reduce its proxy at all (original remains fallback).
   This permits using limited *extra* proxy margin. FK points are NOT link
   surfaces, so 7 cm is NOT a physical clearance.
5. No longer compare first-20%-gain to the original path's first-20%-gain:
   the 20% arc spans DIFFERENT absolute distances once a path is shortened.
   The existing positive gain (>=5 mm) and small initial dip (<=7.5 mm)
   gates are still strictly enforced.
6. Final sampled verification and Servo collision status checks remain.
   If none passes, use the original path. The run can still be long.

This is a modest **mock-only optimization preference change**, not a change to
Servo collision checking or MoveIt planning scene, nor proof of real safety.
A 2.74-rad candidate previously rejected might now pass; **not guaranteed**.

## Install in Terminal 3 — keep your other terminals and v1.7 intact

Download ZIP to `~/Downloads/` and run:

```bash
cd ~/ur5_reactive_ws
unzip -o ~/Downloads/ur5_rrt_servo_relaxed_v1_8.zip -d src/
source /opt/ros/jazzy/setup.bash
colcon build --paths src/ur5_rrt_servo_relaxed \
  --packages-select ur5_rrt_servo_relaxed \
  --build-base build_relaxed_v18 \
  --install-base install_relaxed_v18 --symlink-install
# Workaround for Python metadata with this workspace's symlink-install:
(cd src/ur5_rrt_servo_relaxed && python3 setup.py egg_info >/dev/null)
export AMENT_PREFIX_PATH="$HOME/ur5_reactive_ws/install_relaxed_v18/ur5_rrt_servo_relaxed:$AMENT_PREFIX_PATH"
export PYTHONPATH="$HOME/ur5_reactive_ws/src/ur5_rrt_servo_relaxed:$PYTHONPATH"
python3 -c "from importlib.metadata import version; print('version:', version('ur5-rrt-servo-relaxed'))"
ros2 pkg prefix ur5_rrt_servo_relaxed
```

## First test: planning only; no motion

```bash
UR5_MOCK_ONLY_CONFIRM=YES ros2 run ur5_rrt_servo_relaxed rrt_servo_demo --min-z 0.00
```

Compare `PATH OPTIMIZATION START` / `OPTIMIZER ACCEPT` or `REJECT` /
`PATH OPTIMIZATION SUMMARY` / `DRY RUN PASS`.
Do NOT run a physical robot. Mock execution only after dry run succeeds:

```bash
UR5_MOCK_ONLY_CONFIRM=YES ros2 run ur5_rrt_servo_relaxed rrt_servo_demo --min-z 0.00 --execute-mock
```

To compare with no optimization:

```bash
UR5_MOCK_ONLY_CONFIRM=YES ros2 run ur5_rrt_servo_relaxed rrt_servo_demo --min-z 0.00 --no-optimize
```

**Important limitations:** The clearance proxy is based on wrist and forearm
link-frame *origins*, not exact 3-D robot geometry. MoveIt state validity checks
only sampled states, so trajectory segments might still miss collisions
between samples. Servo collision warnings are not safety-rated. Continue
using v1.7 as fallback; do not use this code on the physical UR5.


## v1.8.1 correction: ineligible shortest-path bias

The v1.8 candidate search calculated its path-length ratio against the shortest
*generated* path. If that path failed the approach-to-obstacle test, every
longer but otherwise acceptable path could be rejected as a detour. v1.8.1
calculates that reference from only paths passing ALL original absolute
FK-origin clearance and early-escape gates. The 4x relative cap and 6.5rad
absolute limit remain; MoveIt sampled collision checks, TCP Z>=0 constraint,
Servo monitor, and v1.8 optimization checks remain unchanged. This is mock only.

Expect `shortest-generated=...` and `shortest-clearance-qualified=...` in log.
Long but passing paths may be chosen if all short ones fail; optimization then
tries to shorten them without violating the same checks.
