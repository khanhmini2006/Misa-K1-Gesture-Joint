# CSV Arm Angle Input — Design Spec

**Date:** 2026-07-01
**Project:** Misa-K1-Gesture-Joint
**Status:** Approved

---

## Goal

Load pre-computed joint-angle trajectories from CSV (e.g. output of GMR retargeting from
`GMR-Booster/`) so they can be:
1. **Previewed** in the existing MuJoCo viewer (`sim/joint_sim.py`) before trusting them, and
2. **Exported** to the existing gesture JSON format so they can be replayed on the real robot
   through the existing `gesture_replay.cpp` / Web UI path — no new robot-side code.

This is purely a new *input source* for data that already has joint angles computed (by an
external retargeting pipeline). It does not touch MediaPipe, `JointMapper`, or any live-camera
code path.

---

## Non-goals

- No resampling / FPS normalization — CSV `t` column is used as-is.
- No head joint support — matches `gesture_replay.cpp`, which only understands the 8 arm joints.
- No changes to `gesture_replay.cpp`, `main.py`, or the WebSocket protocol — exported JSON is
  byte-compatible with what `demo_joint.py`/`demo_launcher.py` already produce, so it flows
  through the existing upload/replay path unmodified.
- No velocity/spline smoothing of the clipped trajectory. `gesture_replay.cpp` already owns
  velocity safety (`ClampVelocity`, adaptive PD) at replay time; this feature only prepares the
  position trajectory.

---

## Input format

CSV with a header row and exactly these 9 columns (order does not matter, names must match):

```
t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch,r_elbow_yaw
```

- `t`: absolute time in seconds, strictly increasing row-to-row.
- 8 joint columns: radians, same names/order as `JointAngles` and the gesture JSON `angles` dict.
- Extra columns beyond the required 9 (e.g. a `head_yaw` column) are ignored, not rejected.

Example (verified against `/home/tdkhanh/Desktop/GMR-Booster/cmw-tiktok/k1_arms.csv`, 812 rows,
~30fps, ~27s duration).

---

## Architecture

```
gesture_joint/csv_loader.py                    ← new, shared by both entry points
    load_csv(path: str) -> list[tuple[float, JointAngles]]
        1. Read header, verify all 9 required columns present
           → ValueError listing missing columns if not
        2. Verify at least one data row
           → ValueError if file has header only / is empty
        3. Parse each row: t as float, 8 angles as float
           → ValueError on parse failure (NaN, non-numeric), citing the data
             row number (1-based, header excluded — i.e. the first data row is
             row 1) to match line numbers a user would count in a spreadsheet
        4. Verify t strictly increasing
           → ValueError at first violation, same 1-based data-row numbering
        5. Clip each angle to [urdf_min, urdf_max] from joint_limits.yaml
           (same bounds gesture_replay.cpp enforces via kArmLimits — not the
           tighter safe_min/safe_max, which exist to tame live MediaPipe jitter
           and would needlessly distort an already-smooth offline trajectory)
        6. Return list of (t, JointAngles(valid=True, ...))

sim/joint_sim.py                               ← new --csv branch, existing file
    New CLI flag: --csv PATH
    New function: run_csv(args)
        - load_csv(args.csv)
        - reuse existing angles_to_mujoco() unchanged
        - playback loop: wall-clock synced to each row's t (matches how
          InputSource paces non-webcam video via speed/fps today), so motion
          speed in the viewer matches the source trajectory
        - Ctrl+C / closing viewer stops cleanly (existing pattern in this file)

csv_to_gesture.py                              ← new file, repo root
                                                  (sits next to demo_joint.py, demo_launcher.py)
    CLI: python csv_to_gesture.py --input input.csv [--output output.json]
        - load_csv(input.csv)
        - reuse gesture_joint/recording_export.py unchanged:
          angles_to_frame(t, angles) per row → frames_to_recording(frames)
        - default output path: recordings/<input_stem>.json
        - overwrites output path silently if it already exists (matches
          demo_launcher.py's export-to-recordings/ behavior — no existing
          script in this repo prompts before overwrite)
        - prints frame count + duration on success
```

**Why a shared loader module instead of duplicating logic in each entry point:** both consumers
need the identical read → validate → clip sequence. Splitting it out once means the clip bounds
and validation rules can't drift between the preview path and the export path.

---

## Error handling

All failures raise `ValueError` with a specific, actionable message (missing column names, row
number, etc.) and stop immediately — no silent skipping or defaulting of bad rows. This matches
the existing repo convention (`LoadGesture` in `gesture_replay.cpp` throws `std::runtime_error`
on bad input rather than trying to recover).

---

## Testing

New `tests/test_csv_loader.py`, following the existing AAA pattern used elsewhere in `tests/`:

- Valid small CSV (written inline in the test, 3-5 rows) → correct frame count, correct fields
- Missing one required column → `ValueError`
- Value beyond `urdf_min`/`urdf_max` → clipped to the boundary exactly
- Non-increasing `t` → `ValueError`
- Empty file (header only) → `ValueError`

The 812-row example file lives outside this repo (`GMR-Booster/`) and is not used as test
fixture data — tests use small inline CSVs only.

---

## Example end-to-end flow (manual verification)

```bash
# 1. Preview in MuJoCo before trusting the trajectory
python sim/joint_sim.py --csv /path/to/k1_arms.csv

# 2. Export to gesture JSON
python csv_to_gesture.py --input /path/to/k1_arms.csv --output recordings/k1_arms.json

# 3. Replay on real robot — existing path, unchanged
#    Upload recordings/k1_arms.json via Web UI drag-drop, or:
scp recordings/k1_arms.json booster@misa-k1.local:/home/booster/gesture_json/
#    then Run via Web UI as usual
```
