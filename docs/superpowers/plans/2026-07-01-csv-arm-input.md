# CSV Arm Angle Input Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Load pre-computed joint-angle CSV trajectories (e.g. GMR retargeting output) so they can be previewed in the existing MuJoCo viewer and exported to the existing gesture JSON format for real-robot replay — with no changes to `gesture_replay.cpp`, `main.py`, or the WebSocket protocol.

**Architecture:** One new shared module `gesture_joint/csv_loader.py` (read → validate → clip to URDF limits → return `list[(t, JointAngles)]`), consumed by (1) a new `--csv` branch in the existing `sim/joint_sim.py` for wall-clock-synced MuJoCo preview, and (2) a new standalone `csv_to_gesture.py` script that reuses the existing `recording_export.py` helpers to produce byte-compatible gesture JSON.

**Tech Stack:** Python 3.13, `csv` (stdlib), `yaml` (PyYAML, already a dependency), `pytest`, existing `gesture_joint.joint_mapper.JointAngles` dataclass, existing `gesture_joint.recording_export` helpers, existing `mujoco` viewer loop in `sim/joint_sim.py`.

---

## Spec reference

Full design: `docs/superpowers/specs/2026-07-01-csv-arm-input-design.md`

## Full file list

- Create: `gesture_joint/csv_loader.py`
- Create: `tests/test_csv_loader.py`
- Modify: `sim/joint_sim.py` (add `--csv` flag + `run_csv()` function)
- Create: `csv_to_gesture.py` (repo root)

---

### Task 1: `csv_loader.load_csv()` — happy path

**Files:**
- Create: `gesture_joint/csv_loader.py`
- Test: `tests/test_csv_loader.py`

Exact URDF limits (from `gesture_joint/configs/joint_limits.yaml`, `urdf_min`/`urdf_max` keys — verified by reading the file directly):

| joint | urdf_min | urdf_max |
|---|---|---|
| l_shoulder_pitch | -3.316 | 1.22 |
| l_shoulder_roll | -1.74 | 1.57 |
| l_elbow_pitch | -2.27 | 2.27 |
| l_elbow_yaw | -2.44 | 0.0 |
| r_shoulder_pitch | -3.316 | 1.22 |
| r_shoulder_roll | -1.57 | 1.74 |
| r_elbow_pitch | -2.27 | 2.27 |
| r_elbow_yaw | 0.0 | 2.44 |

- [ ] **Step 1: Write the failing test**

Create `tests/test_csv_loader.py`:

```python
import sys, os
sys.path.insert(0, '..')
import pytest
from gesture_joint.csv_loader import load_csv
from gesture_joint.joint_mapper import JointAngles

_HEADER = ("t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,"
           "r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch,r_elbow_yaw")


def _write_csv(tmp_path, lines: list[str]) -> str:
    p = tmp_path / "test.csv"
    p.write_text("\n".join([_HEADER] + lines) + "\n")
    return str(p)


def test_load_valid_csv_returns_frames(tmp_path):
    path = _write_csv(tmp_path, [
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8",
        "0.1,0.11,0.21,0.31,0.41,0.51,0.61,0.71,0.81",
    ])

    frames = load_csv(path)

    assert len(frames) == 2
    t0, angles0 = frames[0]
    assert t0 == pytest.approx(0.0)
    assert isinstance(angles0, JointAngles)
    assert angles0.valid is True
    assert angles0.l_shoulder_pitch == pytest.approx(0.1)
    assert angles0.r_elbow_yaw == pytest.approx(0.8)
    t1, angles1 = frames[1]
    assert t1 == pytest.approx(0.1)
    assert angles1.l_shoulder_pitch == pytest.approx(0.11)
```

- [ ] **Step 2: Run test to verify it fails**

Run: `python3 -m pytest tests/test_csv_loader.py::test_load_valid_csv_returns_frames -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'gesture_joint.csv_loader'`

- [ ] **Step 3: Write minimal implementation**

Create `gesture_joint/csv_loader.py`:

```python
"""Load pre-computed joint-angle trajectories from CSV.

Input CSV must have a header row with these 9 columns (order-independent,
extra columns ignored): t, l_shoulder_pitch, l_shoulder_roll, l_elbow_pitch,
l_elbow_yaw, r_shoulder_pitch, r_shoulder_roll, r_elbow_pitch, r_elbow_yaw.

Angles are clipped to [urdf_min, urdf_max] from joint_limits.yaml — the same
bounds gesture_replay.cpp enforces via kArmLimits, not the tighter
safe_min/safe_max (those exist to tame live MediaPipe jitter and would
needlessly distort an already-smooth offline trajectory).
"""
from __future__ import annotations
import csv as csv_module

import yaml

from .joint_mapper import JointAngles

REQUIRED_COLUMNS = [
    "t", "l_shoulder_pitch", "l_shoulder_roll", "l_elbow_pitch", "l_elbow_yaw",
    "r_shoulder_pitch", "r_shoulder_roll", "r_elbow_pitch", "r_elbow_yaw",
]
_JOINT_COLUMNS = REQUIRED_COLUMNS[1:]


def load_csv(path: str, limits_path: str = 'gesture_joint/configs/joint_limits.yaml'
             ) -> list[tuple[float, JointAngles]]:
    with open(limits_path) as f:
        limits = yaml.safe_load(f)['joints']

    with open(path, newline='') as f:
        reader = csv_module.DictReader(f)
        fieldnames = reader.fieldnames or []
        missing = [c for c in REQUIRED_COLUMNS if c not in fieldnames]
        if missing:
            raise ValueError(f"CSV missing required columns: {missing}")

        rows = list(reader)

    if not rows:
        raise ValueError(f"CSV has no data rows: {path}")

    frames: list[tuple[float, JointAngles]] = []
    prev_t = None
    for row_num, row in enumerate(rows, start=1):
        try:
            t = float(row['t'])
            values = {col: float(row[col]) for col in _JOINT_COLUMNS}
        except (ValueError, TypeError) as e:
            raise ValueError(f"CSV row {row_num}: could not parse float value ({e})")

        if prev_t is not None and t <= prev_t:
            raise ValueError(
                f"CSV row {row_num}: t={t} is not strictly increasing "
                f"(previous t={prev_t})")
        prev_t = t

        clipped = {}
        for col in _JOINT_COLUMNS:
            lo = limits[col]['urdf_min']
            hi = limits[col]['urdf_max']
            clipped[col] = max(lo, min(hi, values[col]))

        frames.append((t, JointAngles(valid=True, **clipped)))

    return frames
```

- [ ] **Step 4: Run test to verify it passes**

Run: `python3 -m pytest tests/test_csv_loader.py::test_load_valid_csv_returns_frames -v`
Expected: PASS

- [ ] **Step 5: Commit**

```bash
git add gesture_joint/csv_loader.py tests/test_csv_loader.py
git commit -m "feat: add CSV loader for pre-computed joint angle trajectories"
```

---

### Task 2: Validation errors — missing columns, empty file, non-increasing t

**Files:**
- Modify: `tests/test_csv_loader.py`
- Modify: `gesture_joint/csv_loader.py` (already handles these — this task proves it)

- [ ] **Step 1: Write the failing tests**

Append to `tests/test_csv_loader.py`:

```python
def test_missing_column_raises_value_error(tmp_path):
    p = tmp_path / "bad.csv"
    p.write_text(
        "t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,"
        "r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch\n"  # missing r_elbow_yaw
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7\n"
    )

    with pytest.raises(ValueError, match="r_elbow_yaw"):
        load_csv(str(p))


def test_empty_file_raises_value_error(tmp_path):
    path = _write_csv(tmp_path, [])

    with pytest.raises(ValueError, match="no data rows"):
        load_csv(path)


def test_non_increasing_t_raises_value_error(tmp_path):
    path = _write_csv(tmp_path, [
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8",
        "0.0,0.11,0.21,0.31,0.41,0.51,0.61,0.71,0.81",  # same t as row 1
    ])

    with pytest.raises(ValueError, match="not strictly increasing"):
        load_csv(path)


def test_non_numeric_value_raises_value_error(tmp_path):
    path = _write_csv(tmp_path, [
        "0.0,not_a_number,0.2,0.3,0.4,0.5,0.6,0.7,0.8",
    ])

    with pytest.raises(ValueError, match="row 1"):
        load_csv(path)


def test_extra_column_is_ignored(tmp_path):
    p = tmp_path / "extra.csv"
    p.write_text(
        _HEADER + ",head_yaw\n"
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8,0.05\n"
    )

    frames = load_csv(str(p))

    assert len(frames) == 1
    assert frames[0][1].l_shoulder_pitch == pytest.approx(0.1)
```

- [ ] **Step 2: Run tests to verify current behavior**

Run: `python3 -m pytest tests/test_csv_loader.py -v`
Expected: All 5 new tests PASS immediately — Task 1's implementation already handles every
case (`DictReader` ignores extra columns by default, missing-column check runs before parsing,
empty-rows check runs before the loop, the `t <=` check catches equal values, and the `try/except`
around `float()` catches non-numeric values). This task exists to lock in that behavior with
explicit tests, not to add new code.

If any test fails, fix `gesture_joint/csv_loader.py` to match the spec in
`docs/superpowers/specs/2026-07-01-csv-arm-input-design.md` before proceeding.

- [ ] **Step 3: Commit**

```bash
git add tests/test_csv_loader.py
git commit -m "test: cover csv_loader validation errors and extra-column handling"
```

---

### Task 3: Clipping to URDF limits

**Files:**
- Modify: `tests/test_csv_loader.py`

- [ ] **Step 1: Write the failing test**

Append to `tests/test_csv_loader.py`:

```python
def test_values_beyond_urdf_limits_are_clipped(tmp_path):
    # l_elbow_yaw urdf range is [-2.44, 0.0] — feed values far outside both ends
    path = _write_csv(tmp_path, [
        "0.0,0.0,0.0,0.0,-99.0,0.0,0.0,0.0,99.0",
    ])

    frames = load_csv(path)

    _, angles = frames[0]
    assert angles.l_elbow_yaw == pytest.approx(-2.44)
    assert angles.r_elbow_yaw == pytest.approx(2.44)


def test_values_within_urdf_limits_pass_through_unchanged(tmp_path):
    path = _write_csv(tmp_path, [
        "0.0,-3.316,-1.74,-2.27,-2.44,1.22,1.74,2.27,2.44",
    ])

    frames = load_csv(path)

    _, angles = frames[0]
    assert angles.l_shoulder_pitch == pytest.approx(-3.316)
    assert angles.r_elbow_yaw == pytest.approx(2.44)
```

- [ ] **Step 2: Run test to verify it passes**

Run: `python3 -m pytest tests/test_csv_loader.py -v`
Expected: All tests PASS (Task 1's clip logic already handles this — same rationale as Task 2).

- [ ] **Step 3: Run full test file to confirm no regressions**

Run: `python3 -m pytest tests/test_csv_loader.py -v`
Expected: 9 passed (2 from Task 1 + 5 from Task 2 + 2 from Task 3)

- [ ] **Step 4: Commit**

```bash
git add tests/test_csv_loader.py
git commit -m "test: cover csv_loader URDF limit clipping"
```

---

### Task 4: `--csv` preview mode in `sim/joint_sim.py`

**Files:**
- Modify: `sim/joint_sim.py`

Current relevant structure (verified by reading the file):
- Line 17-20: `XML_PATH` computed from `os.path.dirname(__file__)`
- Line 25-39: `angles_to_mujoco(model, data, angles)` — existing, reused as-is
- Line 112-117: `parse_args()` — argparse setup, currently has `--input`, `--demo`, `--crop-region`
- Line 120-128: `__main__` block dispatches to `run_demo(args)` or `run(args)`

- [ ] **Step 1: Add `--csv` flag to `parse_args()`**

In `sim/joint_sim.py`, modify `parse_args()` (currently at line 112-117):

```python
def parse_args():
    p = argparse.ArgumentParser(description="K1 Joint Simulation")
    p.add_argument('--input',       default=None)
    p.add_argument('--demo',        action='store_true')
    p.add_argument('--csv',         default=None,
                    help='Path to CSV with pre-computed joint angles (t + 8 arm joints)')
    p.add_argument('--crop-region', default=None, dest='crop_region')
    return p.parse_args()
```

- [ ] **Step 2: Add `run_csv()` function**

In `sim/joint_sim.py`, add this function after `run_demo()` (which currently ends at line 109,
just before `def parse_args():`):

```python
def run_csv(args: argparse.Namespace) -> None:
    """Preview a pre-computed joint-angle CSV trajectory in MuJoCo, paced to real time."""
    from gesture_joint.csv_loader import load_csv

    frames = load_csv(args.csv)
    print(f"[sim] Loaded {len(frames)} frames from {args.csv}, "
          f"duration={frames[-1][0]:.1f}s")

    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data  = mujoco.MjData(model)
    angles_to_mujoco(model, data, JointAngles(valid=True))

    start = time.monotonic()
    idx = 0
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running() and idx < len(frames):
            target_t, angles = frames[idx]
            elapsed = time.monotonic() - start
            if elapsed < target_t:
                time.sleep(target_t - elapsed)
            angles_to_mujoco(model, data, angles)
            viewer.sync()
            if idx % 30 == 0:
                print(f"[sim] frame {idx}/{len(frames)}  t={target_t:.2f}s")
            idx += 1
    print("[sim] CSV playback done.")
```

This needs `JointAngles` imported — check the existing import at line 13
(`from gesture_joint.joint_mapper import JointMapper, JointAngles`) already covers it, so no
new import line is needed.

- [ ] **Step 3: Wire `--csv` into the `__main__` dispatch**

Modify the `__main__` block (currently lines 120-128):

```python
if __name__ == '__main__':
    args = parse_args()
    try:
        if args.demo:    run_demo(args)
        elif args.csv:   run_csv(args)
        elif args.input: run(args)
        else: print("Dùng --demo, --csv <file.csv>, hoặc --input <webcam|video.mp4>")
    except KeyboardInterrupt:
        print("\n[sim] Stopped.")
    import os as _os; _os._exit(0)
```

- [ ] **Step 4: Manual smoke test**

Create a tiny throwaway CSV to verify the flag works end-to-end (requires `mujoco` and the K1
XML asset to be present, per existing `sim/joint_sim.py` requirements documented in `CLAUDE.md`):

```bash
cat > /tmp/smoke_test.csv << 'EOF'
t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch,r_elbow_yaw
0.0,0.0,-1.57,0.0,0.0,0.0,1.57,0.0,0.0
0.5,0.3,-1.2,0.5,-0.5,0.3,1.2,0.5,0.5
1.0,0.0,-1.57,0.0,0.0,0.0,1.57,0.0,0.0
EOF
python3 sim/joint_sim.py --csv /tmp/smoke_test.csv
```

Expected: MuJoCo viewer opens, arms move through the 3 poses over ~1 second, console prints
`[sim] Loaded 3 frames from /tmp/smoke_test.csv, duration=1.0s` then `[sim] CSV playback done.`
after the viewer window is closed or the trajectory finishes. Close the viewer window to exit.

- [ ] **Step 5: Commit**

```bash
git add sim/joint_sim.py
git commit -m "feat: add --csv flag to sim/joint_sim.py for trajectory preview"
```

---

### Task 5: `csv_to_gesture.py` export script

**Files:**
- Create: `csv_to_gesture.py`
- Test: `tests/test_csv_to_gesture.py`

Reused helpers (verified by reading `gesture_joint/recording_export.py`):
- `angles_to_frame(t: float, angles: JointAngles) -> dict` — returns `{"t": ..., "angles": {...}}`
- `frames_to_recording(frames: list[dict]) -> dict` — returns `{"metadata": {...}, "frames": [...]}`

- [ ] **Step 1: Write the failing test**

Create `tests/test_csv_to_gesture.py`:

```python
import sys, os, json
sys.path.insert(0, '..')
import pytest
from csv_to_gesture import convert

_HEADER = ("t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,"
           "r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch,r_elbow_yaw")


def test_convert_writes_valid_gesture_json(tmp_path):
    csv_path = tmp_path / "in.csv"
    csv_path.write_text(
        _HEADER + "\n"
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8\n"
        "0.1,0.11,0.21,0.31,0.41,0.51,0.61,0.71,0.81\n"
    )
    out_path = tmp_path / "out.json"

    convert(str(csv_path), str(out_path))

    assert out_path.exists()
    data = json.loads(out_path.read_text())
    assert data["metadata"]["frame_count"] == 2
    assert data["metadata"]["duration_s"] == pytest.approx(0.1)
    assert len(data["frames"]) == 2
    assert data["frames"][0]["angles"]["l_shoulder_pitch"] == pytest.approx(0.1)
    assert data["frames"][1]["t"] == pytest.approx(0.1)


def test_convert_overwrites_existing_output(tmp_path):
    csv_path = tmp_path / "in.csv"
    csv_path.write_text(_HEADER + "\n0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8\n")
    out_path = tmp_path / "out.json"
    out_path.write_text('{"old": "data"}')

    convert(str(csv_path), str(out_path))

    data = json.loads(out_path.read_text())
    assert "old" not in data
    assert data["metadata"]["frame_count"] == 1
```

- [ ] **Step 2: Run test to verify it fails**

Run: `python3 -m pytest tests/test_csv_to_gesture.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'csv_to_gesture'`

- [ ] **Step 3: Write minimal implementation**

Create `csv_to_gesture.py` in the repo root (next to `demo_joint.py`, `demo_launcher.py`):

```python
"""Convert a pre-computed joint-angle CSV trajectory into gesture JSON,
ready to upload via the Web UI or replay through gesture_replay.cpp on the robot.

Usage:
    python csv_to_gesture.py --input path/to/arms.csv
    python csv_to_gesture.py --input path/to/arms.csv --output recordings/custom_name.json
"""
from __future__ import annotations
import argparse
import json
import os

from gesture_joint.csv_loader import load_csv
from gesture_joint.recording_export import angles_to_frame, frames_to_recording


def convert(input_csv: str, output_json: str) -> dict:
    frames_raw = load_csv(input_csv)
    frames = [angles_to_frame(t, angles) for t, angles in frames_raw]
    recording = frames_to_recording(frames)

    os.makedirs(os.path.dirname(output_json) or '.', exist_ok=True)
    with open(output_json, 'w') as f:
        json.dump(recording, f, ensure_ascii=False)

    return recording


def _default_output_path(input_csv: str) -> str:
    stem = os.path.splitext(os.path.basename(input_csv))[0]
    return os.path.join('recordings', f'{stem}.json')


def main():
    p = argparse.ArgumentParser(description="Convert joint-angle CSV to gesture JSON")
    p.add_argument('--input',  required=True, help='Path to input CSV')
    p.add_argument('--output', default=None,
                   help='Path to output JSON (default: recordings/<input_stem>.json)')
    args = p.parse_args()

    output_path = args.output or _default_output_path(args.input)
    recording = convert(args.input, output_path)

    meta = recording['metadata']
    print(f"[csv_to_gesture] {meta['frame_count']} frames, "
          f"{meta['duration_s']:.1f}s -> {output_path}")


if __name__ == '__main__':
    main()
```

- [ ] **Step 4: Run test to verify it passes**

Run: `python3 -m pytest tests/test_csv_to_gesture.py -v`
Expected: PASS (2 tests)

- [ ] **Step 5: Manual smoke test of the CLI**

```bash
cat > /tmp/smoke_test.csv << 'EOF'
t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch,r_elbow_yaw
0.0,0.0,-1.57,0.0,0.0,0.0,1.57,0.0,0.0
0.5,0.3,-1.2,0.5,-0.5,0.3,1.2,0.5,0.5
1.0,0.0,-1.57,0.0,0.0,0.0,1.57,0.0,0.0
EOF
python3 csv_to_gesture.py --input /tmp/smoke_test.csv --output /tmp/smoke_test_out.json
cat /tmp/smoke_test_out.json
```

Expected: console prints `[csv_to_gesture] 3 frames, 1.0s -> /tmp/smoke_test_out.json`, and the
JSON file contains `"metadata"` with `frame_count: 3` and `"frames"` with 3 entries matching the
gesture JSON format documented in `CLAUDE.md`.

- [ ] **Step 6: Commit**

```bash
git add csv_to_gesture.py tests/test_csv_to_gesture.py
git commit -m "feat: add csv_to_gesture.py to export CSV trajectories as gesture JSON"
```

---

### Task 6: Full regression pass + CLAUDE.md update

**Files:**
- Modify: `CLAUDE.md`

- [ ] **Step 1: Run the full test suite**

Run: `python3 -m pytest tests/ -v`
Expected: All tests pass, including the pre-existing 5 test files plus the new
`test_csv_loader.py` and `test_csv_to_gesture.py`.

- [ ] **Step 2: Add CSV workflow to `CLAUDE.md`**

In `CLAUDE.md`, after the existing `### Run MuJoCo sim` section (which documents
`python sim/joint_sim.py --demo` and `--input`), add:

```markdown
### Preview / convert pre-computed joint-angle CSV (e.g. GMR retargeting output)
```bash
# Preview in MuJoCo before trusting the trajectory
python sim/joint_sim.py --csv path/to/arms.csv

# Export to gesture JSON for real-robot replay (existing upload/replay path, unchanged)
python csv_to_gesture.py --input path/to/arms.csv --output recordings/arms.json
```
CSV must have a header row with exactly: `t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch,r_elbow_yaw` (extra columns ignored). Values are clipped to `urdf_min`/`urdf_max` from `joint_limits.yaml` — the same bounds `gesture_replay.cpp` enforces, not the tighter `safe_min`/`safe_max` used to tame live MediaPipe jitter. See `gesture_joint/csv_loader.py` and `docs/superpowers/specs/2026-07-01-csv-arm-input-design.md`.
```

- [ ] **Step 3: Commit**

```bash
git add CLAUDE.md
git commit -m "docs: document CSV preview/export workflow in CLAUDE.md"
```

---

## Self-Review Notes

- **Spec coverage:** Goal (preview + export) → Tasks 4, 5. Non-goals (no resampling, no head
  joints, no C++ changes, no velocity smoothing) → none of the tasks touch `gesture_replay.cpp`,
  resampling, or head columns, confirming compliance. Input format validation → Task 1-2. Clipping
  → Task 1, 3. Error handling → Task 2. Testing → Tasks 1-3, 5. Example end-to-end flow → Task 4
  step 4 and Task 5 step 5 are the manual verification of that exact flow.
- **Placeholder scan:** No TBD/TODO; every step has complete, runnable code.
- **Type consistency:** `load_csv()` signature (`path: str, limits_path: str = ...`) is identical
  everywhere it's called (Task 4's `run_csv`, Task 5's `convert`). `JointAngles(valid=True, **clipped)`
  field names match `_JOINT_COLUMNS`, which match `REQUIRED_COLUMNS[1:]`, which match the header
  used in every test fixture and the CLAUDE.md doc — checked against the actual dataclass fields
  in `gesture_joint/joint_mapper.py` (`l_shoulder_pitch, l_shoulder_roll, l_elbow_pitch, l_elbow_yaw,
  r_shoulder_pitch, r_shoulder_roll, r_elbow_pitch, r_elbow_yaw, valid`).
