# Misa-K1-Gesture-Joint

Gesture imitation + replay system for Booster K1 robot arms.

## Structure

```
├── gesture_replay/     # C++ binary: replay JSON → DDS arm commands
├── gesture_joint/      # Pipeline: camera → MediaPipe → IK → arm control
├── frontend/           # Svelte web UI for replay
├── static/             # Built frontend (deployed to robot)
├── sim/                # MuJoCo simulation
├── tests/              # Unit tests
├── recordings/         # Gesture JSON files (gitignored)
├── data/               # Training data
├── docs/               # Specs & plans
├── main.py             # FastAPI server (port 8081)
├── gesture_runner.py   # Spawns gesture_replay binary
├── deploy_gesture_ui.sh# One-command deploy to robot
├── demo_joint.py       # Demo: joint-based gesture pipeline
└── demo_launcher.py    # Demo launcher
```

## Quick Start

```bash
# Deploy to robot
bash deploy_gesture_ui.sh

# Open UI
open http://misa-k1.local:8081
```
