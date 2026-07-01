"""MuJoCo simulation với joint angles trực tiếp — không cần IK.

Usage:
    python sim/joint_sim.py --demo
    python sim/joint_sim.py --input video.mp4
"""
from __future__ import annotations
import argparse, math, os, sys, time
import cv2, numpy as np, mujoco, mujoco.viewer

sys.path.insert(0, os.path.dirname(__file__) + '/..')
from gesture_joint.pose_estimator import PoseEstimator
from gesture_joint.joint_mapper import JointMapper, JointAngles
from gesture_joint.one_euro_filter import MultiJointFilter
from sim.input_source import InputSource

CFG_DIR = os.path.join(os.path.dirname(__file__), '..', 'gesture_joint', 'configs')
XML_PATH = os.path.abspath(os.path.join(
    os.path.dirname(__file__), '..', '..',
    'booster_assets', 'robots', 'K1', 'K1_22dof.xml'))

LEGS_HOME = [-0.1745,0.0,0.0,0.3491,-0.1745,0.0,-0.1745,0.0,0.0,0.3491,-0.1745,0.0]


def angles_to_mujoco(model, data, angles: JointAngles):
    """Feed JointAngles trực tiếp vào MuJoCo — joint i → mj_idx i+1 (freejoint offset)."""
    mapping = {
        0: 0.0,                     1: 0.0,
        2: angles.l_shoulder_pitch, 3: angles.l_shoulder_roll,
        4: angles.l_elbow_pitch,    5: angles.l_elbow_yaw,
        6: angles.r_shoulder_pitch, 7: angles.r_shoulder_roll,
        8: angles.r_elbow_pitch,    9: angles.r_elbow_yaw,
    }
    for joint_idx, val in mapping.items():
        mj_idx = joint_idx + 1
        data.qpos[model.jnt_qposadr[mj_idx]] = val
    for i, v in enumerate(LEGS_HOME):
        data.qpos[model.jnt_qposadr[i + 11]] = v
    mujoco.mj_forward(model, data)


def run(args: argparse.Namespace) -> None:
    mapper = JointMapper.from_config(
        os.path.join(CFG_DIR, 'joint_limits.yaml'),
        os.path.join(CFG_DIR, 'mapper_params.yaml'))
    filt   = MultiJointFilter.from_config(
        os.path.join(CFG_DIR, 'joint_limits.yaml'),
        os.path.join(CFG_DIR, 'mapper_params.yaml'))
    est    = PoseEstimator(input_width=480, input_height=480)
    model  = mujoco.MjModel.from_xml_path(XML_PATH)
    data   = mujoco.MjData(model)
    angles_to_mujoco(model, data, JointAngles(valid=True))

    cr = None
    if hasattr(args, 'crop_region') and args.crop_region:
        parts = args.crop_region.split(',')
        cr = (float(parts[0]), float(parts[1]))

    ts = 0
    with mujoco.viewer.launch_passive(model, data) as viewer, \
         InputSource(args.input, crop_region=cr) as src:
        for frame in src:
            if not viewer.is_running(): break
            t0   = time.monotonic()
            pose = est.process(frame.bgr)
            raw  = mapper.compute(pose)
            ts  += 33
            smooth = filt.update(raw, timestamp=ts * 0.001)
            angles_to_mujoco(model, data, smooth)
            viewer.sync()

            if frame.frame_idx % 30 == 0:
                print(f"[sim] #{frame.frame_idx:4d} "
                      f"{'OK' if pose.valid else '--'} | "
                      f"L roll={smooth.l_shoulder_roll:+.2f} "
                      f"pitch={smooth.l_shoulder_pitch:+.2f} "
                      f"elbow={smooth.l_elbow_pitch:+.2f} | "
                      f"{(time.monotonic()-t0)*1000:.0f}ms")

            if not src.is_webcam:
                rem = 1/src.fps - (time.monotonic()-t0)
                if rem > 0: time.sleep(rem)
    est.close()


def run_demo(args: argparse.Namespace) -> None:
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data  = mujoco.MjData(model)
    angles_to_mujoco(model, data, JointAngles(valid=True))
    print("[sim] DEMO — đóng MuJoCo viewer để dừng")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        t = 0.0; step = 0
        while viewer.is_running():
            a = JointAngles(
                l_shoulder_pitch=0.4*math.sin(t),
                l_shoulder_roll=-1.57+0.6*abs(math.sin(t*0.7)),
                l_elbow_pitch=0.8+0.6*abs(math.sin(t*1.2)),
                r_shoulder_pitch=0.4*math.sin(t+math.pi),
                r_shoulder_roll=1.57-0.6*abs(math.sin(t*0.7)),
                r_elbow_pitch=0.8+0.6*abs(math.sin(t*1.2+math.pi)),
                valid=True,
            )
            angles_to_mujoco(model, data, a)
            viewer.sync()
            t += 0.02; step += 1
            if step % 100 == 0:
                print(f"[sim] step {step} | L_roll={a.l_shoulder_roll:+.2f} "
                      f"L_elbow={a.l_elbow_pitch:+.2f}")
            time.sleep(0.02)


def run_csv(args: argparse.Namespace) -> None:
    """Preview a pre-computed joint-angle CSV trajectory in MuJoCo, paced to real time."""
    from gesture_joint.csv_loader import load_csv

    frames = load_csv(args.csv)
    print(f"[sim] Loaded {len(frames)} frames from {args.csv}, "
          f"duration={frames[-1][0]:.1f}s")

    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data  = mujoco.MjData(model)
    angles_to_mujoco(model, data, JointAngles(valid=True))

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start = time.monotonic()
        idx = 0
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


def parse_args():
    p = argparse.ArgumentParser(description="K1 Joint Simulation")
    p.add_argument('--input',       default=None)
    p.add_argument('--demo',        action='store_true')
    p.add_argument('--csv',         default=None,
                    help='Path to CSV with pre-computed joint angles (t + 8 arm joints)')
    p.add_argument('--crop-region', default=None, dest='crop_region')
    return p.parse_args()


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
