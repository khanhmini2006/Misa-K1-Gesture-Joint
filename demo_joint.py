"""Gesture Imitation Joint Demo — Camera + MuJoCo.

Two windows:
  1. Camera feed + skeleton + joint panel (OpenCV)
  2. K1 MuJoCo robot moving via joint angles

Pipeline: Mapper -> OneEuro Filter -> Safety check -> JointController

Controls: Q=quit
"""
from __future__ import annotations
import math, os, sys, time
import cv2, numpy as np, mujoco, mujoco.viewer
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision
from mediapipe.tasks.python.vision import PoseLandmark as LM

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gesture_joint.joint_mapper import JointMapper, JointAngles
from gesture_joint.one_euro_filter import MultiJointFilter
from gesture_joint.arm_controller import JointController
from gesture_joint.feedback_controller import (
    FeedbackController, FeedbackControllerDryRun,
    FAULT_NONE, FAULT_OVERHEAT, FAULT_FALL, FAULT_TORQUE,
)
from sim.joint_sim import angles_to_mujoco, XML_PATH
from sim.input_source import InputSource

CFG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gesture_joint', 'configs')

SKEL = [
    (LM.LEFT_SHOULDER, LM.RIGHT_SHOULDER),
    (LM.LEFT_SHOULDER, LM.LEFT_ELBOW),
    (LM.LEFT_ELBOW,    LM.LEFT_WRIST),
    (LM.RIGHT_SHOULDER, LM.RIGHT_ELBOW),
    (LM.RIGHT_ELBOW,   LM.RIGHT_WRIST),
    (LM.NOSE,          LM.LEFT_EAR),
    (LM.NOSE,          LM.RIGHT_EAR),
]

# Joint index -> display name (short)
JOINT_NAMES = {
    2: "L Shoulder Pitch",
    3: "L Shoulder Roll",
    4: "L Elbow Pitch",
    5: "L Elbow Yaw",
    6: "R Shoulder Pitch",
    7: "R Shoulder Roll",
    8: "R Elbow Pitch",
    9: "R Elbow Yaw",
}


def draw_skeleton(frame, lm2d):
    h, w = frame.shape[:2]
    for a, b in SKEL:
        ai, bi = int(a), int(b)
        if ai in lm2d and bi in lm2d:
            cv2.line(frame,
                     (int(lm2d[ai][0]*w), int(lm2d[ai][1]*h)),
                     (int(lm2d[bi][0]*w), int(lm2d[bi][1]*h)),
                     (80, 220, 80), 2)
    for i, (nx, ny) in lm2d.items():
        c = (60,200,220) if i in (int(LM.LEFT_WRIST), int(LM.RIGHT_WRIST)) else (80,220,80)
        cv2.circle(frame, (int(nx*w), int(ny*h)), 4, c, -1)


def angles_to_cmd_dict(angles: JointAngles) -> dict:
    """Convert JointAngles to {joint_idx: rad} dict for FeedbackController."""
    return {
        2: angles.l_shoulder_pitch, 3: angles.l_shoulder_roll,
        4: angles.l_elbow_pitch,    5: angles.l_elbow_yaw,
        6: angles.r_shoulder_pitch, 7: angles.r_shoulder_roll,
        8: angles.r_elbow_pitch,    9: angles.r_elbow_yaw,
    }


def draw_feedback_panel(commanded: JointAngles,
                        actual_q: dict,
                        fault: str,
                        fps: float, pose_ok: bool, det_rate: float,
                        panel_h: int,
                        rec_active: bool = False,
                        rec_frames: int = 0) -> np.ndarray:
    pw = 500
    p  = np.full((panel_h, pw, 3), (20, 20, 30), dtype=np.uint8)

    def txt(s, x, y, c=(240,240,240), sc=0.42, th=1):
        cv2.putText(p, s, (x,y), cv2.FONT_HERSHEY_SIMPLEX, sc, c, th, cv2.LINE_AA)

    cv2.rectangle(p, (0,0), (pw,44), (40,40,55), -1)
    txt("GESTURE JOINT", 8, 30, (60,200,220), 0.6, 2)
    if rec_active:
        txt(f"● REC  {rec_frames}f", pw-120, 30, (0,80,220), 0.55, 2)

    y = 55
    pc = (80,220,80) if pose_ok else (60,80,220)
    txt(f"POSE {'OK' if pose_ok else 'MISS'}  {det_rate:.0f}%  FPS {fps:.0f}", 8, y, pc)
    y += 20

    if fault:
        cv2.rectangle(p, (8,y), (pw-8,y+22), (50,30,30), -1)
        txt(f"FAULT: {fault.upper()}", 12, y+16, (60,60,220), 0.48, 2)
        y += 28

    # Column headers
    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y += 10
    txt("JOINT",          8, y, (130,130,140), 0.38)
    txt("COMMANDED",    200, y, (60,200,220),  0.38)
    txt("ACTUAL",       360, y, (80,220,80),   0.38)
    y += 16

    cmd_vals = angles_to_cmd_dict(commanded)
    for idx in [2, 3, 4, 5, 6, 7, 8, 9]:
        cmd  = cmd_vals.get(idx, 0.0)
        act  = actual_q.get(idx, None)
        name = JOINT_NAMES.get(idx, f"J{idx}")

        # Màu theo error nếu có actual
        if act is not None:
            err = abs(cmd - act)
            row_c = (80,120,220) if err > 0.2 else (80,200,200) if err > 0.05 else (200,200,200)
        else:
            row_c = (200,200,200)

        txt(f"{name}", 8, y, (130,130,140), 0.38)
        txt(f"{math.degrees(cmd):>+6.1f}d", 200, y, (60,200,220), 0.40)
        if act is not None:
            txt(f"{math.degrees(act):>+6.1f}d", 360, y, (80,220,80), 0.40)
            # Error bar
            bar = min(60, int(err / 0.5 * 60))
            cv2.rectangle(p, (460, y-10), (460+bar, y-5), row_c, -1)
        else:
            txt("N/A", 360, y, (80,80,80), 0.38)
        y += 18

    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y += 8
    txt("Error bar: white<3d  yellow<12d  orange>12d", 8, y, (80,80,90), 0.33)
    cv2.line(p,(8,panel_h-55),(pw-8,panel_h-55),(60,60,80),1)
    txt("[r] Start/Stop REC  [e] Export JSON  [q] Quit", 8, panel_h-38, (100,180,100), 0.38)
    txt("[R] Reselect source", 8, panel_h-18, (100,100,110), 0.36)
    return p


def main(args):
    mapper = JointMapper.from_config(
        os.path.join(CFG_DIR, 'joint_limits.yaml'),
        os.path.join(CFG_DIR, 'mapper_params.yaml'))
    filt   = MultiJointFilter.from_config(
        os.path.join(CFG_DIR, 'joint_limits.yaml'),
        os.path.join(CFG_DIR, 'mapper_params.yaml'))

    # Feedback controller (dry-run = simulated robot state)
    use_real_robot = getattr(args, 'robot', None) is not None
    if use_real_robot:
        fb = FeedbackController(
            cfg_path=os.path.join(CFG_DIR, 'joint_limits.yaml'),
            ip=args.robot)
    else:
        fb = FeedbackControllerDryRun()
    fb.start()

    ctrl = JointController(
        cfg_path=os.path.join(CFG_DIR, 'joint_limits.yaml'),
        ip=getattr(args, 'robot', '') or '',
        dry_run=not use_real_robot,
        feedback=fb,
    )

    # MuJoCo simulation
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data  = mujoco.MjData(model)
    angles_to_mujoco(model, data, JointAngles(valid=True))

    model_path = os.path.join(CFG_DIR, 'pose_landmarker_full.task')
    opts = mp_vision.PoseLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=model_path),
        running_mode=mp_vision.RunningMode.IMAGE, num_poses=1,
        min_pose_detection_confidence=0.4, min_pose_presence_confidence=0.4,
        min_tracking_confidence=0.4, output_segmentation_masks=False)
    lm2d_det = mp_vision.PoseLandmarker.create_from_options(opts)

    from gesture_joint.pose_estimator import PoseEstimator
    est = PoseEstimator(input_width=480, input_height=480)

    cv2.namedWindow("Gesture Joint Demo", cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)

    cr = None
    if hasattr(args, 'crop_region') and args.crop_region:
        parts = args.crop_region.split(',')
        cr = (float(parts[0]), float(parts[1]))

    fps_times = []; det_ok = 0; det_total = 0; ts = 0
    commanded  = JointAngles(valid=True)
    speed = getattr(args, 'speed', 1.0)

    with mujoco.viewer.launch_passive(model, data) as viewer, \
         InputSource(args.input, crop_region=cr, speed=speed) as src:

        for frame_obj in src:
            if not viewer.is_running():
                break

            t0  = time.monotonic()
            bgr = frame_obj.bgr

            # 1. Pose estimation
            pose = est.process(bgr)
            det_total += 1
            if pose.valid:
                det_ok += 1
                raw = mapper.compute(pose)
                ts += 33
                commanded = filt.update(raw, timestamp=ts * 0.001)

            # 2. Safety check + send
            fault = fb.get_fault()
            if fault == FAULT_NONE:
                ctrl.send(commanded)
            else:
                ctrl.send(JointAngles(valid=True))

            # 3. MuJoCo visualization
            angles_to_mujoco(model, data, commanded)
            viewer.sync()

            # 4. Camera overlay
            rgb = cv2.cvtColor(cv2.resize(bgr, (480,480)), cv2.COLOR_BGR2RGB)
            r2d = lm2d_det.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb))
            lm2d = {}
            if r2d.pose_landmarks:
                nl = r2d.pose_landmarks[0]
                lm2d = {int(i): (nl[i].x, nl[i].y) for i in range(len(nl))}

            h0, w0 = bgr.shape[:2]
            sc   = min(720 / h0, 1.0)
            disp = cv2.resize(bgr, (int(w0*sc), int(h0*sc)))
            if lm2d:
                draw_skeleton(disp, lm2d)

            fps_times.append(time.monotonic() - t0)
            if len(fps_times) > 20: fps_times.pop(0)
            fps = 1 / (sum(fps_times)/len(fps_times)) if fps_times else 0

            # Lấy actual joint angles từ robot (hoặc dry-run simulation)
            state = fb.get_state()
            actual_q = {}
            if state.valid:
                sdk_indices = [2, 3, 4, 5, 6, 7, 8, 9]
                for idx in sdk_indices:
                    actual_q[idx] = float(state.q[idx])

            panel = draw_feedback_panel(
                commanded, actual_q, fault,
                fps, pose.valid,
                det_ok / max(det_total, 1) * 100,
                disp.shape[0])
            cv2.imshow("Gesture Joint Demo", np.hstack([disp, panel]))

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break

            if not src.is_webcam:
                rem = 1/src.fps - (time.monotonic()-t0)
                if rem > 0: time.sleep(rem)

    fb.stop()
    est.close()
    lm2d_det.close()
    cv2.destroyAllWindows()
    print("[demo] Done.")


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser(description="Gesture Joint Demo with Feedback Loop")
    p.add_argument('--input',       required=True)
    p.add_argument('--crop-region', default=None, dest='crop_region')
    p.add_argument('--speed',       default=1.0, type=float)
    p.add_argument('--robot',       default=None,
                   help='Robot IP for real feedback (e.g. misa-k1.local)')
    a = p.parse_args()
    try:
        main(a)
    except KeyboardInterrupt:
        print("\n[demo] Stopped.")
    import os as _os; _os._exit(0)
