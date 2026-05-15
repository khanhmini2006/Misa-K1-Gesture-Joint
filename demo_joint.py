"""Gesture Imitation Joint Demo — Camera + MuJoCo + Feedback Loop.

Two windows:
  1. Camera feed + skeleton + feedback panel (OpenCV)
  2. K1 MuJoCo robot moving via CORRECTED joint angles

Feedback loop (closed-loop control):
  Mapper -> Filter -> FeedbackController.correct() -> MuJoCo + JointController
                              ^
               LowState q_actual (simulated in dry-run)

Panel shows:
  - Commanded angles (from gesture mapper)
  - Corrected angles (after feedback correction)
  - Position error per joint
  - Safety status

Controls: Q=quit, F=toggle feedback on/off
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
    2: "L.Pitch", 3: "L.Roll", 4: "L.Elb", 5: "L.EYaw",
    6: "R.Pitch", 7: "R.Roll", 8: "R.Elb", 9: "R.EYaw",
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


def cmd_dict_to_angles(d: dict, base: JointAngles) -> JointAngles:
    """Apply corrected values from dict back into JointAngles."""
    import dataclasses
    return dataclasses.replace(base,
        l_shoulder_pitch = d.get(2, base.l_shoulder_pitch),
        l_shoulder_roll  = d.get(3, base.l_shoulder_roll),
        l_elbow_pitch    = d.get(4, base.l_elbow_pitch),
        l_elbow_yaw      = d.get(5, base.l_elbow_yaw),
        r_shoulder_pitch = d.get(6, base.r_shoulder_pitch),
        r_shoulder_roll  = d.get(7, base.r_shoulder_roll),
        r_elbow_pitch    = d.get(8, base.r_elbow_pitch),
        r_elbow_yaw      = d.get(9, base.r_elbow_yaw),
    )


def draw_feedback_panel(commanded: JointAngles, corrected: JointAngles,
                        errors: dict, fault: str, feedback_on: bool,
                        fps: float, pose_ok: bool, det_rate: float,
                        panel_h: int) -> np.ndarray:
    pw = 340
    p  = np.full((panel_h, pw, 3), (20, 20, 30), dtype=np.uint8)

    def txt(s, x, y, c=(240,240,240), sc=0.45, th=1):
        cv2.putText(p, s, (x,y), cv2.FONT_HERSHEY_SIMPLEX, sc, c, th, cv2.LINE_AA)

    # Header
    cv2.rectangle(p, (0,0), (pw,44), (40,40,55), -1)
    txt("GESTURE JOINT + FEEDBACK", 8, 30, (60,200,220), 0.6, 2)

    y = 55
    pc = (80,220,80) if pose_ok else (60,80,220)
    txt(f"POSE {'OK' if pose_ok else 'MISS'}  {det_rate:.0f}%  FPS {fps:.0f}", 8, y, pc)
    y += 20

    # Feedback status
    fb_c = (80,220,80) if feedback_on else (130,130,140)
    fb_label = "FEEDBACK ON  [F]" if feedback_on else "FEEDBACK OFF [F]"
    cv2.rectangle(p, (8, y), (pw-8, y+22), (30,50,30) if feedback_on else (35,35,45), -1)
    txt(fb_label, 12, y+16, fb_c, 0.48)
    y += 28

    if fault != FAULT_NONE:
        fault_c = (60, 60, 220)
        cv2.rectangle(p, (8,y), (pw-8,y+22), (50,30,30), -1)
        txt(f"FAULT: {fault.upper()}", 12, y+16, fault_c, 0.48, 2)
        y += 28

    # Column headers
    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y += 10
    txt("JOINT", 8, y, (130,130,140), 0.38)
    txt("CMD", 110, y, (130,130,140), 0.38)
    txt("CORR", 180, y, (130,130,140), 0.38)
    txt("ERR", 255, y, (130,130,140), 0.38)
    y += 16

    # Per-joint rows: commanded, corrected, error
    joint_order = [2, 3, 4, 5, 6, 7, 8, 9]
    cmd_vals  = angles_to_cmd_dict(commanded)
    corr_vals = angles_to_cmd_dict(corrected)

    for idx in joint_order:
        cmd_v  = cmd_vals.get(idx, 0.0)
        corr_v = corr_vals.get(idx, 0.0)
        err_v  = errors.get(idx, 0.0)
        name   = JOINT_NAMES.get(idx, f"J{idx}")

        # Color by error magnitude
        if abs(err_v) > 0.2:
            row_c = (80, 120, 220)   # large error = orange-ish
        elif abs(err_v) > 0.05:
            row_c = (80, 200, 200)   # medium = yellow
        else:
            row_c = (200, 200, 200)  # small = white

        txt(f"{name}", 8, y, (130,130,140), 0.38)
        txt(f"{math.degrees(cmd_v):+5.0f}", 110, y, row_c, 0.42)
        txt(f"{math.degrees(corr_v):+5.0f}", 180, y, (80,220,80), 0.42)
        txt(f"{math.degrees(err_v):+5.1f}", 255, y, row_c, 0.38)

        # Error bar
        bar_w = 70
        pct = min(1.0, abs(err_v) / 0.5)
        bar_c = (60,80,220) if abs(err_v) > 0.2 else (60,180,180)
        cv2.rectangle(p, (8, y+2), (8+int(bar_w*pct), y+5), bar_c, -1)

        y += 18

    # Legend
    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y += 10
    txt("CMD=commanded  CORR=corrected  ERR=error(deg)", 8, y, (100,100,110), 0.33)
    y += 16
    txt("Error color: white<5  yellow<12  orange>12 deg", 8, y, (100,100,110), 0.33)

    txt("[Q] quit  [F] toggle feedback", 8, panel_h-12, (100,100,110), 0.36)
    return p


def main(args):
    mapper = JointMapper.from_config(
        os.path.join(CFG_DIR, 'joint_limits.yaml'),
        os.path.join(CFG_DIR, 'mapper_params.yaml'))
    filt   = MultiJointFilter()

    # Feedback controller (dry-run = simulated robot state)
    use_real_robot = getattr(args, 'robot', None) is not None
    if use_real_robot:
        fb = FeedbackController(
            cfg_path=os.path.join(CFG_DIR, 'joint_limits.yaml'),
            ip=args.robot)
    else:
        fb = FeedbackControllerDryRun(noise_std=0.015)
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

    model_path = os.path.join(CFG_DIR, 'pose_landmarker_lite.task')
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
    corrected  = JointAngles(valid=True)
    errors: dict = {i: 0.0 for i in range(2, 10)}
    feedback_on = True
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

            # 2. Feedback loop
            if feedback_on and commanded.valid:
                q_target    = angles_to_cmd_dict(commanded)
                q_corrected = fb.correct(q_target)
                corrected   = cmd_dict_to_angles(q_corrected, commanded)
                errors      = fb.get_error(q_target)
            else:
                corrected = commanded
                errors    = {i: 0.0 for i in range(2, 10)}

            # 3. Safety check + send (dry-run or real robot)
            fault = fb.get_fault()
            if fault == FAULT_NONE:
                ctrl.send(corrected)
            else:
                # Safety: send HOME position
                ctrl.send(JointAngles(valid=True))

            # 4. MuJoCo visualization (show corrected angles)
            display_angles = corrected if corrected.valid else commanded
            angles_to_mujoco(model, data, display_angles)
            viewer.sync()

            # 5. Camera overlay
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

            panel = draw_feedback_panel(
                commanded, corrected, errors, fault, feedback_on,
                fps, pose.valid,
                det_ok / max(det_total, 1) * 100,
                disp.shape[0])
            cv2.imshow("Gesture Joint Demo", np.hstack([disp, panel]))

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            elif key in (ord('f'), ord('F')):
                feedback_on = not feedback_on
                fb.clear_fault()
                print(f"[demo] Feedback {'ON' if feedback_on else 'OFF'}")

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
