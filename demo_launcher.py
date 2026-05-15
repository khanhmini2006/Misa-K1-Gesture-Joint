"""Gesture Joint Demo — Source Selector + Simulation

M?n h?nh ch?n ngu?n input tr??c khi ch?y demo:
  - Webcam
  - Video files (t? ??ng scan + c? th? browse)
  - Speed control (0.5x -> 3x)

Controls trong selector:
  UP/DN / scroll: select source
  ENTER: confirm & launch
  B: browse file th? c?ng
  Q: tho?t
"""
from __future__ import annotations
import math, os, sys, time, glob
import cv2, numpy as np, mujoco, mujoco.viewer
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision
from mediapipe.tasks.python.vision import PoseLandmark as LM

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gesture_joint.joint_mapper import JointMapper, JointAngles
from gesture_joint.one_euro_filter import MultiJointFilter
from sim.joint_sim import angles_to_mujoco, XML_PATH
from sim.input_source import InputSource

CFG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gesture_joint', 'configs')

# -- Video scanner -------------------------------------------------------------

SEARCH_DIRS = [
    os.path.expanduser("~/Desktop/Booster"),
    os.path.expanduser("~/Downloads"),
    os.path.expanduser("~/Videos"),
    "/tmp",
]
VIDEO_EXTS = {".mp4", ".mov", ".avi", ".mkv", ".webm", ".MOV"}


def scan_videos() -> list[str]:
    """Tự động tìm video files trong các thư mục phổ biến."""
    found = []
    seen = set()
    for d in SEARCH_DIRS:
        if not os.path.isdir(d):
            continue
        for ext in VIDEO_EXTS:
            for p in glob.glob(os.path.join(d, f"*{ext}")):
                real = os.path.realpath(p)
                if real not in seen:
                    seen.add(real)
                    found.append(p)
    return sorted(found, key=lambda x: os.path.getmtime(x), reverse=True)


def video_info(path: str) -> str:
    """Lấy thông tin ngắn gọn của video."""
    try:
        cap = cv2.VideoCapture(path)
        if not cap.isOpened():
            return "unreadable"
        fps    = cap.get(cv2.CAP_PROP_FPS) or 30
        frames = cap.get(cv2.CAP_PROP_FRAME_COUNT)
        w      = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h      = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        dur    = frames / fps
        cap.release()
        return f"{w}x{h}  {dur:.0f}s  {fps:.0f}fps"
    except Exception:
        return "?"


# -- Source Selector UI --------------------------------------------------------

class SourceSelector:
    """OpenCV-based UI để chọn input source + settings."""

    C_BG      = (20, 20, 30)
    C_HEADER  = (40, 40, 55)
    C_SEL     = (60, 120, 60)
    C_HOVER   = (45, 65, 45)
    C_WHITE   = (240, 240, 240)
    C_GRAY    = (130, 130, 140)
    C_YELLOW  = (60, 200, 220)
    C_GREEN   = (80, 220, 100)
    C_RED     = (80, 80, 220)
    C_BLUE    = (200, 140, 60)

    W, H = 720, 600

    def __init__(self):
        self._videos   = scan_videos()
        self._selected = 0          # 0 = webcam, 1.. = videos
        self._speed    = 1.0
        self._scroll   = 0          # scroll offset for video list
        self._result: tuple | None = None  # (source, speed)

        # Build items list: webcam first, then videos
        self._items = ["webcam"] + self._videos
        self._infos = ["Live camera"] + [
            f"{os.path.basename(v)}  [{video_info(v)}]" for v in self._videos
        ]

    def run(self) -> tuple[str, float] | None:
        """Chạy selector UI. Returns (source, speed) hoặc None nếu quit."""
        win = "Gesture Sim - Select Input Source"
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win, self.W, self.H)

        # Phải imshow trước setMouseCallback (Qt backend yêu cầu window tồn tại)
        cv2.imshow(win, self._draw())
        cv2.waitKey(1)
        cv2.setMouseCallback(win, self._on_mouse)

        # Trackbar speed: 0.5x -> 3.0x (stored as int 5..30 = 0.5..3.0)
        cv2.createTrackbar("Speed x10", win, 10, 30, lambda v: None)
        cv2.setTrackbarMin("Speed x10", win, 5)

        while True:
            frame = self._draw()
            cv2.imshow(win, frame)

            key = cv2.waitKey(30) & 0xFF
            self._update_speed_from_trackbar(win)
            if key == ord('q') or key == 27:
                break
            elif key == 13 or key == ord(' '):   # ENTER / SPACE
                self._launch(win)
                break
            elif key == 82 or key == ord('k'):   # UP
                self._selected = max(0, self._selected - 1)
                self._update_scroll()
            elif key == 84 or key == ord('j'):   # DOWN
                self._selected = min(len(self._items) - 1, self._selected + 1)
                self._update_scroll()
            elif key == ord('b') or key == ord('B'):
                self._browse()

        cv2.destroyWindow(win)
        return self._result

    def _launch(self, win: str) -> None:
        speed_v = cv2.getTrackbarPos("Speed x10", win)
        self._speed = max(0.5, speed_v / 10.0)
        src = self._items[self._selected]
        self._result = (src, self._speed)

    def _update_speed_from_trackbar(self, win: str) -> None:
        try:
            v = cv2.getTrackbarPos("Speed x10", win)
            self._speed = max(0.5, v / 10.0)
        except Exception:
            pass

    def _browse(self) -> None:
        """Open tkinter file dialog to browse for video file."""
        try:
            import tkinter as tk
            from tkinter import filedialog
            root = tk.Tk()
            root.withdraw()           # hide root window
            root.attributes('-topmost', True)
            path = filedialog.askopenfilename(
                title="Select video file",
                filetypes=[
                    ("Video files", "*.mp4 *.mov *.MOV *.avi *.mkv *.webm"),
                    ("All files", "*.*"),
                ],
                initialdir=os.path.expanduser("~/Desktop"),
            )
            root.destroy()
            if path and os.path.isfile(path):
                real = os.path.realpath(path)
                if real not in {os.path.realpath(p) for p in self._items}:
                    self._items.append(path)
                    self._infos.append(
                        f"{os.path.basename(path)}  [{video_info(path)}]")
                self._selected = next(
                    (i for i, p in enumerate(self._items)
                     if os.path.realpath(p) == real), self._selected)
        except Exception as e:
            print(f"[browse] Error: {e}")

    def _on_mouse(self, event, x, y, flags, param) -> None:
        if event == cv2.EVENT_LBUTTONDOWN:
            # Click trên item list
            item_y_start = 100
            item_h = 46
            idx = (y - item_y_start) // item_h + self._scroll
            if 0 <= idx < len(self._items):
                if self._selected == idx:
                    # Double-click effect: launch
                    self._result = (self._items[idx], self._speed)
                else:
                    self._selected = idx
        elif event == cv2.EVENT_MOUSEWHEEL:
            if flags > 0:
                self._scroll = max(0, self._scroll - 1)
            else:
                max_scroll = max(0, len(self._items) - 9)
                self._scroll = min(max_scroll, self._scroll + 1)

    def _update_scroll(self) -> None:
        visible = 9
        if self._selected < self._scroll:
            self._scroll = self._selected
        elif self._selected >= self._scroll + visible:
            self._scroll = self._selected - visible + 1

    def _draw(self) -> np.ndarray:
        img = np.full((self.H, self.W, 3), self.C_BG, dtype=np.uint8)

        def txt(s, x, y, c=None, sc=0.55, th=1):
            cv2.putText(img, s, (x,y), cv2.FONT_HERSHEY_SIMPLEX,
                        sc, c or self.C_WHITE, th, cv2.LINE_AA)

        # Header
        cv2.rectangle(img, (0,0), (self.W, 60), self.C_HEADER, -1)
        txt("GESTURE SIM - SELECT INPUT SOURCE", 15, 38, self.C_YELLOW, 0.7, 2)

        # Instructions
        txt("UP/DN select  |  ENTER launch  |  B browse  |  Q quit", 15, 82, self.C_GRAY, 0.42)

        # Item list
        visible = 9
        item_h  = 46
        y0      = 100
        for i, (item, info) in enumerate(
                zip(self._items[self._scroll:self._scroll+visible],
                    self._infos[self._scroll:self._scroll+visible])):
            actual_idx = i + self._scroll
            iy = y0 + i * item_h
            is_sel = actual_idx == self._selected

            # Background
            bg = self.C_SEL if is_sel else (self.C_HOVER if i % 2 == 0 else self.C_BG)
            cv2.rectangle(img, (10, iy), (self.W-10, iy+item_h-3), bg, -1)

            # Icon
            if actual_idx == 0:  # webcam
                icon_c = self.C_GREEN if is_sel else (80, 180, 80)
                cv2.circle(img, (35, iy+23), 12, icon_c, -1)
                cv2.circle(img, (35, iy+23), 5,  (20,20,30), -1)
                label = "[CAM]  WEBCAM  (live camera)"
            else:
                icon_c = self.C_BLUE if is_sel else (160, 100, 40)
                cv2.rectangle(img, (23, iy+11), (47, iy+35), icon_c, -1)
                cv2.putText(img, ">", (27, iy+28), cv2.FONT_HERSHEY_SIMPLEX,
                            0.4, (20,20,30), 1)
                label = os.path.basename(item)

            # Text
            c_label = self.C_WHITE if is_sel else self.C_WHITE
            c_info  = self.C_YELLOW if is_sel else self.C_GRAY
            txt(label[:60], 58, iy+20, c_label, 0.52, 1)
            if actual_idx > 0:
                txt(info[:70], 58, iy+37, c_info, 0.38, 1)

            # Selected indicator
            if is_sel:
                cv2.rectangle(img, (10, iy), (13, iy+item_h-3), self.C_YELLOW, -1)

        # Scrollbar
        total  = len(self._items)
        list_h = visible * item_h
        if total > visible:
            sb_h  = max(20, list_h * visible // total)
            sb_y  = y0 + list_h * self._scroll // total
            cv2.rectangle(img, (self.W-8, y0), (self.W-3, y0+list_h), (50,50,65), -1)
            cv2.rectangle(img, (self.W-8, sb_y), (self.W-3, sb_y+sb_h), self.C_GRAY, -1)

        # Speed display
        speed_v = self._speed
        try:
            pass  # speed updated on launch
        except Exception:
            pass
        cv2.line(img, (0, self.H-70), (self.W, self.H-70), (50,50,65), 1)
        txt(f"Speed: {speed_v:.1f}x  (adjust trackbar above)", 15, self.H-45, self.C_GRAY, 0.48)

        # Selected source preview
        if self._selected > 0:
            sel_path = self._items[self._selected]
            txt(f"Selected: {os.path.basename(sel_path)}", 15, self.H-18, self.C_GREEN, 0.45)
        else:
            txt("Selected: WEBCAM", 15, self.H-18, self.C_GREEN, 0.45)

        return img


# -- Demo runner (from demo_joint.py logic) -----------------------------------

SKEL = [
    (LM.LEFT_SHOULDER, LM.RIGHT_SHOULDER),
    (LM.LEFT_SHOULDER, LM.LEFT_ELBOW),
    (LM.LEFT_ELBOW,    LM.LEFT_WRIST),
    (LM.RIGHT_SHOULDER,LM.RIGHT_ELBOW),
    (LM.RIGHT_ELBOW,   LM.RIGHT_WRIST),
    (LM.NOSE,          LM.LEFT_EAR),
    (LM.NOSE,          LM.RIGHT_EAR),
]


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


def draw_panel(angles: JointAngles, fps: float, pose_ok: bool,
               det_rate: float, source_name: str, speed: float,
               panel_h: int) -> np.ndarray:
    pw = 300
    p  = np.full((panel_h, pw, 3), (20, 20, 30), dtype=np.uint8)

    def txt(s, x, y, c=(240,240,240), sc=0.5, th=1):
        cv2.putText(p, s, (x,y), cv2.FONT_HERSHEY_SIMPLEX, sc, c, th, cv2.LINE_AA)

    cv2.rectangle(p, (0,0), (pw,44), (40,40,55), -1)
    txt("JOINT CONTROL", 8, 30, (60,200,220), 0.65, 2)
    y = 55
    pc = (80,220,80) if pose_ok else (60,80,220)
    txt(f"{'OK' if pose_ok else 'MISS'}  {det_rate:.0f}%  FPS {fps:.0f}", 8, y, pc)
    y += 18
    # Source info
    sname = os.path.basename(source_name) if source_name != "webcam" else "WEBCAM"
    txt(f"{sname[:22]}  {speed:.1f}x", 8, y, (120,120,130), 0.38)
    y += 20

    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y += 10
    txt("LEFT ARM", 8, y, (120,120,130), 0.42); y += 16
    for label, val in [
        ("  Sh.Pitch", angles.l_shoulder_pitch),
        ("  Sh.Roll ", angles.l_shoulder_roll),
        ("  Elbow   ", angles.l_elbow_pitch),
    ]:
        txt(f"{label}: {val:+.3f}r ({math.degrees(val):+.0f}deg)", 8, y); y += 18

    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y += 10
    txt("RIGHT ARM", 8, y, (120,120,130), 0.42); y += 16
    for label, val in [
        ("  Sh.Pitch", angles.r_shoulder_pitch),
        ("  Sh.Roll ", angles.r_shoulder_roll),
        ("  Elbow   ", angles.r_elbow_pitch),
    ]:
        txt(f"{label}: {val:+.3f}r ({math.degrees(val):+.0f}deg)", 8, y); y += 18

    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y += 10
    txt("HEAD", 8, y, (120,120,130), 0.42); y += 16
    txt(f"  Yaw:   {angles.head_yaw:+.3f}r", 8, y); y += 18
    txt(f"  Pitch: {angles.head_pitch:+.3f}r", 8, y)

    txt("[Q] quit  [R] reselect", 8, panel_h-12, (100,100,110), 0.38)
    return p


def run_demo(source: str, speed: float) -> bool:
    """Run demo with feedback loop. Returns True if user wants to reselect source."""
    from gesture_joint.arm_controller import JointController
    from gesture_joint.feedback_controller import FeedbackControllerDryRun, FAULT_NONE
    from demo_joint import (angles_to_cmd_dict, cmd_dict_to_angles,
                             draw_feedback_panel, draw_skeleton)

    mapper = JointMapper.from_config(
        os.path.join(CFG_DIR, 'joint_limits.yaml'),
        os.path.join(CFG_DIR, 'mapper_params.yaml'))
    filt   = MultiJointFilter()

    # Feedback: dry-run (simulated tracking with noise)
    fb   = FeedbackControllerDryRun(noise_std=0.015)
    fb.start()
    ctrl = JointController(cfg_path=os.path.join(CFG_DIR, 'joint_limits.yaml'),
                           dry_run=True, feedback=fb)

    model  = mujoco.MjModel.from_xml_path(XML_PATH)
    data   = mujoco.MjData(model)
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

    win = "Gesture Joint Demo"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)

    fps_times = []; det_ok = 0; det_total = 0; ts = 0
    commanded  = JointAngles(valid=True)
    corrected  = JointAngles(valid=True)
    errors: dict = {i: 0.0 for i in range(2, 10)}
    feedback_on = True
    reselect = False

    with mujoco.viewer.launch_passive(model, data) as viewer, \
         InputSource(source, speed=speed) as src:
        for frame_obj in src:
            if not viewer.is_running():
                break

            t0  = time.monotonic()
            bgr = frame_obj.bgr

            # Pose estimation
            pose = est.process(bgr)
            det_total += 1
            if pose.valid:
                det_ok += 1
                raw = mapper.compute(pose)
                ts += 33
                commanded = filt.update(raw, timestamp=ts * 0.001)

            # Feedback loop: correct before sending
            fault = fb.get_fault()
            if feedback_on and commanded.valid and fault == FAULT_NONE:
                q_target    = angles_to_cmd_dict(commanded)
                q_corrected = fb.correct(q_target)
                corrected   = cmd_dict_to_angles(q_corrected, commanded)
                errors      = fb.get_error(q_target)
                ctrl.send(corrected)
            else:
                corrected = commanded
                errors    = {i: 0.0 for i in range(2, 10)}

            # MuJoCo shows corrected angles
            angles_to_mujoco(model, data, corrected)
            viewer.sync()

            rgb = cv2.cvtColor(cv2.resize(bgr, (480, 480)), cv2.COLOR_BGR2RGB)
            r2d = lm2d_det.detect(
                mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb))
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
            if len(fps_times) > 20:
                fps_times.pop(0)
            fps = 1 / (sum(fps_times)/len(fps_times)) if fps_times else 0

            panel = draw_feedback_panel(
                commanded, corrected, errors, fault, feedback_on,
                fps, pose.valid,
                det_ok / max(det_total, 1) * 100,
                disp.shape[0])
            cv2.imshow(win, np.hstack([disp, panel]))

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            elif key in (ord('f'), ord('F')):
                feedback_on = not feedback_on
                fb.clear_fault()
            elif key in (ord('r'), ord('R')):
                reselect = True
                break

            if source != "webcam":
                rem = 1/src.fps - (time.monotonic()-t0)
                if rem > 0:
                    time.sleep(rem)

    fb.stop()
    est.close()
    lm2d_det.close()
    cv2.destroyWindow(win)
    return reselect


# -- Main ----------------------------------------------------------------------

def main():
    print("Gesture Sim Launcher - select source input")
    while True:
        sel = SourceSelector()
        result = sel.run()
        if result is None:
            print("[launcher] Exited.")
            break
        source, speed = result
        print(f"[launcher] Running: {source}  speed={speed:.1f}x")
        reselect = run_demo(source, speed)
        if not reselect:
            break
    import os as _os; _os._exit(0)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\n[launcher] Stopped.")
        import os as _os; _os._exit(0)
