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

    def _on_mouse(self, event, x, y, flags, _) -> None:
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

def run_demo(source: str, speed: float) -> bool:
    """Run demo. Returns True if user wants to reselect source."""
    from gesture_joint.arm_controller import JointController
    from gesture_joint.feedback_controller import FeedbackControllerDryRun, FAULT_NONE
    from demo_joint import (angles_to_cmd_dict, draw_feedback_panel, draw_skeleton)

    mapper = JointMapper.from_config(
        os.path.join(CFG_DIR, 'joint_limits.yaml'),
        os.path.join(CFG_DIR, 'mapper_params.yaml'))
    filt   = MultiJointFilter.from_config(
        os.path.join(CFG_DIR, 'joint_limits.yaml'),
        os.path.join(CFG_DIR, 'mapper_params.yaml'))

    fb   = FeedbackControllerDryRun()
    fb.start()
    ctrl = JointController(cfg_path=os.path.join(CFG_DIR, 'joint_limits.yaml'),
                           dry_run=True, feedback=fb)

    model  = mujoco.MjModel.from_xml_path(XML_PATH)
    data   = mujoco.MjData(model)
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

    win = "Gesture Joint Demo"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)

    fps_times = []; det_ok = 0; det_total = 0; ts = 0
    _rec_buffer: list[dict] = []
    _rec_active: bool = False
    _rec_start: float = 0.0
    commanded  = JointAngles(valid=True)
    reselect = False

    with mujoco.viewer.launch_passive(model, data) as viewer, \
         InputSource(source, speed=speed) as src:
        for frame_obj in src:
            if not viewer.is_running():
                break

            t0  = time.monotonic()
            bgr = frame_obj.bgr

            pose = est.process(bgr)
            det_total += 1
            if pose.valid:
                det_ok += 1
                raw = mapper.compute(pose)
                ts += 33
                commanded = filt.update(raw, timestamp=ts * 0.001)

            fault = fb.get_fault()
            if fault == FAULT_NONE:
                ctrl.send(commanded)
            else:
                ctrl.send(JointAngles(valid=True))

            if _rec_active and commanded.valid:
                from gesture_joint.recording_export import angles_to_frame
                _rec_buffer.append(
                    angles_to_frame(time.monotonic() - _rec_start, commanded)
                )

            angles_to_mujoco(model, data, commanded)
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

            state = fb.get_state()
            actual_q = {}
            if state.valid:
                for idx in [2, 3, 4, 5, 6, 7, 8, 9]:
                    actual_q[idx] = float(state.q[idx])

            panel = draw_feedback_panel(
                commanded, actual_q, fault,
                fps, pose.valid,
                det_ok / max(det_total, 1) * 100,
                disp.shape[0])
            vis = np.hstack([disp, panel])
            if _rec_active:
                cv2.putText(vis, "● REC", (vis.shape[1] - 90, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 220), 2)
            cv2.imshow(win, vis)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            elif key == ord('R'):
                reselect = True
                break
            if key == ord('r'):
                if not _rec_active:
                    _rec_buffer = []
                    _rec_start = time.monotonic()
                    _rec_active = True
                    print("[REC] Recording started")
                else:
                    _rec_active = False
                    print(f"[REC] Recording stopped — {len(_rec_buffer)} frames buffered")
            if key == ord('e'):
                _rec_active = False
                if not _rec_buffer:
                    print("[EXPORT] Buffer is empty — press R first to record")
                else:
                    from gesture_joint.recording_export import frames_to_recording
                    import json
                    from datetime import datetime
                    rec = frames_to_recording(_rec_buffer)
                    ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
                    if source == "webcam":
                        out_dir = os.path.expanduser("~/Desktop")
                    else:
                        out_dir = os.path.dirname(os.path.abspath(source))
                    out_path = os.path.join(out_dir, f"gesture_{ts_str}.json")
                    with open(out_path, "w") as f:
                        json.dump(rec, f, ensure_ascii=False)
                    print(f"[EXPORT] Saved {len(_rec_buffer)} frames → {out_path}")
                    _upload_to_robot(out_path)
                    _rec_buffer = []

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


ROBOT_URL = os.environ.get("ROBOT_URL", "http://misa-k1.local:8090")


def _upload_to_robot(path: str) -> None:
    """Upload exported JSON to robot playback service. Non-blocking on failure."""
    try:
        import requests as _req
        with open(path, "rb") as f:
            r = _req.post(
                f"{ROBOT_URL}/upload",
                files={"file": (os.path.basename(path), f, "application/json")},
                timeout=5,
            )
        if r.ok:
            data = r.json()
            print(f"[UPLOAD] -> {ROBOT_URL}  ({data.get('frame_count', 0)} frames) OK")
        else:
            print(f"[UPLOAD] Failed: HTTP {r.status_code}")
    except Exception as e:
        print(f"[UPLOAD] Skipped (robot not reachable): {e}")


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\n[launcher] Stopped.")
        import os as _os; _os._exit(0)
