"""
5-DOF Vision-Guided Robotic Hand Emulator — Stage 1: Computer Vision & UDP Streamer
Course: Helwan National University (HNU) — Robotic Systems Programming
Pipeline: Python (OpenCV + MediaPipe) --UDP--> MATLAB/Simulink --Serial--> Arduino Uno

Features:
- Lecture 1 compliant OpenCV webcam capture (mirrored, clean 'q'/ESC exit).
- Supports both MediaPipe Tasks API (v0.10+ / v1.x) and legacy mp.solutions.hands.
- Classical OpenCV Binary Hand Silhouette Analyzer (Lectures 3 & 6) via:
    1) CLI Image Mode:  python3 hand_tracker_udp.py --image <path>
    2) Live Webcam Toggle: press 'm' to switch between MEDIAPIPE and BINARY_CV.
- Distance/scale-invariant flexion angle mapping to [15, 165] deg
  (15 = fully Open, 165 = fully Closed).
- Streams comma-separated ASCII angles ("a1,a2,a3,a4,a5") over local UDP (127.0.0.1:5005).
"""

import argparse
import math
import os
import socket
import time
import urllib.request

import cv2
import mediapipe as mp
import numpy as np

# =============================================================================
# Configuration
# =============================================================================
UDP_IP = "127.0.0.1"
UDP_PORT = 5005
CAMERA_INDEX = 0
IMAGE_STREAM_HZ = 25.0

MIN_ANGLE = 15   # Fully Open
MAX_ANGLE = 165  # Fully Closed

MODEL_FILENAME = "hand_landmarker.task"
MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/"
    "hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task"
)

# MediaPipe 21-landmark hand skeleton connections
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),        # Thumb
    (0, 5), (5, 6), (6, 7), (7, 8),        # Index
    (5, 9), (9, 10), (10, 11), (11, 12),   # Middle
    (9, 13), (13, 14), (14, 15), (15, 16), # Ring
    (13, 17), (0, 17), (17, 18), (18, 19), (19, 20),  # Pinky & Palm
]


# =============================================================================
# Geometry & Distance-Invariant Flexion Mapping (MediaPipe Mode)
# =============================================================================
def _vec3(lm) -> np.ndarray:
    return np.array([lm.x, lm.y, lm.z], dtype=np.float64)


def _vector_angle_deg(v1: np.ndarray, v2: np.ndarray) -> float:
    """Return angle in degrees [0, 180] between two 3D vectors."""
    n1 = np.linalg.norm(v1)
    n2 = np.linalg.norm(v2)
    if n1 < 1e-6 or n2 < 1e-6:
        return 0.0
    cos_val = np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0)
    return float(math.degrees(math.acos(cos_val)))


def _map_range(val: float, in_min: float, in_max: float, out_min: float, out_max: float) -> float:
    """Linearly map val from [in_min, in_max] to [out_min, out_max] with clamping."""
    if abs(in_max - in_min) < 1e-6:
        return out_min
    t = (val - in_min) / (in_max - in_min)
    t = max(0.0, min(1.0, t))
    return out_min + t * (out_max - out_min)


def compute_finger_angles(landmarks) -> list[int]:
    """
    Compute 5 distance-invariant logical flexion angles [Thumb, Index, Middle, Ring, Pinky]
    mapped to [15, 165] where 15 = Open and 165 = Closed.
    """
    pts = [_vec3(lm) for lm in landmarks]

    # Reference palm length (Wrist 0 -> Middle MCP 9) for scale invariance
    palm_size = float(np.linalg.norm(pts[9] - pts[0]))
    if palm_size < 1e-6:
        palm_size = 1.0

    # --- 1. Thumb (landmarks 1-2-3-4) — Preserved tuned calibration ---
    thumb_to_pinky_mcp = float(np.linalg.norm(pts[4] - pts[17])) / palm_size
    thumb_bend = _vector_angle_deg(pts[2] - pts[1], pts[4] - pts[2])
    thumb_dist_score = _map_range(thumb_to_pinky_mcp, 0.85, 0.58, 0.0, 1.0)
    thumb_bend_score = _map_range(thumb_bend, 28.0, 55.0, 0.0, 1.0)
    thumb_flex = 0.70 * thumb_dist_score + 0.30 * thumb_bend_score
    thumb_angle = int(round(_map_range(thumb_flex, 0.0, 1.0, MIN_ANGLE, MAX_ANGLE)))

    # --- 2-5. Index, Middle, Ring, Pinky ---
    finger_specs = [
        (5, 6, 7, 8),     # Index
        (9, 10, 11, 12),  # Middle
        (13, 14, 15, 16), # Ring
        (17, 18, 19, 20), # Pinky
    ]

    angles = [thumb_angle]
    for mcp, pip, dip, tip in finger_specs:
        v_palm = pts[mcp] - pts[0]
        v_prox = pts[pip] - pts[mcp]
        v_dist = pts[tip] - pts[pip]

        curl_angle = _vector_angle_deg(v_palm, v_dist)
        pip_bend = _vector_angle_deg(v_prox, v_dist)
        combined_bend = 0.60 * curl_angle + 0.40 * pip_bend

        angle = int(round(_map_range(combined_bend, 18.0, 145.0, MIN_ANGLE, MAX_ANGLE)))
        angles.append(max(MIN_ANGLE, min(MAX_ANGLE, angle)))

    return angles


def classify_gesture(angles: list[int]) -> str:
    """Identify the 5 Round-1 static gestures for HUD feedback."""
    is_open = [a < 75 for a in angles]
    is_closed = [a > 105 for a in angles]

    if all(is_open):
        return "Open Palm"
    if all(is_closed):
        return "Fist"
    if is_closed[0] and is_open[1] and is_open[2] and is_closed[3] and is_closed[4]:
        return "Peace"
    if is_closed[0] and is_open[1] and is_closed[2] and is_closed[3] and is_closed[4]:
        return "Point"
    if is_closed[0] and is_closed[1] and is_open[2] and is_open[3] and is_open[4]:
        return "OK"
    return "Tracking"


# =============================================================================
# Classical OpenCV Binary Hand Silhouette Analyzer (Lectures 3 & 6)
# =============================================================================
def analyze_binary_hand(frame_bgr: np.ndarray, is_roi: bool = False):
    """
    Analyze a binary hand silhouette (white-on-black) OR black-outline line drawing
    (black-on-white) using classical OpenCV:
      - Auto-detect background polarity from border pixels (Otsu binary vs inverted)
      - Morphological cleanup + Largest external contour filled into a solid silhouette
      - Distance Transform palm center & radius + Moments fallback
      - Convex Hull & Convexity Defects + radial-peak fingertip detection (supports
        both spread V-shape and touching parallel raised fingers)
    Returns:
      (angles, gesture, found, debug_info)
    """
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

    # 1. Auto-detect background polarity from border pixels
    border_pixels = np.concatenate([gray[0, :], gray[-1, :], gray[:, 0], gray[:, -1]])
    is_light_bg = float(np.median(border_pixels)) > 127.0

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    if is_light_bg:
        # Black-outline / dark hand on white background -> invert so hand is white
        _, thresh = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        # Close tiny gaps in line-art outlines without eroding thin strokes
        mask = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel, iterations=2)
    else:
        # White hand on dark/black background (existing logic preserved)
        otsu_val, thresh = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        if is_roi and int(np.max(gray)) >= 185:
            high_thresh = max(float(otsu_val), 180.0)
            _, thresh = cv2.threshold(gray, high_thresh, 255, cv2.THRESH_BINARY)
        mask = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return [MIN_ANGLE] * 5, "No Hand", False, {"mask": mask}

    contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(contour)
    if is_roi:
        roi_area = float(frame_bgr.shape[0] * frame_bgr.shape[1])
        if area < 0.03 * roi_area or area > 0.85 * roi_area:
            return [MIN_ANGLE] * 5, "No Hand", False, {"mask": mask}
    else:
        if area < 1500:
            return [MIN_ANGLE] * 5, "No Hand", False, {"mask": mask}

    # 2. Fill largest external contour into a clean solid white-on-black silhouette
    #    (converts hollow line-art drawings into a solid hand mask)
    hand_mask = np.zeros_like(mask)
    cv2.drawContours(hand_mask, [contour], -1, 255, thickness=cv2.FILLED)

    # Extract dense perimeter contour from the filled solid mask for accurate peak detection
    dense_contours, _ = cv2.findContours(hand_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not dense_contours:
        return [MIN_ANGLE] * 5, "No Hand", False, {"mask": hand_mask}
    dense_contour = max(dense_contours, key=cv2.contourArea)

    # 3. Palm center & inscribed radius via Distance Transform (scale-invariant)
    dist_map = cv2.distanceTransform(hand_mask, cv2.DIST_L2, 5)
    _, max_val, _, max_loc = cv2.minMaxLoc(dist_map)
    cX, cY = int(max_loc[0]), int(max_loc[1])
    palm_r = max(float(max_val), 10.0)

    # Fallback to contour moments if distance transform center is degenerate
    M = cv2.moments(contour)
    if M["m00"] > 0 and palm_r <= 10.0:
        cX = int(M["m10"] / M["m00"])
        cY = int(M["m01"] / M["m00"])

    # 4. Convex hull & convexity defects (Lecture 6)
    hull_pts = cv2.convexHull(contour, returnPoints=True)
    hull_idx = cv2.convexHull(contour, returnPoints=False)

    # 5. Radial-peak fingertip detection along dense filled contour
    #    Detects both spread fingers and touching parallel fingers cleanly.
    pts = dense_contour[:, 0, :].astype(np.float64)
    dists = np.hypot(pts[:, 0] - cX, pts[:, 1] - cY)

    n_pts = len(dists)
    smooth_win = max(5, int(round(0.10 * palm_r))) | 1  # odd window
    pad = smooth_win // 2
    padded = np.concatenate([dists[-pad:], dists, dists[:pad]])
    smooth_dists = np.convolve(padded, np.ones(smooth_win) / smooth_win, mode="valid")

    # Find local maxima above fingertip threshold and above wrist cutoff
    raw_candidates = []
    half_nbhd = max(3, int(round(0.08 * palm_r)))
    for i in range(n_pts):
        if smooth_dists[i] <= 1.62 * palm_r:
            continue
        px, py = int(pts[i, 0]), int(pts[i, 1])
        if py >= (cY + 0.75 * palm_r):
            continue
        # Check local maximum in circular neighborhood
        idxs = (np.arange(i - half_nbhd, i + half_nbhd + 1)) % n_pts
        if smooth_dists[i] >= np.max(smooth_dists[idxs]):
            raw_candidates.append((px, py, float(dists[i])))

    # Cluster nearby peaks (within 0.32 * palm_r) to avoid double-counting a single finger
    # while keeping adjacent parallel touching fingertips (~0.38-0.50 * palm_r apart) distinct.
    raw_candidates.sort(key=lambda item: item[2], reverse=True)
    fingertips = []
    min_cluster_dist = 0.32 * palm_r
    for px, py, dist in raw_candidates:
        if all(math.hypot(px - fx, py - fy) > min_cluster_dist for fx, fy in fingertips):
            fingertips.append((px, py))

    # Also verify with convexity defects if available (helps separate close fingers)
    defects_count = 0
    if hull_idx is not None and len(hull_idx) >= 3:
        try:
            defects = cv2.convexityDefects(contour, hull_idx)
            if defects is not None:
                for s, e, f, d in defects.reshape(-1, 4):
                    start = tuple(contour[s][0])
                    end = tuple(contour[e][0])
                    far = tuple(contour[f][0])
                    a = math.hypot(end[0] - start[0], end[1] - start[1])
                    b = math.hypot(far[0] - start[0], far[1] - start[1])
                    c = math.hypot(end[0] - far[0], end[1] - far[1])
                    if b * c > 1e-6:
                        angle_rad = math.acos(max(-1.0, min(1.0, (b * b + c * c - a * a) / (2.0 * b * c))))
                        if math.degrees(angle_rad) < 95.0 and (d / 256.0) > 0.35 * palm_r:
                            if far[1] < cY + 0.6 * palm_r:
                                defects_count += 1
        except cv2.error:
            pass

    num_fingers = min(len(fingertips), 5)

    # Map detected extended fingers to exact Round-1 logical angles [T, I, M, R, P]
    if num_fingers == 0:
        angles = [MAX_ANGLE, MAX_ANGLE, MAX_ANGLE, MAX_ANGLE, MAX_ANGLE]  # Fist
    elif num_fingers == 1:
        angles = [MAX_ANGLE, MIN_ANGLE, MAX_ANGLE, MAX_ANGLE, MAX_ANGLE]  # Point
    elif num_fingers == 2:
        angles = [MAX_ANGLE, MIN_ANGLE, MIN_ANGLE, MAX_ANGLE, MAX_ANGLE]  # Peace
    elif num_fingers == 3:
        angles = [MAX_ANGLE, MAX_ANGLE, MIN_ANGLE, MIN_ANGLE, MIN_ANGLE]  # OK
    elif num_fingers == 4:
        angles = [MAX_ANGLE, MIN_ANGLE, MIN_ANGLE, MIN_ANGLE, MIN_ANGLE]  # 4 fingers open
    else:
        angles = [MIN_ANGLE, MIN_ANGLE, MIN_ANGLE, MIN_ANGLE, MIN_ANGLE]  # Open Palm

    gesture = classify_gesture(angles)
    debug_info = {
        "mask": hand_mask,
        "contour": contour,
        "hull": hull_pts,
        "palm_center": (cX, cY),
        "palm_radius": int(palm_r),
        "fingertips": fingertips,
        "defects_count": defects_count,
    }
    return angles, gesture, True, debug_info


# =============================================================================
# MediaPipe Wrapper (Tasks API + Legacy Solutions Fallback)
# =============================================================================
def ensure_hand_landmarker_model() -> str:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    model_path = os.path.join(script_dir, MODEL_FILENAME)
    if not os.path.exists(model_path):
        print(f"[INFO] Downloading MediaPipe HandLandmarker model to {model_path}...")
        urllib.request.urlretrieve(MODEL_URL, model_path)
        print("[INFO] Model downloaded successfully.")
    return model_path


class HandDetector:
    def __init__(self):
        self.use_legacy = hasattr(mp, "solutions")
        if self.use_legacy:
            self.hands = mp.solutions.hands.Hands(
                static_image_mode=False,
                max_num_hands=1,
                min_detection_confidence=0.6,
                min_tracking_confidence=0.6,
            )
        else:
            from mediapipe.tasks import python as mp_python
            from mediapipe.tasks.python import vision

            model_path = ensure_hand_landmarker_model()
            base_options = mp_python.BaseOptions(model_asset_path=model_path)
            options = vision.HandLandmarkerOptions(
                base_options=base_options,
                running_mode=vision.RunningMode.VIDEO,
                num_hands=1,
                min_hand_detection_confidence=0.6,
                min_hand_presence_confidence=0.6,
                min_tracking_confidence=0.6,
            )
            self.landmarker = vision.HandLandmarker.create_from_options(options)
            self._last_ts_ms = -1

    def detect(self, frame_bgr: np.ndarray):
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        if self.use_legacy:
            result = self.hands.process(rgb)
            if result.multi_hand_landmarks:
                return result.multi_hand_landmarks[0].landmark
            return None
        else:
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            ts_ms = int(time.monotonic() * 1000)
            if ts_ms <= self._last_ts_ms:
                ts_ms = self._last_ts_ms + 1
            self._last_ts_ms = ts_ms
            result = self.landmarker.detect_for_video(mp_image, ts_ms)
            if result.hand_landmarks:
                return result.hand_landmarks[0]
            return None

    def close(self):
        if self.use_legacy:
            self.hands.close()
        else:
            self.landmarker.close()


# =============================================================================
# Drawing & HUD Overlay
# =============================================================================
def draw_hand_and_hud(
    frame: np.ndarray,
    landmarks,
    angles: list[int],
    gesture: str,
    fps: float,
    hand_detected: bool,
    mode: str = "MEDIAPIPE",
    binary_debug: dict | None = None,
    roi_box: tuple[int, int, int] | None = None,
):
    h, w, _ = frame.shape

    if mode == "MEDIAPIPE" and landmarks is not None:
        pts_px = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]
        for a, b in HAND_CONNECTIONS:
            cv2.line(frame, pts_px[a], pts_px[b], (0, 220, 120), 2, cv2.LINE_AA)
        for idx, (x, y) in enumerate(pts_px):
            color = (0, 140, 255) if idx in (4, 8, 12, 16, 20) else (255, 255, 255)
            cv2.circle(frame, (x, y), 4, color, -1, cv2.LINE_AA)

    elif mode == "BINARY_CV":
        ox, oy = (roi_box[0], roi_box[1]) if roi_box is not None else (0, 0)

        # Draw interactive ROI box if active (live webcam BINARY_CV mode)
        if roi_box is not None:
            rx, ry, rsize = roi_box
            cv2.rectangle(frame, (rx, ry), (rx + rsize, ry + rsize), (0, 255, 255), 2)
            label = "Place B&W Hand Inside Box | WASD: Move, +/-: Resize, R: Reset"
            label_y = max(25, ry - 10)
            cv2.putText(frame, label, (max(10, rx - 40), label_y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 255, 255), 1, cv2.LINE_AA)

        # Draw contour, hull, palm center, and fingertips mapped to main frame
        if binary_debug is not None and "contour" in binary_debug:
            offset = np.array([[[ox, oy]]], dtype=np.int32)
            cv2.drawContours(frame, [binary_debug["contour"] + offset], -1, (0, 220, 120), 2)
            cv2.drawContours(frame, [binary_debug["hull"] + offset], -1, (255, 180, 0), 2)
            cx, cy = binary_debug["palm_center"]
            cx += ox
            cy += oy
            cv2.circle(frame, (cx, cy), 6, (0, 0, 255), -1, cv2.LINE_AA)
            cv2.circle(frame, (cx, cy), binary_debug["palm_radius"], (255, 100, 100), 1, cv2.LINE_AA)
            for fx, fy in binary_debug["fingertips"]:
                fx += ox
                fy += oy
                cv2.circle(frame, (fx, fy), 8, (0, 140, 255), -1, cv2.LINE_AA)
                cv2.line(frame, (cx, cy), (fx, fy), (0, 255, 255), 1, cv2.LINE_AA)

        # Overlay 140x140 binary mask preview thumbnail in bottom-right corner
        if binary_debug is not None and "mask" in binary_debug and h >= 160 and w >= 160:
            thumb = cv2.resize(binary_debug["mask"], (140, 140), interpolation=cv2.INTER_NEAREST)
            thumb_bgr = cv2.cvtColor(thumb, cv2.COLOR_GRAY2BGR)
            x1, y1 = w - 150, h - 150
            frame[y1:y1 + 140, x1:x1 + 140] = thumb_bgr
            cv2.rectangle(frame, (x1, y1), (x1 + 140, y1 + 140), (0, 255, 255), 1)
            cv2.putText(frame, "ROI Mask", (x1 + 5, y1 + 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)

    # Semi-transparent HUD panel
    overlay = frame.copy()
    cv2.rectangle(overlay, (10, 10), (390, 210), (20, 20, 20), -1)
    cv2.addWeighted(overlay, 0.65, frame, 0.35, 0, frame)

    status_text = f"UDP -> {UDP_IP}:{UDP_PORT} | FPS: {fps:4.1f}"
    cv2.putText(frame, status_text, (20, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 180), 1, cv2.LINE_AA)

    mode_color = (255, 210, 80) if mode == "BINARY_CV" else (120, 220, 255)
    cv2.putText(frame, f"MODE: {mode}  (Press 'm' to toggle)", (20, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.48, mode_color, 1, cv2.LINE_AA)

    gesture_color = (0, 255, 255) if hand_detected else (120, 120, 255)
    gesture_label = f"Gesture: {gesture}" if hand_detected else "Gesture: No Hand Detected"
    cv2.putText(frame, gesture_label, (20, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.60, gesture_color, 2, cv2.LINE_AA)

    names = ["Thumb ", "Index ", "Middle", "Ring  ", "Pinky "]
    for i, (name, ang) in enumerate(zip(names, angles)):
        y_pos = 112 + i * 19
        bar_len = int(_map_range(ang, MIN_ANGLE, MAX_ANGLE, 0, 140))
        cv2.putText(frame, f"{name}: {ang:3d} deg", (20, y_pos), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 235, 235), 1, cv2.LINE_AA)
        cv2.rectangle(frame, (185, y_pos - 10), (325, y_pos), (70, 70, 70), -1)
        cv2.rectangle(frame, (185, y_pos - 10), (185 + bar_len, y_pos), (0, 190, 255), -1)


# =============================================================================
# CLI Image Mode & Live Webcam Mode
# =============================================================================
def run_image_mode(image_path: str):
    if not os.path.exists(image_path):
        raise FileNotFoundError(f"Image not found: {image_path}")

    img = cv2.imread(image_path)
    if img is None:
        raise RuntimeError(f"Failed to load image: {image_path}")

    angles, gesture, found, debug_info = analyze_binary_hand(img)
    print("============================================================")
    print(" 5-DOF Robotic Hand — Binary Silhouette Image Mode")
    print(f" Image:   {image_path}")
    print(f" Gesture: {gesture} | Angles: {angles}")
    print(f" Streaming to UDP {UDP_IP}:{UDP_PORT} at {IMAGE_STREAM_HZ:.0f} Hz (Press 'q' or ESC to quit)")
    print("============================================================")

    display = img.copy()
    # Resize small images for comfortable HUD viewing
    if display.shape[1] < 480:
        scale = 640.0 / display.shape[1]
        display = cv2.resize(display, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
        angles, gesture, found, debug_info = analyze_binary_hand(display)

    draw_hand_and_hud(
        display,
        landmarks=None,
        angles=angles,
        gesture=gesture,
        fps=IMAGE_STREAM_HZ,
        hand_detected=found,
        mode="BINARY_CV",
        binary_debug=debug_info,
    )

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    payload = ",".join(str(a) for a in angles).encode("ascii")
    interval = 1.0 / IMAGE_STREAM_HZ

    try:
        while True:
            t0 = time.monotonic()
            sock.sendto(payload, (UDP_IP, UDP_PORT))
            cv2.imshow("5-DOF Robotic Hand Vision Tracker", display)
            wait_ms = max(1, int((interval - (time.monotonic() - t0)) * 1000))
            key = cv2.waitKey(wait_ms) & 0xFF
            if key == ord("q") or key == 27:
                break
    finally:
        cv2.destroyAllWindows()
        sock.close()
        print("[INFO] Image mode closed cleanly.")


def run_webcam_mode():
    print("============================================================")
    print(" 5-DOF Robotic Hand — Vision Tracker & UDP Streamer")
    print(f" Streaming to UDP {UDP_IP}:{UDP_PORT}")
    print(" Controls: 'm' = toggle MEDIAPIPE / BINARY_CV | 'q' or ESC = quit")
    print("============================================================")

    detector = HandDetector()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    cap = cv2.VideoCapture(CAMERA_INDEX)
    if not cap.isOpened():
        detector.close()
        sock.close()
        raise RuntimeError(f"Could not open webcam (index {CAMERA_INDEX}). Check macOS camera permissions.")

    mode = "MEDIAPIPE"
    last_angles = [MIN_ANGLE] * 5
    prev_time = time.monotonic()
    fps = 0.0

    # Interactive ROI state for live BINARY_CV mode (initialized on first frame)
    roi_x, roi_y, roi_size = 0, 0, 0
    roi_initialized = False

    def _reset_roi(frame_w: int, frame_h: int):
        nonlocal roi_x, roi_y, roi_size
        roi_size = max(120, int(min(frame_w, frame_h) * 0.55))
        roi_x = (frame_w - roi_size) // 2
        roi_y = (frame_h - roi_size) // 2

    def _clamp_roi(frame_w: int, frame_h: int):
        nonlocal roi_x, roi_y, roi_size
        max_size = min(frame_w, frame_h)
        roi_size = max(120, min(roi_size, max_size))
        roi_x = max(0, min(roi_x, frame_w - roi_size))
        roi_y = max(0, min(roi_y, frame_h - roi_size))

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("[WARN] Failed to read frame from camera.")
                break

            # Mirror frame horizontally (Lecture 1 standard)
            frame = cv2.flip(frame, 1)
            fh, fw, _ = frame.shape
            if not roi_initialized:
                _reset_roi(fw, fh)
                roi_initialized = True

            landmarks = None
            binary_debug = None
            active_roi = None

            if mode == "MEDIAPIPE":
                landmarks = detector.detect(frame)
                hand_detected = landmarks is not None
                if hand_detected:
                    last_angles = compute_finger_angles(landmarks)
                    gesture = classify_gesture(last_angles)
                else:
                    gesture = "Hold"
            else:
                _clamp_roi(fw, fh)
                active_roi = (roi_x, roi_y, roi_size)
                roi_crop = frame[roi_y:roi_y + roi_size, roi_x:roi_x + roi_size]
                angles_bin, gesture_bin, hand_detected, binary_debug = analyze_binary_hand(roi_crop, is_roi=True)
                if hand_detected:
                    last_angles = angles_bin
                    gesture = gesture_bin
                else:
                    gesture = "No Hand"

            # Stream comma-separated ASCII payload over UDP: "a1,a2,a3,a4,a5"
            payload = ",".join(str(a) for a in last_angles).encode("ascii")
            sock.sendto(payload, (UDP_IP, UDP_PORT))

            # Update FPS
            now = time.monotonic()
            dt = now - prev_time
            prev_time = now
            if dt > 0:
                fps = 0.85 * fps + 0.15 * (1.0 / dt) if fps > 0 else (1.0 / dt)

            # Render HUD
            draw_hand_and_hud(
                frame,
                landmarks=landmarks,
                angles=last_angles,
                gesture=gesture,
                fps=fps,
                hand_detected=hand_detected,
                mode=mode,
                binary_debug=binary_debug,
                roi_box=active_roi,
            )
            cv2.imshow("5-DOF Robotic Hand Vision Tracker", frame)

            # Key handling: 'm' toggles mode, WASD/+/-/R control ROI in BINARY_CV, 'q'/ESC exit
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or key == 27:
                break
            elif key == ord("m"):
                mode = "BINARY_CV" if mode == "MEDIAPIPE" else "MEDIAPIPE"
                print(f"[INFO] Switched mode to: {mode}")
            elif mode == "BINARY_CV":
                step = 20
                if key == ord("w"):
                    roi_y -= step
                elif key == ord("s"):
                    roi_y += step
                elif key == ord("a"):
                    roi_x -= step
                elif key == ord("d"):
                    roi_x += step
                elif key in (ord("+"), ord("=")):
                    roi_size += step
                    roi_x -= step // 2
                    roi_y -= step // 2
                elif key in (ord("-"), ord("_")):
                    roi_size -= step
                    roi_x += step // 2
                    roi_y += step // 2
                elif key == ord("r"):
                    _reset_roi(fw, fh)
                _clamp_roi(fw, fh)
    finally:
        cap.release()
        cv2.destroyAllWindows()
        detector.close()
        sock.close()
        print("[INFO] Camera and UDP socket closed cleanly.")


def main():
    parser = argparse.ArgumentParser(
        description="5-DOF Robotic Hand Vision Tracker & UDP Streamer (MediaPipe + Binary Silhouette CV)"
    )
    parser.add_argument(
        "--image",
        type=str,
        default=None,
        help="Path to a binary hand silhouette image (white hand on black background) for static UDP streaming.",
    )
    args = parser.parse_args()

    if args.image:
        run_image_mode(args.image)
    else:
        run_webcam_mode()


if __name__ == "__main__":
    main()
