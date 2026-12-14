# 5-DOF Vision-Guided Robotic Hand Emulator — Agent Handoff Specification

## 1. Project Overview & Academic Context
- **University / Course:** Helwan National University (HNU) — *Robotic Systems Programming* (Assist. Prof. Rasha Fathy Aly Mostafa).
- **Project Track:** Division A — *5-DOF Tendon-Driven Anthropomorphic Cardboard Robotic Hand*.
- **Mandatory End-to-End Pipeline:**
  `Python (OpenCV + MediaPipe)` $\xrightarrow{\text{Local UDP}}$ `MATLAB / Simulink (Low-Pass Filter + 3D Digital Twin + Clamping)` $\xrightarrow{\text{USB Serial}}$ `Arduino Uno (5x SG90 Servos)`
- **CRITICAL INTEGRATION RULE:** Python **MUST NOT** send commands directly to the Arduino. All motion data **must** pass through MATLAB/Simulink for filtering, safety clamping, and 3D Digital Twin visualization first.
- **Academic Compliance:** Code and Simulink models must be clean, well-commented, original, and strictly aligned with the course lectures (especially **Lecture 1** for OpenCV camera capture and **Lecture 8** for Simscape Multibody 3D modeling).

---

## 2. Development Environment (Already Installed & Ready)
- **OS / Machine:** macOS (Apple Silicon — MacBook Air).
- **MATLAB:** `R2026b` (Apple Silicon) with the following toolboxes installed:
  1. `MATLAB`
  2. `Simulink`
  3. `Simscape`
  4. `Simscape Multibody`
  5. `Instrument Control Toolbox`
  6. `Robotics System Toolbox`
- **Python:** Installed with `opencv-python`, `mediapipe`, and `numpy` (`socket` is built-in).
- **Arduino Serial Port on macOS:** Typically `/dev/cu.usbmodem*` or `/dev/cu.usbserial*` (auto-detect or make easily configurable at the top of the MATLAB script).

---

## 3. Completed Work (DO NOT REDO — Hardware & Firmware Are Finalized)

### 3.1 Physical Hardware & Electronics
- **Structure:** 5-finger articulated cardboard hand with straw guides, nylon fishing-line tendons, and elastic return bands on the back of the middle 3 fingers.
- **Actuators:** 5x `SG90` micro-servos powered by an external `5V / 2A` power supply with a `1000µF` decoupling capacitor and a **Common Ground** connected to the Arduino Uno.
- **Pin Mapping (Arduino Uno):**
  - `S1` (Thumb): **D3** — Reversed physically (`165°` Open $\rightarrow$ `15°` Closed)
  - `S2` (Index): **D5** — Normal physically (`15°` Open $\rightarrow$ `165°` Closed)
  - `S3` (Middle): **D6** — Reversed physically (`165°` Open $\rightarrow$ `15°` Closed)
  - `S4` (Ring): **D9** — Reversed physically (`165°` Open $\rightarrow$ `15°` Closed)
  - `S5` (Pinky): **D10** — Reversed physically (`165°` Open $\rightarrow$ `15°` Closed)

### 3.2 Arduino Firmware (Already Uploaded & Verified)
- **Baud Rate:** `115200`
- **Packet Format:** `<a1,a2,a3,a4,a5>` (ASCII string, e.g., `<15,15,15,15,15>` or `<165,165,165,165,165>`).
- **Logical Angle Convention (Handled by Firmware):**
  - **`15`** = Fully Open finger.
  - **`165`** = Fully Closed finger.
  - **IMPORTANT:** The Arduino firmware *already* handles the physical reversal (`IS_REVERSED = {true, false, true, true, true}`) and non-blocking Smooth Stepping (`2°` per `10ms` using `millis()`). Therefore, **Python and MATLAB must always send standard logical angles (`15` = Open, `165` = Closed)** for all 5 fingers.
- **Safety Clamping Rule:** Angles must strictly stay within **`[15, 165]`** degrees to prevent SG90 gear stalling/stripping.
- **Verified Static Gesture Targets (Round 1):**
  - `Open Palm`: `<15,15,15,15,15>`
  - `Fist`: `<165,165,165,165,165>`
  - `Peace`: `<165,15,15,165,165>`
  - `Point`: `<165,15,165,165,165>`
  - `OK`: `<165,165,15,15,15>`

---

## 4. What Needs to Be Built Next

Please organize the project cleanly in a single workspace folder:
```text
robotic_hand_project/
├── python_vision/
│   └── hand_tracker_udp.py
├── matlab_simulink/
│   ├── build_hand_simscape.m        # Programmatically builds the Lecture 8 Simscape Multibody .slx model
│   ├── robotic_hand_twin.slx        # Generated 3D Simscape Multibody Digital Twin model
│   └── matlab_udp_serial_bridge.m   # Real-time UDP receiver, Low-Pass Filter, 3D Twin updater, & Serial transmitter
└── README.md                        # Step-by-step run & troubleshooting instructions
```

### Stage 1: Python Computer Vision (`python_vision/hand_tracker_udp.py`)
1. **Camera Capture (Aligned with Lecture 1):**
   - Use `cv2.VideoCapture(0)` and mirror the frame with `cv2.flip(frame, 1)`.
   - Exit cleanly on `'q'` or `ESC` (`key == 27`), calling `cap.release()` and `cv2.destroyAllWindows()`.
2. **Hand Landmark Detection:**
   - Use `mediapipe` (`mp.solutions.hands` — handle MediaPipe version compatibility cleanly) to track 1 hand (21 landmarks) in real time.
3. **Distance-Invariant Finger Flexion Angle Mapping:**
   - Compute 5 finger flexion angles (`[thumb, index, middle, ring, pinky]`) that are **invariant to camera distance** (e.g., using 3D/2D vector dot-product joint angles between finger segments, or normalizing tip-to-wrist distances by palm size such as `distance(wrist, middle_MCP)`).
   - Map each finger smoothly to **`[15, 165]`** degrees where `15` = fully extended (Open) and `165` = fully flexed (Closed).
   - Ensure all 5 Round 1 gestures (`Open Palm`, `Fist`, `Peace`, `Point`, `OK`) trigger cleanly and accurately.
4. **UDP Streaming:**
   - Stream packets via Python `socket` (`SOCK_DGRAM`) to `127.0.0.1` on port `5005` at **$\ge 20\text{ Hz}$**.
   - Recommended UDP payload format: comma-separated ASCII string `a1,a2,a3,a4,a5` (e.g., `15,15,15,15,15`) for simple, fast parsing in MATLAB.
5. **Live Visual Overlay (HUD):**
   - Draw MediaPipe hand landmarks & connections on the OpenCV window.
   - Display the 5 calculated finger angles, detected gesture label (optional bonus for clarity), and live FPS / UDP status.

### Stage 2: MATLAB / Simulink Digital Twin & Bridge (`matlab_simulink/`)
1. **3D Digital Twin in Simscape Multibody (Strictly Aligned with Lecture 8):**
   - Build a clean 5-DOF robotic hand model (`robotic_hand_twin.slx`) using the exact Lecture 8 Simscape Multibody workflow and blocks:
     - **Environment Trio:** `World Frame`, `Mechanism Configuration` (Uniform Gravity `[0 0 -9.80665] m/s^2`), and `Solver Configuration`.
     - **Solids:** `Brick Solid` (for the Palm chassis and finger links) and/or `Cylindrical Solid` (for the base/wrist), with distinct diffuse colors for visual clarity in the `3D Mechanics Explorer`.
     - **Spatial Offsets:** `Rigid Transform` blocks (Cartesian translations) so parts sit flush without overlapping.
     - **Joints:** 5 `Revolute Joint` blocks (flowing strictly from **B** base port to **F** follower port away from the World Frame), configured with **Provided Motion** actuation driven via `Simulink-PS Converter` blocks.
   - **Important:** Create a MATLAB script (`build_hand_simscape.m`) that programmatically generates and saves `robotic_hand_twin.slx` so it is 100% reproducible without manual drag-and-drop errors, and opens cleanly in `3D Mechanics Explorer`.
2. **Real-Time Bridge, Filtering & Safety (`matlab_udp_serial_bridge.m`):**
   - **UDP Receiver:** Use MATLAB's `udpport("datagram", "IPV4", "LocalPort", 5005)` to receive live packets from Python without blocking.
   - **Low-Pass Signal Filtering:** Apply an Exponential Moving Average (EMA) low-pass filter:
     `filtered_angle = alpha * raw_angle + (1 - alpha) * filtered_angle` (e.g., `alpha = 0.25`, easily tunable) to eliminate camera jitter while keeping latency low for Round 2 dynamic tracking.
   - **Mechanical Safety Clamping:** Enforce `min(max(round(filtered_angle), 15), 165)` before both simulation and hardware transmission.
   - **USB Serial Bridge:** Use `serialport(portName, 115200)` to transmit formatted packets `<a1,a2,a3,a4,a5>\n` to the Arduino Uno at a paced rate (e.g., 20–30 Hz to prevent serial buffer overrun, per Lecture 4 Rule 3).
   - **Real-Time 3D Visualization:** Synchronize the filtered angles with the 3D Digital Twin in real time (either by driving the Simscape model or providing a fast real-time MATLAB 3D plot fallback alongside the Simscape `.slx` model if live Simulink pacing causes lag on macOS).
   - **Graceful Shutdown:** Include a clean `onCleanup` handler to close the `serialport` and `udpport` properly when stopped (`Ctrl+C`), preventing locked COM/USB ports.

---

## 5. Verification Checklist for the Agent
Before finishing, verify:
- [ ] `hand_tracker_udp.py` runs on macOS, opens the webcam mirrored, displays 5 stable angles (`15`–`165`), and streams UDP packets at $\ge 20\text{ Hz}$.
- [ ] `build_hand_simscape.m` executes without errors in MATLAB R2026b and generates `robotic_hand_twin.slx` using Lecture 8 Simscape Multibody blocks (`World Frame`, `Mechanism Configuration`, `Solver Configuration`, `Brick Solid`, `Rigid Transform`, `Revolute Joint`).
- [ ] `matlab_udp_serial_bridge.m` receives UDP from Python, applies the low-pass filter and `[15, 165]` clamping, updates the 3D visualization, and sends `<a1,a2,a3,a4,a5>` over `115200` baud Serial to Arduino.
- [ ] A dry-run / simulation mode flag (`ENABLE_ARDUINO = true/false`) is included in the MATLAB bridge so the user can test Python $\rightarrow$ MATLAB even when the Arduino is unplugged.