# 5-DOF Vision-Guided Robotic Hand Emulator

**Course:** Helwan National University (HNU) — *Robotic Systems Programming* (Assist. Prof. Rasha Fathy Aly Mostafa)  
**Track:** Division A — 5-DOF Tendon-Driven Anthropomorphic Cardboard Robotic Hand

## End-to-End Architecture

```text
Python (OpenCV + MediaPipe)  ──[Local UDP :5005]──►  MATLAB / Simulink  ──[USB Serial 115200]──►  Arduino Uno (5x SG90)
   hand_tracker_udp.py                                (EMA Low-Pass Filter,                       hand_v2.ino
                                                       [15, 165] Safety Clamp,
                                                       3D Digital Twin)
```

> **Note:** Python never talks directly to the Arduino. All motion data passes through MATLAB/Simulink first.

## Project Structure

```text
robotic_hand_project/
├── python_vision/
│   ├── hand_tracker_udp.py        # OpenCV + MediaPipe tracker & UDP streamer (>= 20 Hz)
│   └── hand_landmarker.task       # MediaPipe HandLandmarker model (auto-downloaded if missing)
├── matlab_simulink/
│   ├── build_hand_simscape.m      # Programmatically builds the Lecture 8 Simscape Multibody model
│   ├── robotic_hand_twin.slx      # Generated 5-DOF 3D Simscape Multibody Digital Twin
│   └── matlab_udp_serial_bridge.m # Real-time UDP receiver, EMA filter, 3D Twin, & Serial bridge
└── README.md
```

## Angle & Packet Conventions

- **Logical Angle Range:** `15` (Fully Open) to `165` (Fully Closed) for all 5 fingers (`[Thumb, Index, Middle, Ring, Pinky]`).
- **UDP Payload (Python → MATLAB):** `a1,a2,a3,a4,a5` on `127.0.0.1:5005` (e.g., `15,15,15,15,15`).
- **Serial Packet (MATLAB → Arduino):** `<a1,a2,a3,a4,a5>\n` at `115200` baud.
- **Physical Servo Reversal:** Already handled inside `hand_v2.ino` (`IS_REVERSED = {true, false, true, true, true}`).

### Round 1 Static Gesture Targets
| Gesture   | Logical Angles (`<T,I,M,R,P>`) |
|-----------|--------------------------------|
| Open Palm | `<15,15,15,15,15>`             |
| Fist      | `<165,165,165,165,165>`        |
| Peace     | `<165,15,15,165,165>`          |
| Point     | `<165,15,165,165,165>`         |
| OK        | `<165,165,15,15,15>`           |

---

## Step-by-Step Run Instructions

### 1. View / Rebuild the Simscape Multibody 3D Digital Twin (Lecture 8)
`robotic_hand_twin.slx` is already generated. To view it in **3D Mechanics Explorer** or rebuild it:
```matlab
cd('/Users/hazemashraf/Desktop/RoboticsHandProject/robotic_hand_project/matlab_simulink')
build_hand_simscape()   % Optional: regenerates robotic_hand_twin.slx
sim('robotic_hand_twin')
```

### 2. Start the MATLAB UDP-to-Serial Bridge
1. Open `matlab_simulink/matlab_udp_serial_bridge.m` in MATLAB R2026b.
2. Check the configuration flags at the top of the file:
   - `ENABLE_ARDUINO = false;` → **Dry-Run Mode** (test Python → MATLAB 3D Twin without Arduino connected).
   - `ENABLE_ARDUINO = true;` → **Hardware Mode** (auto-detects `/dev/cu.usbmodem*` or `/dev/cu.usbserial*` and sends `<a1,a2,a3,a4,a5>` at 115200 baud).
   - `USE_SIMSCAPE_LIVE = false;` → Uses the fast real-time MATLAB 3D Digital Twin figure (set `true` to also push live angles into `robotic_hand_twin.slx`).
3. Run:
```matlab
matlab_udp_serial_bridge()
```

### 3. Start the Python Vision Tracker
In a terminal:
```bash
cd /Users/hazemashraf/Desktop/RoboticsHandProject/robotic_hand_project/python_vision
python3 hand_tracker_udp.py
```
- Press **`q`** or **`ESC`** to close the webcam window cleanly.
- Press **`Ctrl+C`** in MATLAB (or close the 3D Digital Twin figure) to release UDP & Serial ports cleanly.

---

## Troubleshooting (macOS)

- **Webcam won't open:** Grant Camera permission to Terminal / VS Code in *System Settings → Privacy & Security → Camera*.
- **Arduino port not found:** Check `serialportlist("available")` in MATLAB and set `ARDUINO_PORT = "/dev/cu.usbmodemXXXX";` manually at the top of `matlab_udp_serial_bridge.m`. Make sure the Arduino IDE Serial Monitor is closed so it does not lock the port.
- **Jittery fingers:** Lower `ALPHA` in `matlab_udp_serial_bridge.m` (e.g., from `0.25` to `0.15`). For faster response, increase `ALPHA` to `0.35`.
