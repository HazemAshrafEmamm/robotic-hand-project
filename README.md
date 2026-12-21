# 5-DOF Vision-Guided Robotic Hand Emulator

**University / Course:** Helwan National University (HNU) — *Robotic Systems Programming* (Assist. Prof. Rasha Fathy Aly Mostafa)  
**Team:** **TEAM 9** — 5-DOF Tendon-Driven Anthropomorphic Robotic Hand

An end-to-end real-time robotic hand emulation pipeline that tracks human hand gestures (and binary/line-art silhouettes) in Python, filters and visualizes them through a 3D Digital Twin in MATLAB/Simulink (Simscape Multibody), and actuates a 5-DOF tendon-driven physical robotic hand via Arduino Uno.

### Quick Links
- **Full Demo Video (2× Speed):** [Watch `Robotics_hand_video_x2.mp4`](assets/video/Robotics_hand_video_x2.mp4)
- **Full Technical Report (PDF):** [Read `Team9_Robotic_Hand_Report.pdf`](docs/Team9_Robotic_Hand_Report.pdf)

---

## Team 9

| # | Student Name | ID Code | Sub-Team |
| :---: | :--- | :---: | :--- |
| 1 | حازم أشرف امام احمد (Hazem Ashraf Emam Ahmed) | `921220042` | **Hardware & Embedded** |
| 2 | زياد محمد ثروت محمد (Ziad Mohamed Tharwat) | `921220053` | **Hardware & Embedded** |
| 3 | سلمان محمود عاشور عبد الصمد (Salman Mahmoud Ashour) | `921220057` | **Computer Vision** |
| 4 | خالد احمد أبو السعود دياب (Khaled Ahmed Abouelsoud) | `921220045` | **Computer Vision** |
| 5 | اروى سعد احمد رجب (Arwa Saad Ahmed Ragab) | `921220024` | **MATLAB Simulation** |
| 6 | حازم احمد عبد الجيد عبد اللطيف (Hazem Ahmed Abdelgied) | `921220041` | **MATLAB Simulation** |

---

## End-to-End Architecture

```text
Python (OpenCV + MediaPipe)  ──[Local UDP :5005]──►  MATLAB / Simulink  ──[USB Serial 115200]──►  Arduino Uno (5x SG90)
   hand_tracker_udp.py                                (EMA Low-Pass Filter,                       hand_v2.ino
                                                       [15, 165] Safety Clamp,
                                                       3D Digital Twin)
```

> **Integration Rule:** Python never communicates directly with the Arduino. All motion commands pass through MATLAB/Simulink for low-pass filtering, mechanical safety clamping (`[15°, 165°]`), and 3D Digital Twin synchronization.

---

## Hardware & Electronics Summary

- **Mechanism:** 5-finger articulated anthropomorphic hand with straw tendon guides, nylon fishing-line tendons, and elastic return bands.
- **Actuators:** 5× `SG90` micro-servos driven by an **Arduino Uno**.
- **Power Distribution & Dual Decoupling:** Dedicated external **`5V / 2A`** power supply with both a **`1000µF` electrolytic capacitor** (bulk current buffering against servo startup dips) and a **`0.1µF` (`100 nF`) ceramic disc capacitor** (high-frequency switching noise filtering) across the power rails, plus a mandatory **Common Ground** tied to the Arduino Uno.
- **Firmware Safety & Smooth Motion:** `hand_v2.ino` runs non-blocking smooth stepping (`2°` per `10 ms` via `millis()`), enforces mechanical safety limits `[15°, 165°]`, and handles physical servo orientation internally so Python and MATLAB always send standard logical angles (`15` = Open, `165` = Closed).

### Arduino Uno Pinout

| Servo | Finger | Arduino Pin | Physical Orientation | Logical Open → Closed |
| :---: | :--- | :---: | :---: | :---: |
| `S1` | Thumb  | **D3**  | Reversed | `15°` → `165°` |
| `S2` | Index  | **D5**  | Normal   | `15°` → `165°` |
| `S3` | Middle | **D6**  | Reversed | `15°` → `165°` |
| `S4` | Ring   | **D9**  | Reversed | `15°` → `165°` |
| `S5` | Pinky  | **D10** | Reversed | `15°` → `165°` |

### Physical Hardware Assembly & Round 1 Demo Gallery

| Physical Assembly (5× SG90, Breadboard Decoupling, Arduino Uno & Simulink) |
| :---: |
| ![Physical Hardware Assembly](assets/report_images/hardware.jpeg) |

| Open Palm | Fist | Peace | Point | OK |
| :---: | :---: | :---: | :---: | :---: |
| ![Open Palm](assets/hardware_demos/OpenPalm.jpeg) | ![Fist](assets/hardware_demos/Fist.jpeg) | ![Peace](assets/hardware_demos/Peace.jpeg) | ![Point](assets/hardware_demos/Point.jpeg) | ![OK](assets/hardware_demos/Ok.jpeg) |
| `<15,15,15,15,15>` | `<165,165,165,165,165>` | `<165,15,15,165,165>` | `<165,15,165,165,165>` | `<165,165,15,15,15>` |

---

## Simulink & MATLAB Digital Twin Gallery

| Simscape Multibody Block Diagram (`robotic_hand_twin.slx`) | Real-Time MATLAB 3D Digital Twin |
| :---: | :---: |
| ![Simulink Simscape Multibody Model](assets/report_images/simulink_blocks.png) | ![MATLAB 3D Digital Twin](assets/report_images/matlab_3d_figure.png) |

---

## Live Integration Gallery (Camera + Simulation + Hardware)

### Live `MEDIAPIPE` Mode (All 5 Round-1 Gestures)

| Open Palm (`<15,15,15,15,15>`) | Fist (`<165,165,165,165,165>`) |
| :---: | :---: |
| ![Live MediaPipe Open Palm](assets/report_images/Test%20Pro/OpenPalm.png) | ![Live MediaPipe Fist](assets/report_images/Test%20Pro/Fist.png) |

| Peace (`<165,15,15,165,165>`) | Point (`<165,15,165,165,165>`) | OK (`<165,165,15,15,15>`) |
| :---: | :---: | :---: |
| ![Live MediaPipe Peace](assets/report_images/Test%20Pro/Peace.png) | ![Live MediaPipe Point](assets/report_images/Test%20Pro/Point.png) | ![Live MediaPipe OK](assets/report_images/Test%20Pro/Ok.png) |

### Live `BINARY_CV` ROI & Static `--image` Silhouette Modes

| Live `BINARY_CV` Webcam ROI (White-on-Black Peace) | Live `BINARY_CV` Webcam ROI (Tracking Verification) |
| :---: | :---: |
| ![Live BINARY_CV ROI 1](assets/report_images/Test%20Pro/Screenshot%202026-12-21%20at%2012.42.33%E2%80%AFAM.png) | ![Live BINARY_CV ROI 2](assets/report_images/Test%20Pro/Screenshot%202026-12-21%20at%2012.42.53%E2%80%AFAM.png) |

| `--image` Black-on-White Parallel Peace (`peace_parallel_light.png`) | `--image` White-on-Black V-Shape Peace (`peace_v_dark.jpeg`) |
| :---: | :---: |
| ![CLI Image Parallel Peace](assets/report_images/Test%20Pro/Screenshot%202026-12-21%20at%2012.43.43%E2%80%AFAM.png) | ![CLI Image V-Dark Peace](assets/report_images/Test%20Pro/Screenshot%202026-12-21%20at%2012.44.39%E2%80%AFAM.png) |

---

## Project Structure

```text
RoboticsHandProject/
├── README.md
├── assets/
│   ├── hardware_demos/                # 5 physical Round-1 gesture demo photos
│   ├── report_images/                 # Simulink, MATLAB 3D, hardware assembly, & Test Pro live screenshots
│   ├── test_images/                   # Binary & line-art test silhouettes (peace_v_dark.jpeg, peace_parallel_light.png)
│   └── video/
│       └── Robotics_hand_video_x2.mp4 # Full system demo video (2x speed)
├── docs/
│   ├── Team9_Robotic_Hand_Report.pdf  # Final print-ready Technical Report (PDF)
│   └── Team9_Robotic_Hand_Report.html # Clean HTML source for the Technical Report
└── robotic_hand_project/
    ├── arduino_firmware/
    │   └── hand_v2/
    │       └── hand_v2.ino            # Arduino Uno 5x SG90 smooth-stepping firmware (115200 baud)
    ├── matlab_simulink/
    │   ├── build_hand_simscape.m      # Programmatically builds the Lecture 8 Simscape Multibody model
    │   ├── robotic_hand_twin.slx      # Generated 5-DOF 3D Simscape Multibody Digital Twin
    │   └── matlab_udp_serial_bridge.m # Real-time UDP receiver, EMA filter, 3D Twin, & Serial bridge
    └── python_vision/
        ├── hand_tracker_udp.py        # OpenCV + MediaPipe + Binary CV tracker & UDP streamer (>= 20 Hz)
        └── hand_landmarker.task       # MediaPipe HandLandmarker model (auto-downloaded if missing)
```

---

## Communication Protocol

- **Logical Angle Range:** `15` (Fully Open) to `165` (Fully Closed) for `[Thumb, Index, Middle, Ring, Pinky]`.
- **UDP Payload (Python → MATLAB):** `a1,a2,a3,a4,a5` on `127.0.0.1:5005` (e.g., `15,15,15,15,15`).
- **Serial Packet (MATLAB → Arduino):** `<a1,a2,a3,a4,a5>\n` at `115200` baud (paced at `25 Hz`).

---

## Step-by-Step Run Instructions

### 1. View or Rebuild the Simscape Multibody 3D Digital Twin
`robotic_hand_twin.slx` is pre-generated. To open it in **3D Mechanics Explorer** or rebuild it in MATLAB:
```matlab
cd robotic_hand_project/matlab_simulink
build_hand_simscape()   % Optional: regenerates robotic_hand_twin.slx
sim('robotic_hand_twin')
```

### 2. Start the MATLAB UDP-to-Serial Bridge
1. Open `robotic_hand_project/matlab_simulink/matlab_udp_serial_bridge.m` in MATLAB.
2. Configure the flags at the top of the file:
   - `ENABLE_ARDUINO = false;` → **Dry-Run Mode** (test Python → MATLAB 3D Twin without hardware).
   - `ENABLE_ARDUINO = true;` → **Live Hardware Mode** (auto-detects `/dev/cu.usbmodem*`, `/dev/cu.usbserial*`, or `COM*` and streams `<a1,a2,a3,a4,a5>` at `115200` baud).
   - `USE_SIMSCAPE_LIVE = false;` → Uses the fast real-time MATLAB 3D Digital Twin figure (set `true` to also push live angles into `robotic_hand_twin.slx`).
3. Run:
```matlab
cd robotic_hand_project/matlab_simulink
matlab_udp_serial_bridge()
```

### 3. Start the Python Vision Tracker
In a terminal from the repository root:
```bash
cd robotic_hand_project/python_vision
python3 hand_tracker_udp.py
```

#### Live Keyboard Controls
| Key | Action |
| :---: | :--- |
| `m` | Toggle between `MEDIAPIPE` (live human hand tracking) and `BINARY_CV` (B&W silhouettes & black-on-white line-art with auto-polarity detection) |
| `w` / `a` / `s` / `d` | Move the interactive ROI box up / left / down / right in `BINARY_CV` mode |
| `+` / `-` | Increase / decrease the ROI box size in `BINARY_CV` mode |
| `r` | Reset the ROI box to default centered position and size |
| `q` or `ESC` | Cleanly close the webcam window and UDP socket |

#### Static Test Image Mode (`--image`)
Test binary or line-art hand silhouettes directly without a webcam (streams at `25 Hz` over UDP):
```bash
cd robotic_hand_project/python_vision
python3 hand_tracker_udp.py --image ../../assets/test_images/peace_v_dark.jpeg
python3 hand_tracker_udp.py --image ../../assets/test_images/peace_parallel_light.png
```

Press **`Ctrl+C`** in MATLAB (or close the 3D Digital Twin window) to return the hand to Open Palm (`<15,15,15,15,15>`) and release the Serial/UDP ports cleanly.

---

## Troubleshooting (macOS)

- **Webcam won't open:** Grant Camera permission to Terminal / VS Code in *System Settings → Privacy & Security → Camera*.
- **Arduino port not found:** Run `serialportlist("available")` in MATLAB and set `ARDUINO_PORT` manually at the top of `matlab_udp_serial_bridge.m`. Ensure the Arduino IDE Serial Monitor is closed so it does not lock the port.
- **Jittery finger motion:** Lower `ALPHA` in `matlab_udp_serial_bridge.m` (e.g., `0.25` → `0.15`); for faster response, increase `ALPHA` to `0.35`.
