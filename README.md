# Cursorial Spiky Lizard Robot

**Authors:** **Mouhamed Boughrara** & **Adem Armani**

An end-to-end biomimetic cursorial running lizard robot designed in **SolidWorks**, validated in **PyBullet (240 Hz)** and **NVIDIA Isaac Lab (PhysX 5 CUDA)**, engineered with an **ERC-clean KiCad 9.0.5 ESP32-WROOM-32E electronics architecture**, and ready for **3D printing and real-time running locomotion**.

> **Full Engineering Project Report:** **[PDF Version](docs/Cursorial_Spiky_Lizard_Robot_Report.pdf)** | **[Markdown Version](docs/Cursorial_Spiky_Lizard_Robot_Report.md)**

---

## Movement Showcase (Videos & Animations)

| 1. Running Trot — 3/4 Chase View | 2. Autonomous Slalom Steering (S-Curve) |
| :---: | :---: |
| ![Running Trot Chase View](media/gifs/01_running_trot_chase_view.gif) | ![Slalom Steering Navigation](media/gifs/02_slalom_steering_navigation.gif) |
| [Download HD MP4 (`1280×720`)](media/videos/01_running_trot_chase_view.mp4) | [Download HD MP4 (`960×540`)](media/videos/02_slalom_steering_navigation.mp4) |

| 3. Side Elevation — `27 mm` Clearance & Foot Lift | 4. Top-Down — Diagonal Trot & 4-Segment Tail Wave |
| :---: | :---: |
| ![Side Profile Foot Clearance](media/gifs/03_side_profile_foot_clearance.gif) | ![Top Down Tail Wave](media/gifs/04_top_down_tail_and_gait_wave.gif) |
| [Download HD MP4 (`960×540`)](media/videos/03_side_profile_foot_clearance.mp4) | [Download HD MP4 (`960×540`)](media/videos/04_top_down_tail_and_gait_wave.mp4) |

---

## Key Engineering Highlights

| Subsystem | Specification / Verified Result |
| :--- | :--- |
| **Mechanical CAD (`SolidWorks`)** | `76.0 mm` wheelbase (`X = ±38.0, Y = ±24.5 mm`), `27.0 mm` belly ground clearance, twin-leaf elastic knee-shin flexures, digitigrade 5-claw feet, `±32.0°` collision-free hip arc (**0 SolidWorks interferences across 13 swept angles**) |
| **3D Printing (`cad/stl_3d_printing/`)** | `10` watertight millimeter STL files (`20` printed parts total), pre-oriented flat on `Z = 0` for direct slicing |
| **PyBullet 240 Hz Verification** | `0.00°` neutral roll/pitch drift (`Z = 0.0400 m`, balanced `1.034–1.132 N` foot loads); `4.0 s` trot reaches `+0.7228 m` (`180.7 mm/s` avg) with `+10.25` to `+18.40 mm` swing foot lift |
| **NVIDIA Isaac Lab (PhysX 5 CUDA)** | 21-DOF USD articulation (`final_spiky_lizard.usd`); `10.0 s` (`2000` steps @ `200 Hz`) slalom run covers **`1.252 m`** at **`125.21 mm/s` average** and **`199.12 mm/s` peak** (`10.89 W` mean power, `37.22 mm` mean height) |
| **Electronics (`KiCad 9.0.5`)** | `ESP32-WROOM-32E`, `TPS54302` (`5.08 V / 3 A` buck + `470 µF` surge cap), `AMS1117-3.3`, `MPU-6050` IMU, `2S 7.4V LiPo` protection & ADC monitor, `4× MG90S` hips + neck/tail + `PCA9685` I2C expansion (**0 ERC errors, 0 warnings**) |
| **Firmware (`ESP32 Arduino / PlatformIO`)** | Plug-and-play single-file `lizard_simple_run.ino` + full Wi-Fi AP Web Dashboard (`SpikyLizard_AP`), IMU yaw-rate stabilization, tilt E-stop (`55°`), and `6.80 V` battery cutoff |

---

## Repository Structure

```text
spiky-lizard-robot/
├── README.md                                        # Project overview (this file)
├── docs/
│   ├── Cursorial_Spiky_Lizard_Robot_Report.md       # Complete Engineering Report (Mouhamed Boughrara & Adem Armani)
│   └── images/                                      # CAD renders, STL sheet, simulation shots, circuit diagrams
├── media/
│   ├── videos/                                      # 4 HD MP4 movement videos (chase, slalom, side, top)
│   └── gifs/                                        # 4 looping GIF animations
├── cad/
│   ├── solidworks/                                  # final_spiky_lizard.SLDASM + 13 active .SLDPRT parts
│   ├── step/                                        # final_spiky_lizard.STEP universal CAD export
│   └── stl_3d_printing/                             # 10 watertight mm STLs (flat on Z=0) + 3D_PRINTING_GUIDE.txt
├── simulation/
│   ├── final_spiky_lizard.urdf                      # Authoritative 21-DOF URDF
│   ├── final_spiky_lizard.usd                       # Isaac Sim USD articulation (+ configuration/ & scene USD)
│   ├── sim_meshes/                                  # 15 right-handed Z-up meter STLs
│   ├── gait_controller.py                           # Shared 21-DOF cursorial diagonal-trot gait engine
│   ├── run_interactive_3d_simulation.py             # Real-time interactive PyBullet OpenGL 3D simulator
│   ├── verify_assembled_simulation.py               # Automated settling, foot-clearance & gait verification
│   ├── simulate_lizard_running_navigation.py        # NVIDIA Isaac Lab PhysX 5 CUDA slalom runner
│   ├── run_lizard_isaac_sim.py                      # Isaac Sim interactive USD launcher
│   ├── render_movement_videos.py                    # Reproducible multi-angle MP4 & GIF renderer
│   ├── isaac_running_telemetry.json                 # Isaac Lab 10s telemetry log
│   └── leg_clearance_report.json                    # SolidWorks ±32° collision-sweep report
├── electronics/
│   ├── kicad/                                       # ERC-clean KiCad 9.0.5 project, schematic, SVG, PDF & ERC JSON
│   ├── lizard_robot_bom.csv                         # Complete 46-row grouped BOM (65 on-board components)
│   └── CIRCUIT_AND_PARTS_DETAILS.txt                # Shopping list & ESP32 GPIO wiring table
└── firmware/
    ├── simple_arduino/                              # Zero-dependency lizard_simple_run.ino & centering sketch
    ├── platformio.ini                               # PlatformIO esp32dev configuration
    ├── include/ & src/                              # Full modular C++ firmware (Wi-Fi AP + MPU-6050 + Vbat)
    ├── lizard_robot_firmware/                       # Full Arduino IDE sketch
    ├── servo_calibration_test/                      # Bench sweep & IMU/battery test sketch
    └── python_teleop_client.py                      # PC Wi-Fi / Serial teleoperation & CSV logger
```

---

## Visual Overview

### 3D Mechanical Assembly & Printable Parts
| SolidWorks Assembly (Isometric) | Internal Hip Servo & Sweep Chamber |
| :---: | :---: |
| ![CAD Isometric](docs/images/cad_iso.png) | ![Internal Hip Transmission](docs/images/cad_internal_hip.png) |

![3D Printable STL Parts Overview](docs/images/stl_parts_overview.png)

### Dynamic Simulation & Telemetry
![Isaac Lab Multi-Panel Telemetry](docs/images/isaac_lab_telemetry.png)

### Electronics & Physical Wiring Harness
| KiCad 9.0.5 Schematic (`0` ERC Errors) | Chassis Physical Wiring Harness |
| :---: | :---: |
| ![Circuit Schematic](docs/images/circuit_schematic.png) | ![Wiring Harness](docs/images/wiring_harness_diagram.png) |

---

## Quick Start

### 1. Run the Real-Time 3D Interactive Simulation (PyBullet)
```bash
pip install pybullet numpy pillow
python simulation/run_interactive_3d_simulation.py
```
Use the right-hand sliders to adjust **Cadence (`1.0–4.0 Hz`)**, **Steer Yaw (`±25°`)**, **Tail Amplitude (`0–30°`)**, and **Follow Cam**.

To run the automated physics & foot-clearance verification:
```bash
python simulation/verify_assembled_simulation.py
```

To regenerate all 4 MP4 videos and GIF previews:
```bash
pip install imageio imageio-ffmpeg
python simulation/render_movement_videos.py
```

### 2. Run in NVIDIA Isaac Lab / Isaac Sim (PhysX 5 CUDA)
```bash
# Headless 10s PhysX 5 CUDA slalom benchmark + telemetry plot:
python simulation/simulate_lizard_running_navigation.py

# Interactive Isaac Sim viewport:
isaaclab -p simulation/run_lizard_isaac_sim.py
```

### 3. 3D Print the Robot
Load the 10 watertight millimeter STLs from [`cad/stl_3d_printing/`](cad/stl_3d_printing/) into Cura, PrusaSlicer, or Bambu Studio and follow [`3D_PRINTING_GUIDE.txt`](cad/stl_3d_printing/3D_PRINTING_GUIDE.txt) (`20` printed pieces total).

### 4. Flash the ESP32 Firmware
1. Open [`firmware/simple_arduino/lizard_calibration_center.ino`](firmware/simple_arduino/lizard_calibration_center.ino) in Arduino IDE (`Board: ESP32 Dev Module`) and flash first to center all servos to `90°` (`1500 µs`) before attaching hip couplers.
2. Flash [`firmware/simple_arduino/lizard_simple_run.ino`](firmware/simple_arduino/lizard_simple_run.ino) for immediate running trot (no extra libraries needed), or open [`firmware/lizard_robot_firmware/lizard_robot_firmware.ino`](firmware/lizard_robot_firmware/lizard_robot_firmware.ino) / `platformio.ini` for the full **Wi-Fi Web Dashboard (`http://192.168.4.1`) + MPU-6050 IMU + Battery Protection** suite.

---

## Authors & Credits

Developed by **Mouhamed Boughrara** and **Adem Armani**.
