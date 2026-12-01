# Cursorial Spiky Lizard Robot — Engineering Design, Simulation & Electronics Report

### Prepared by **Mouhamed Boughrara** & **Adem Armani**

**Project Repository:** `spiky-lizard-robot`  
**CAD Platform:** SolidWorks 2025 (`final_spiky_lizard.SLDASM` / `STEP` / Watertight `STL`)  
**Simulation Engines:** PyBullet (`240 Hz`) & NVIDIA Isaac Lab `0.41.1` / Isaac Sim `4.5.0` (PhysX 5 CUDA `200 Hz`)  
**Electronics & Firmware:** KiCad `9.0.5` (`0` ERC Errors, `0` Warnings) & `ESP32-WROOM-32E` (Arduino / PlatformIO)

---

## 1. Project Overview & Objectives

This engineering report documents the complete mechatronic development of the **Cursorial Spiky Lizard Robot**, designed and validated by **Mouhamed Boughrara** and **Adem Armani**. The objective was to engineer a biomimetic quadruped robot capable of high-speed cursorial running (rather than slow belly-crawling) while maintaining a sculpted spiky dorsal exterior, collision-free internal servo transmission chambers, physically accurate multi-body simulation, build-ready KiCad electronics, and real-time ESP32 locomotion firmware.

### Core Engineering Milestones Achieved
1. **Mechanical Redesign for Cursorial Running**: Upgraded belly ground clearance from `14.0 mm` to `27.0 mm`, introduced twin-leaf elastic knee-shin shock flexures, widened the wheelbase to `76.0 mm`, carved reinforced leg-sweep chambers with dedicated servo pockets, and proved **`0` SolidWorks native interferences (`0.000 mm³`)** across the full **`±32.0°` (`64.0°` arc)** hip envelope.
2. **Slicer-Ready 3D Printing Suite**: Exported and verified all `10` structural STL files (`20` printed pieces total) as watertight millimeter meshes oriented flat on `Z = 0`.
3. **CAD-Faithful 21-DOF Simulation & Movement Videos**: Repaired SolidWorks STL origin/selection artifacts (`0.000–0.004 mm` parametric accuracy), constructed a 22-link / 21-revolute-joint URDF and Isaac Sim USD articulation, verified zero-drift neutral settling and `+10.25` to `+18.40 mm` swing foot clearance in PyBullet (`240 Hz`), executed a `10.0 s` PhysX 5 CUDA slalom sprint (`1.252 m` traversed, `199.12 mm/s` peak) in NVIDIA Isaac Lab, and rendered four HD movement videos.
4. **ERC-Clean Electronics & ESP32 Firmware**: Designed a complete `ESP32-WROOM-32E` + `TPS54302` (`5.08 V / 3 A`) + `AMS1117-3.3` + `MPU-6050` schematic in KiCad `9.0.5` (`0` ERC errors, `0` warnings; `46` grouped BOM entries = `65` on-board parts) paired with both a simple single-file Arduino sketch and a full Wi-Fi AP + IMU + battery-protection firmware suite.

---

## 2. Mechanical CAD Design & Cursorial Upgrade (`SolidWorks`)

### 2.1 Crawler vs. Cursorial Runner Architecture

| Mechanical Parameter | Baseline Crawler | Upgraded Cursorial Runner | Engineering Impact |
| :--- | :---: | :---: | :--- |
| **Belly Ground Clearance** | `14.0 mm` | **`27.0 mm`** (`Y_ground = -38.0 mm`) | `+93%` clearance increase prevents belly impact during running heave |
| **Knee-Shin Suspension** | Rigid `21.5 mm` block | **`34.5 mm` Twin-Leaf Elastic Flexure** | Integrated `3.6 × 4.4 × 17.0 mm` spring window absorbs landing loads |
| **Femur Propulsion Vector** | Forward-skewed (`ΔX=+16, ΔZ=±42 mm`) | **Pure Radial Stroke (`ΔX=+4, ΔZ=±44 mm`)** | Maximizes propulsion lever arm and eliminates hip-chamber binding |
| **Distal Foot Geometry** | `40.5 mm` flat paddle | **`25.0 mm` Digitigrade 5-Claw Foot** | Cuts distal inertia by `48%` for `2.5 Hz` swing recovery |
| **Wheelbase & Chambers** | `72.0 mm` wheelbase, `33 mm` bay | **`76.0 mm` wheelbase (`X=±38, Z=±24.5 mm`), `36 mm` bay** | Expands collision-free hip travel from `±25°` to **`±32.0°` (`64°` arc)** |

### 2.2 Drivetrain & Interference Verification
Each hip follows a rigid physical torque path isolated from the central electronics bay by solid `4.75 mm` internal bulkheads:

`Chassis Mounting Pocket -> Fixed MG90S Housing -> Vertical Output Shaft (+Z) -> Hip Drive Coupler -> Driven Leg Root -> Ankle Joint Pin -> Digitigrade Foot`

- **Front Servos (`mg90s_servo-1, 2`)**: Mounted at `(X = +32.5, Y = -11.0, Z = ±24.5) mm` with vertical output shafts at `(X = +38.0, Z = ±24.5) mm`.
- **Rear Servos (`mg90s_servo-3, 4`)**: Mounted at `(X = -32.5, Y = -11.0, Z = ±24.5) mm`, rotated `180°` around Y so vertical output shafts align cleanly at `(X = -38.0, Z = ±24.5) mm`.
- **SolidWorks Native Interference Sweep (`simulation/leg_clearance_report.json`)**: Swept all 4 legs across `13` angles (`-32.0°` to `+32.0°`) using `doc.InterferenceDetectionManager` -> **`0` interferences (`0.000 mm³`)** at every angle.

| Complete Assembly (Isometric) | Internal Hip Servo & Sweep Chamber | Open Top Chambers Inspection |
| :---: | :---: | :---: |
| ![CAD Isometric](images/cad_iso.png) | ![Internal Hip Transmission](images/cad_internal_hip.png) | ![Top Chambers Inspection](images/cad_chambers_top.png) |

| Side Elevation (`27 mm` Clearance) | Top Orthographic View | Bottom Orthographic View |
| :---: | :---: | :---: |
| ![CAD Side](images/cad_side.png) | ![CAD Top](images/cad_top.png) | ![CAD Bottom](images/cad_bottom.png) |

---

## 3. 3D Printing Package (`cad/stl_3d_printing/`)

All `10` structural parts were exported from SolidWorks in millimeters (`0.000–0.004 mm` parametric fidelity), verified **`watertight=True`**, centered in `X/Y`, and oriented flat on `Z = 0` for direct slicing (`20` printed parts total):

![3D Printable STL Parts Overview](images/stl_parts_overview.png)

| STL File | Qty | Dimensions (`X × Y × Z mm`) | Material | Layer | Infill | Build Plate Orientation |
| :--- | :---: | :---: | :--- | :---: | :--- | :--- |
| `01_lizard_chassis_x1.stl` | `1` | `169.5 × 62.0 × 22.0` | PLA / PETG | `0.20 mm` | `25%` Gyroid | Belly flat on bed; pockets open upward |
| `02_lizard_top_cover_x1.stl` | `1` | `169.0 × 58.0 × 13.4` | PLA / PETG | `0.16 mm` | `25%` Gyroid | Inner roof flat down; spikes pointing up |
| `03_spiky_head_x1.stl` | `1` | `36.4 × 44.4 × 26.6` | PLA | `0.16 mm` | `20%` Gyroid | Jaw underside down; light tree supports |
| `04_spiky_tail_x1.stl` | `1` | `19.8 × 107.8 × 16.8` | PLA / TPU | `0.16 mm` | `20%` Gyroid | Underside flat down; spikes pointing up |
| `05_lizard_leg_left_x2.stl` | `2` | `54.0 × 35.7 × 14.5` | PETG / PLA+ | `0.16 mm` | `40%` (4 walls) | Laid flat on side for continuous flexure layers |
| `06_lizard_leg_right_x2.stl` | `2` | `54.0 × 35.7 × 14.5` | PETG / PLA+ | `0.16 mm` | `40%` (4 walls) | Laid flat on side (FR & RR legs) |
| `07_lizard_foot_left_x2.stl` | `2` | `25.0 × 26.0 × 12.5` | PLA / PETG | `0.16 mm` | `30%` Grid | Flat claw sole down; ankle column up |
| `08_lizard_foot_right_x2.stl` | `2` | `25.0 × 26.0 × 12.5` | PLA / PETG | `0.16 mm` | `30%` Grid | Flat claw sole down (FR & RR feet) |
| `09_hip_drive_coupler_x4.stl` | `4` | `10.0 × 10.0 × 4.5` | PETG / ABS | `0.12 mm` | `100%` Solid | Flat collar down on bed |
| `10_ankle_joint_pin_x4.stl` | `4` | `6.0 × 6.0 × 18.0` | PETG / ABS | `0.12 mm` | `100%` Solid | Flanged head flat down; pin vertical |

---

## 4. Multi-Physics Dynamic Simulation & Movement Analysis

### 4.1 21-DOF URDF / USD Kinematic Architecture
Using `simulation/export_clean_sim_meshes.py` and `simulation/build_sim_meshes_and_urdf.py`, all SolidWorks parts were transformed into right-handed Z-up meters (`15` meshes in `simulation/sim_meshes/`) with pure-NumPy half-space slicing splitting the `55,598`-face sculpted tail into 4 overlapping capped vertebrae (`tail_seg_1..4`). The resulting `final_spiky_lizard.urdf` (22 links, 21 revolute joints) includes:
- **4× 2-DOF Hips**: `*_hip_yaw_joint` (`±32.1°`, Z-axis) + `*_hip_lift_joint` (`±21.8°`, X-axis)
- **4× 2-DOF Leveling Ankles**: `*_ankle_yaw_joint` (`±37.2°`, Z-axis) + `*_ankle_roll_joint` (`±25.8°`, X-axis)
- **Active Head & 4-Segment Tail**: `neck_joint` (`±29.8°`) + `tail_joint_1..4` (`±20.1°` each)

### 4.2 PyBullet 240 Hz Assembly & Foot Clearance Verification
Executed via `simulation/verify_assembled_simulation.py` (`flags=URDF_USE_INERTIA_FROM_FILE`, `240 Hz`):
- **Neutral Settling (`0.5 s`)**: Settled at `(-0.0000, +0.0000, +0.0400) m` with **`-0.00°` roll / `-0.00°` pitch** and balanced normal contact forces (`FL: 1.132 N`, `FR: 1.091 N`, `RL: 1.034 N`, `RR: 1.089 N`).
- **Continuous Running Trot (`4.0 s @ 2.5 Hz`, `β = 0.50`, `θ_max = 26.0°`)**:
  - Final displacement: **`(+0.7228, -0.0065, +0.0406) m`** (**`180.7 mm/s`** average speed, `-0.66°` final yaw)
  - Dynamic stability: Base `Z ∈ [0.0388, 0.0421] m`, `Max |Roll| = 1.96°`, `Max |Pitch| = 3.54°`
  - Swing foot clearances above floor: **`FL +17.50 mm`**, **`FR +18.40 mm`**, **`RL +11.94 mm`**, **`RR +10.25 mm`**

| Assembled Neutral Isometric | Diagonal Mid-Stride Foot Lift |
| :---: | :---: |
| ![PyBullet Neutral Isometric](images/sim_iso.png) | ![PyBullet Mid-Stride Lift](images/sim_midstride.png) |

### 4.3 Movement Videos & Animated Previews
Four distinct multi-angle movement videos were rendered in `media/videos/` with inline GIF previews in `media/gifs/`:
1. **3/4 Chase Camera Running Trot** — [`01_running_trot_chase_view.mp4`](../media/videos/01_running_trot_chase_view.mp4)
2. **Autonomous S-Curve Slalom Steering** — [`02_slalom_steering_navigation.mp4`](../media/videos/02_slalom_steering_navigation.mp4)
3. **Low Side Elevation (`27 mm` Clearance & Foot Lift)** — [`03_side_profile_foot_clearance.mp4`](../media/videos/03_side_profile_foot_clearance.mp4)
4. **Top-Down Diagonal Gait & 4-Segment Tail Wave** — [`04_top_down_tail_and_gait_wave.mp4`](../media/videos/04_top_down_tail_and_gait_wave.mp4)

| Running Trot Chase View | Autonomous Slalom Steering |
| :---: | :---: |
| ![Chase View GIF](../media/gifs/01_running_trot_chase_view.gif) | ![Slalom GIF](../media/gifs/02_slalom_steering_navigation.gif) |

### 4.4 NVIDIA Isaac Lab PhysX 5 CUDA Benchmark (`10.0 s @ 200 Hz`)
Compiled `final_spiky_lizard.urdf` into native PhysX 5 USD (`simulation/final_spiky_lizard.usd`) and executed a `10.0 s` (`2000` steps @ `200 Hz`) slalom navigation run on `cuda:0` (`NVIDIA GeForce RTX 3050 6GB Laptop GPU`, `Isaac Lab 0.41.1` / `Isaac Sim 4.5.0`):

| Isaac Lab PhysX 5 CUDA Metric | Verified Result |
| :--- | :--- |
| **Total Distance Traversed (`10.0 s`)** | **`1.2521 m` (`1252.1 mm`)** |
| **Average Slalom Sprint Speed** | **`125.21 mm/s`** |
| **Peak Forward Sprint Velocity (`Vx`)** | **`199.12 mm/s`** |
| **Chassis Height `Z` (Mean / Range)** | **`37.22 mm`** (`35.49–38.40 mm`, cleanly above `27.0 mm` datum) |
| **Slalom Heading Tracking (`Yaw`)** | `+0.07°` to `-45.25°` (final `-13.35°`, XY `(1.1751, -0.4322) m`) |
| **Average Mechanical Actuation Power** | **`10.89 W`** |

![NVIDIA Isaac Lab 6-Panel Telemetry](images/isaac_lab_telemetry.png)

---

## 5. Electronics Architecture, KiCad Schematic & Bill of Materials

The onboard electronics were designed in **KiCad 9.0.5** (`electronics/kicad/lizard_robot_circuit.kicad_sch`) to fit directly inside the SolidWorks rear battery bay (`34 × 24 × 13 mm`) and central ESP32 bay (`30.5 × 24 × 3 mm`), passing KiCad ERC with **`0` errors and `0` warnings**.

### 5.1 Circuit Schematic, System Block & Physical Wiring Diagrams

![KiCad 9.0.5 Full Circuit Schematic](images/circuit_schematic.png)

| System Power & Signal Architecture | Physical Chassis Wiring Harness |
| :---: | :---: |
| ![System Block Diagram](images/circuit_block_diagram.png) | ![Physical Wiring Harness](images/wiring_harness_diagram.png) |

### 5.2 Key Subsystem Summary & ESP32-WROOM-32E GPIO Pin Map
- **Power Tree**: `2S 7.4V LiPo` (`450–650 mAh 25C`, `J1`) -> `5A PTC` polyfuse (`F1`) -> `5A` slide switch (`SW1`) -> `SS54` Schottky reverse-polarity diode (`D1`) -> **`TPS54302` synchronous buck** (`U2`, `10 µH / 4.5 A` inductor `L1`, `100 kΩ / 13.3 kΩ` feedback -> **`5.08 V / 3 A` continuous, `4.5 A` peak** + `470 µF / 10 V` surge cap `C7`, hardware UVLO `~6.2 V` on `EN`) -> **`AMS1117-3.3` LDO** (`U3`, low-noise `+3.3 V` logic & IMU rail).
- **Battery Monitoring**: `20 kΩ / 10 kΩ (1%)` voltage divider (`R1/R2` + `100 nF` `C11`) maps `6.6–8.4 V` to `2.20–2.80 V` on **`GPIO34` (`ADC1_CH6`)**, keeping ADC telemetry functional while Wi-Fi is active.
- **Actuators & Sensors**: `4× MG90S` hip servos (`J6–J9` via `220 Ω` series resistors `R11–R14`), `2×` optional neck/tail servos (`J10–J11`), **`MPU-6050` 6-DOF IMU** (`U4`, I2C `0x68`), `PCA9685` 16-ch I2C expansion (`J4`), optional `VL53L0X` ToF sensor (`J5`), UART2 RC/telemetry (`J3`), USB-UART programming (`J2`), 3 status LEDs (`D2–D4`), and low-side NPN piezo buzzer driver (`Q1 MMBT2222A` + `BZ1` + `1N4148` flyback `D5`).

| ESP32 GPIO | U1 Pin | KiCad Net | Connected Circuit | Firmware Macro |
| :---: | :---: | :--- | :--- | :--- |
| `GPIO16–19` | `27,28,30,31` | `PWM_FL/FR/RL/RR` | `R11–R14 (220R) -> J6–J9` | `PIN_PWM_FL / FR / RL / RR` |
| `GPIO25, 26` | `10, 11` | `PWM_NECK / TAIL` | `R15–R16 (220R) -> J10–J11` | `PIN_PWM_NECK / TAIL` |
| `GPIO21, 22` | `33, 36` | `I2C_SDA / SCL` | `R9–R10 (4.7k), U4, J4, J5` | `PIN_I2C_SDA / SCL` |
| `GPIO27, 32` | `12, 8` | `IMU_INT / TOF_XSHUT` | `U4 Pin 12` / `J5 Pin 5` | `PIN_IMU_INT / TOF_XSHUT` |
| `GPIO14, 13` | `13, 16` | `UART2_TX / RX` | `J3 Pins 3, 4` | `PIN_UART2_TX / RX` |
| `GPIO34` | `6` | `V_BAT_SENSE` | `R1(20k) / R2(10k) / C11` | `PIN_VBAT_ADC` (`ADC1_CH6`) |
| `GPIO2, 4, 23` | `24, 26, 37` | `LED_RUN / WARN / BUZZER` | `D3, D4, Q1 -> BZ1` | `PIN_LED_RUN / WARN / BUZZER` |

Full `46`-line grouped Bill of Materials (`65` on-board components + off-board `4× MG90S` and `2S LiPo`): [`electronics/lizard_robot_bom.csv`](../electronics/lizard_robot_bom.csv) and [`electronics/CIRCUIT_AND_PARTS_DETAILS.txt`](../electronics/CIRCUIT_AND_PARTS_DETAILS.txt).

### 5.3 Power Budget & Runtime
- **Typical Running Draw (`7.4 V` 2S LiPo, ~90% buck efficiency)**: `0.60–0.85 A` average (`~5.3 W`), peak acceleration transient `~2.3–2.8 A` (well below `11.25 A` rating of a `450 mAh 25C` pack).
- **Estimated Continuous Running Time**: **`25–35 min`** on `450 mAh` 2S LiPo (`38–50 min` on `650 mAh`), protected by `7.00 V` low-battery alarm, `6.80 V` firmware auto-park cutoff, and `~6.2 V` TPS54302 hardware UVLO.

---

## 6. ESP32 Firmware & Control Architecture

Two ready-to-upload firmware tiers are provided under `firmware/`, both verified **1:1** against the KiCad pinout and supporting ESP32 Arduino Core 2.x and 3.x LEDC PWM APIs:

1. **Simple Plug-and-Play Arduino Sketches (`firmware/simple_arduino/`)**:
   - `lizard_calibration_center.ino`: Holds all `6` servo outputs at `90°` (`1500 µs`) for accurate mechanical horn installation.
   - `lizard_simple_run.ino`: Self-contained `~140`-line single-file sketch with **zero external library dependencies**, `±30°` safety clamp, smooth `0.30 s` ramp-in, diagonal trot (`2.5 Hz`), and Serial commands (`r`, `s`, `f`, `l`, `d`, `+`, `-`).
2. **Full Production Firmware (`firmware/lizard_robot_firmware/` & `firmware/platformio.ini`)**:
   - Exact C++17 port of `gait_controller.py` (`max diff = 0.00e+00 rad` across 20 test poses) with `200 Hz` `MPU-6050` gyro-Z yaw-rate stabilization, `55°` flip/fall emergency stop, `GPIO34` 2S LiPo cutoff (`6.80 V`), Serial CLI (`115200 baud`), built-in **Wi-Fi AP (`SpikyLizard_AP`) + Web Control Dashboard (`http://192.168.4.1`)**, and PC teleoperation/CSV logger (`firmware/python_teleop_client.py`).

---

## 7. Summary of Verification Results

| Verification Gate | Tool / Script | Result |
| :--- | :--- | :--- |
| **SolidWorks Collision Envelope (`-32°..+32°`)** | `validate_full_movement_envelope.py` | **PASSED** — `0` interferences (`0.000 mm³`) across 13 poses |
| **3D-Printable STL Watertightness & Bed Check** | `verify_project_raia_package.py` (`trimesh`) | **PASSED** — `10/10` STLs watertight, `Z_min = 0.0000 mm` |
| **PyBullet 240 Hz Assembly & Foot Clearance** | `verify_assembled_simulation.py` | **PASSED** — `0.00°` neutral tilt, `180.7 mm/s` trot, `+10.25–18.40 mm` lift |
| **NVIDIA Isaac Lab PhysX 5 CUDA Slalom** | `simulate_lizard_running_navigation.py` | **PASSED** — `1.252 m` traversed, `199.12 mm/s` peak, `37.22 mm` mean height |
| **KiCad 9.0.5 Electrical Rules Check (ERC)** | `kicad-cli sch erc` | **PASSED** — `0` errors, `0` warnings (`46` grouped BOM entries) |
| **Firmware Pinout & Gait Math Cross-Check** | `verify_firmware_and_pins.py` | **PASSED** — `16/16` GPIOs matched `1:1`, `0.00e+00 rad` gait diff |

---

*End of Report — **Mouhamed Boughrara** & **Adem Armani***
