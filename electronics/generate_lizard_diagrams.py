"""
Generate System Architecture Block Diagram & Physical Chassis Wiring Harness
Diagram for the Cursorial Spiky Lizard Robot (lizard_robot_v2).

Outputs (both SVG & 250-DPI PNG) to:
  - lizard_robot_v2/electronics/
  - Conversation Artifact Directory (C:\\Users\\Lenovo\\.gemini\\antigravity\\brain\\b723c475-d2cf-4fcf-9c08-5e02460ea9dd)
"""
import os
import shutil
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle, Polygon, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
ARTIFACT_DIR = r"C:\Users\Lenovo\.gemini\antigravity\brain\b723c475-d2cf-4fcf-9c08-5e02460ea9dd"
os.makedirs(HERE, exist_ok=True)
os.makedirs(ARTIFACT_DIR, exist_ok=True)


def save_both(fig, stem: str):
    png_out = os.path.join(HERE, f"{stem}.png")
    svg_out = os.path.join(HERE, f"{stem}.svg")
    fig.savefig(png_out, dpi=250, bbox_inches="tight", facecolor=fig.get_facecolor())
    fig.savefig(svg_out, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)
    if os.path.exists(ARTIFACT_DIR):
        shutil.copy2(png_out, os.path.join(ARTIFACT_DIR, f"{stem}.png"))
        shutil.copy2(svg_out, os.path.join(ARTIFACT_DIR, f"{stem}.svg"))
    print(f"Generated {png_out} & {svg_out}")


def generate_system_block_diagram():
    fig, ax = plt.subplots(figsize=(18, 11), dpi=250)
    fig.patch.set_facecolor("#0f172a")
    ax.set_facecolor("#0f172a")
    ax.set_xlim(0, 120)
    ax.set_ylim(0, 100)
    ax.axis("off")

    ax.text(60, 96.8, "CURSORIAL SPIKY LIZARD ROBOT — AVIONICS, POWER & CONTROL ARCHITECTURE",
            ha="center", va="center", color="#f8fafc", fontsize=16, fontweight="bold")
    ax.text(60, 93.8, "KiCad Schematic Single-Source-of-Truth Pinout | 2S LiPo 7.4V | TPS54302 5V/3A | AMS1117-3.3 | ESP32-WROOM-32E | MPU-6050",
            ha="center", va="center", color="#94a3b8", fontsize=10.5)

    def box(x, y, w, h, title, sub, lines, col, bg="#1e293b"):
        patch = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.35,rounding_size=1.0",
                               edgecolor=col, facecolor=bg, linewidth=1.8, zorder=3)
        ax.add_patch(patch)
        ax.text(x + w / 2, y + h - 1.9, title, ha="center", va="center", color="#f8fafc",
                fontsize=10.5, fontweight="bold", zorder=4)
        ax.text(x + w / 2, y + h - 4.1, sub, ha="center", va="center", color=col,
                fontsize=8.3, fontweight="bold", zorder=4)
        ax.plot([x + 1.0, x + w - 1.0], [y + h - 5.6, y + h - 5.6], color=col, lw=0.8, alpha=0.5, zorder=4)
        yy = y + h - 7.6
        step = max(2.1, (h - 8.5) / max(1, len(lines)))
        for ln in lines:
            ax.text(x + 1.2, yy, ln, ha="left", va="center", color="#e2e8f0",
                    fontsize=7.8, family="monospace", zorder=4)
            yy -= step

    def arrow(pts, col, lw=2.0, label="", lpos=None, ha="center", ls="-"):
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        ax.plot(xs[:-1], ys[:-1], color=col, lw=lw, linestyle=ls, zorder=2)
        ax.annotate("", xy=pts[-1], xytext=pts[-2],
                    arrowprops=dict(arrowstyle="-|>", color=col, lw=lw, shrinkA=0, shrinkB=2), zorder=2)
        if label and lpos:
            ax.text(lpos[0], lpos[1], label, color=col, fontsize=7.6, fontweight="bold",
                    ha=ha, va="center", bbox=dict(boxstyle="round,pad=0.18", facecolor="#0f172a", edgecolor="none"), zorder=5)

    # LEFT COLUMN: POWER DOMAIN
    box(3, 69, 25, 21, "BATTERY & PROTECTION", "J1 / F1 / SW1 / D1",
        [
            "J1: 2S LiPo 7.4V (450-650mAh, 25C)",
            "Range: 6.6V-8.4V | Bay: 34x24x13mm",
            "F1: 5A Resettable PTC Fuse (1812)",
            "SW1: Main Power Slide Switch (5A)",
            "D1: SS54 Schottky Reverse Prot (40V)",
            "Rails: VBAT_RAW->VBAT_FUSED->VBAT_SW->IN",
        ], "#ef4444")

    box(3, 45, 25, 20, "5V / 3A BUCK REGULATOR", "U2: TPS54302 + L1 + Bulk Caps",
        [
            "VIN: VBAT_IN (C1 10uF + C2 100nF)",
            "EN Divider: R3 100k / R4 24k (6.2V UVLO)",
            "SW -> L1 10uH (4.5A) -> +5V Rail",
            "FB Divider: R5 100k / R6 13.3k + C4 47pF",
            "Output Caps: 2x22uF + C7 470uF/10V",
        ], "#f59e0b")

    box(3, 24, 25, 17, "3.3V LOGIC LDO", "U3: AMS1117-3.3 (SOT-223)",
        [
            "Input: +5V (+ C8 10uF bypass)",
            "Output: +3V3 Low-Noise Sensor/MCU",
            "Caps: C9 22uF + C10 100nF Ceramic",
            "Power-Good LED: R17 330R + D2 Green",
        ], "#38bdf8")

    box(3, 7, 25, 13, "BATTERY ADC SENSE", "R1 20k / R2 10k / C11 100nF",
        [
            "Divider Ratio: /3.0 (V_BAT_SENSE)",
            "8.40V -> 2.80V | 6.80V Cutoff -> 2.27V",
            "Feeds ESP32 GPIO34 (ADC1_CH6)",
        ], "#a855f7")

    # CENTER COLUMN: ESP32 MCU & SERIAL/PROG
    box(36, 31, 38, 59, "MAIN FLIGHT & LOCOMOTION CONTROLLER", "U1: ESP32-WROOM-32E (Dual Core 240 MHz + Wi-Fi AP)",
        [
            "VDD (+3V3 Pin 2): C12 10uF + C13 100nF | Bay X=[-5.5..+25]mm",
            "EN (Pin 3): R7 10k PU + C14 1uF | IO0 (Pin 25): R8 10k PU",
            "----------------------------------------------------------",
            "GPIO16 (Pin 27, LEDC Ch0) -> R11 220R -> J6 MG90S FL Hip",
            "GPIO17 (Pin 28, LEDC Ch1) -> R12 220R -> J7 MG90S FR Hip",
            "GPIO18 (Pin 30, LEDC Ch2) -> R13 220R -> J8 MG90S RL Hip",
            "GPIO19 (Pin 31, LEDC Ch3) -> R14 220R -> J9 MG90S RR Hip",
            "GPIO25 (Pin 10, LEDC Ch4) -> R15 220R -> J10 Neck Opt",
            "GPIO26 (Pin 11, LEDC Ch5) -> R16 220R -> J11 Tail Opt",
            "----------------------------------------------------------",
            "GPIO21 (Pin 33) / GPIO22 (Pin 36): I2C SDA/SCL (4.7k PU)",
            "GPIO27 (Pin 12): MPU-6050 INT | GPIO32 (Pin 8): VL53L0X XSHUT",
            "GPIO34 (Pin 6, ADC1_CH6): V_BAT_SENSE (Safe w/ Wi-Fi ON)",
            "GPIO13/14 (Pins 16/13): UART2 RX/TX -> J3 RC/Telemetry",
            "GPIO2 (Pin 24) / GPIO4 (Pin 26): Blue RUN & Red WARN LEDs",
            "GPIO23 (Pin 37): Active Buzzer (Non-strapping, LOW @ boot)",
            "Unused Strapping Pins (IO0/IO5/IO12/IO15): Protected / NC",
        ], "#3b82f6")

    box(36, 7, 18, 19, "PROG & BUTTONS", "J2 (1x6) + SW2 / SW3",
        [
            "J2 Pins: +3V3, GND, TX0,",
            "  RX0, ESP_EN, ESP_BOOT",
            "SW2: RESET (EN -> GND)",
            "SW3: BOOT  (IO0 -> GND)",
        ], "#64748b")

    box(56, 7, 18, 19, "RC / TELEMETRY UART2", "J3 (Conn_01x04)",
        [
            "Pin 1: +5V  | Pin 2: GND",
            "Pin 3: UART2_TX (GPIO14)",
            "Pin 4: UART2_RX (GPIO13)",
            "Supports CRSF / SBUS / BT",
        ], "#10b981")

    # RIGHT COLUMN: ACTUATORS, IMU, EXPANSION, DIAGNOSTICS
    box(83, 62, 34, 28, "SERVO ACTUATOR OUTPUT STAGE", "R11-R16 (220R Gate) + J6-J11 (Conn_01x03)",
        [
            "Pinout: 1=Signal (Orange), 2=+5V (Red), 3=GND (Brn)",
            "J6 FL Hip MG90S -> (+38.0, +24.5) mm | Ch0 GPIO16",
            "J7 FR Hip MG90S -> (+38.0, -24.5) mm | Ch1 GPIO17",
            "J8 RL Hip MG90S -> (-38.0, +24.5) mm | Ch2 GPIO18",
            "J9 RR Hip MG90S -> (-38.0, -24.5) mm | Ch3 GPIO19",
            "J10/J11 Opt Neck & Tail Servos -> GPIO25 / GPIO26",
            "Max Mech Stroke: +/-32 deg (Nominal Trot +/-26 deg)",
        ], "#10b981")

    box(83, 40, 34, 18, "6-DOF ATTITUDE & YAW IMU", "U4: MPU-6050 (I2C 0x68, AD0=GND)",
        [
            "VDD/VLOGIC: +3V3 (C15 100nF), REGOUT C16, CPOUT C17",
            "I2C 400 kHz: SDA=GPIO21, SCL=GPIO22 (R9/R10 4.7k PU)",
            "INT -> GPIO27 | 200 Hz Complementary + Yaw Stabilization",
        ], "#38bdf8")

    box(83, 21, 34, 15, "21-DOF I2C EXPANSION & TOF", "J4 (PCA9685 16-Ch) & J5 (VL53L0X)",
        [
            "J4 (1x4): +3V3, GND, SDA, SCL -> Hip Lift / Ankles / Tail",
            "J5 (1x5): +3V3, GND, SDA, SCL, TOF_XSHUT (GPIO32)",
        ], "#06b6d4")

    box(83, 7, 34, 11, "STATUS LEDs & BUZZER DRIVER", "D2-D4 + Q1 MMBT2222A + BZ1 + D5",
        [
            "D2 PWR Green (+3V3) | D3 RUN Blue (IO2) | D4 WARN Red (IO4)",
            "GPIO23 -> R20 1k -> Q1 -> BZ1 (+5V, D5 1N4148 Flyback)",
        ], "#ec4899")

    # BUS ARROWS (Non-overlapping routed orthogonal paths)
    arrow([(15.5, 69), (15.5, 65)], "#ef4444", 2.8, "VBAT_IN", (20.2, 67))
    arrow([(28, 76), (31, 76), (31, 13.5), (28, 13.5)], "#ef4444", 1.8, "VBAT_SW", (31, 44.5))
    arrow([(15.5, 45), (15.5, 41)], "#f59e0b", 2.8, "+5V", (19.0, 43))
    arrow([(28, 56), (33, 56), (33, 86), (83, 86)], "#f59e0b", 2.4, "+5V (3A Servo Bus)", (55, 91.2))
    arrow([(28, 33), (36, 33)], "#38bdf8", 2.4)
    arrow([(28, 15), (33.5, 15), (33.5, 42), (36, 42)], "#a855f7", 1.8, "IO34 ADC", (32.0, 22))
    arrow([(45, 26), (45, 31)], "#64748b", 1.8)
    arrow([(65, 26), (65, 31)], "#10b981", 1.8)
    arrow([(74, 72), (83, 72)], "#10b981", 2.4, "6x PWM", (78.5, 74.2))
    arrow([(74, 49), (83, 49)], "#38bdf8", 2.2, "I2C+INT", (78.5, 51.5))
    arrow([(74, 38), (78.5, 38), (78.5, 28.5), (83, 28.5)], "#06b6d4", 2.0, "I2C Exp", (78.5, 34))
    arrow([(74, 33), (76.5, 33), (76.5, 12.5), (83, 12.5)], "#ec4899", 1.8)

    # Bottom Legend
    ax.text(12, 2.2, "■ 2S LiPo Battery (6.6-8.4V)", color="#ef4444", fontsize=9.5, fontweight="bold")
    ax.text(40, 2.2, "■ Regulated 5.0V / 3A Bus (TPS54302)", color="#f59e0b", fontsize=9.5, fontweight="bold")
    ax.text(70, 2.2, "■ Regulated 3.3V & I2C Bus (AMS1117)", color="#38bdf8", fontsize=9.5, fontweight="bold")
    ax.text(98, 2.2, "■ PWM / UART / Telemetry Signals", color="#10b981", fontsize=9.5, fontweight="bold")

    save_both(fig, "lizard_system_block_diagram")


def generate_wiring_harness_diagram():
    fig, ax = plt.subplots(figsize=(18, 11.5), dpi=250)
    fig.patch.set_facecolor("#ffffff")
    ax.set_facecolor("#ffffff")
    ax.set_xlim(-118, 212)
    ax.set_ylim(-112, 112)
    ax.set_aspect("equal")
    ax.axis("off")

    ax.text(47, 105, "SPIKY LIZARD CHASSIS — PHYSICAL WIRING HARNESS & BAY LAYOUT",
            ha="center", va="center", color="#0f172a", fontsize=15.5, fontweight="bold")
    ax.text(47, 98.5, "Mapped 1:1 to SolidWorks final_spiky_lizard.SLDASM (Top-Down Plan View | Units: mm | Wire Channels Isolated from Leg Sweep Chambers)",
            ha="center", va="center", color="#475569", fontsize=9.5)

    # 1. Chassis Outline (from build_chassis_with_leg_chambers.py Top Plane polygon, +X right fwd, +Z_lat up Left)
    chassis_pts = [
        (88, -8), (88, 8), (75, 10), (65, 12),
        (48, 28), (36, 30), (20, 27), (0, 26),
        (-20, 27), (-36, 30), (-48, 28), (-65, 12),
        (-75, 10), (-86, 9), (-86, -9), (-75, -10),
        (-65, -12), (-48, -28), (-36, -30), (-20, -27),
        (0, -26), (20, -27), (36, -30), (48, -28),
        (65, -12), (75, -10),
    ]
    ax.add_patch(Polygon(chassis_pts, closed=True, facecolor="#f1f5f9", edgecolor="#1e293b", lw=2.2, zorder=1))

    # Swept Leg Chambers (shaded excluded clear zones)
    for cx_list in [
        [(21, 32), (51, 32), (48, 18), (24, 18)],
        [(21, -32), (51, -32), (48, -18), (24, -18)],
        [(-51, 32), (-21, 32), (-24, 18), (-48, 18)],
        [(-51, -32), (-21, -32), (-24, -18), (-48, -18)],
    ]:
        ax.add_patch(Polygon(cx_list, closed=True, facecolor="#e2e8f0", edgecolor="#94a3b8", ls="--", lw=1.0, zorder=2))

    # Rear Battery Bay (X=-55..-21, Y=-12..12)
    ax.add_patch(Rectangle((-55, -12), 34, 24, facecolor="#fee2e2", edgecolor="#dc2626", lw=1.8, zorder=3))
    ax.text(-38, 3.0, "2S LiPo Bay\n7.4V 450-650mAh", ha="center", va="center", color="#991b1b", fontsize=8.0, fontweight="bold", zorder=4)
    ax.text(-38, -7.2, "X=[-55..-21]\nZ=[-12..+12]", ha="center", va="center", color="#b91c1c", fontsize=6.6, family="monospace", zorder=4)

    # Wire Conduit (X=-21..-6)
    ax.add_patch(Rectangle((-21, -5.5), 15.5, 11, facecolor="#fef3c7", edgecolor="#d97706", lw=1.2, ls=":", zorder=2))

    # ESP32 Carrier PCB Bay (X=-5.5..+25, Y=-12..12)
    ax.add_patch(Rectangle((-5.5, -12), 30.5, 24, facecolor="#dbeafe", edgecolor="#1d4ed8", lw=2.0, zorder=3))
    ax.text(9.75, 4.0, "ESP32-WROOM\nTPS54302+MPU", ha="center", va="center", color="#1e3a8a", fontsize=7.6, fontweight="bold", zorder=4)
    ax.text(9.75, -6.5, "X=[-5.5..+25]\nZ=[-12..+12]", ha="center", va="center", color="#1e40af", fontsize=6.5, family="monospace", zorder=4)

    # 4 MG90S Servo Pockets & Leg Links
    servo_specs = [
        ("FL Hip MG90S\n(Ch0 GPIO16)", +32.5, +24.5, +38.0, +24.5, +1),
        ("FR Hip MG90S\n(Ch1 GPIO17)", +32.5, -24.5, +38.0, -24.5, -1),
        ("RL Hip MG90S\n(Ch2 GPIO18)", -32.5, +24.5, -38.0, +24.5, +1),
        ("RR Hip MG90S\n(Ch3 GPIO19)", -32.5, -24.5, -38.0, -24.5, -1),
    ]
    for title, sx, sz, ax_x, ax_z, sgn in servo_specs:
        ax.add_patch(Rectangle((sx - 12, sz - 6.1), 24, 12.2, facecolor="#bfdbfe", edgecolor="#1e40af", lw=1.6, zorder=3))
        ax.add_patch(Circle((ax_x, ax_z), 2.8, facecolor="#f59e0b", edgecolor="#78350f", lw=1.2, zorder=5))
        ax.plot([ax_x, ax_x + 4.0], [ax_z, ax_z + sgn * 44.0], color="#b45309", lw=6.0, alpha=0.55, zorder=2)
        ax.add_patch(Circle((ax_x + 4.0, ax_z + sgn * 44.0), 3.2, facecolor="#78350f", edgecolor="#451a03", zorder=4))
        lbl_y = ax_z + sgn * 49.0
        ax.text(ax_x + 4.0, lbl_y, f"{title}\nShaft=({ax_x:+.0f},{ax_z:+.0f})mm", ha="center",
                va="bottom" if sgn > 0 else "top", color="#0f172a", fontsize=7.6, fontweight="bold")

        chan_z = sgn * 14.2
        pcb_x = 18.0 if sx > 0 else -1.0
        pcb_z = sgn * 9.5
        for wire_col, off in [("#f97316", 0.0), ("#ef4444", -0.8 * sgn), ("#78350f", +0.8 * sgn)]:
            ax.plot([sx, sx, pcb_x + off, pcb_x + off],
                    [sz, chan_z + off, chan_z + off, pcb_z],
                    color=wire_col, lw=1.5, zorder=6)

    # Power Bus J1 -> F1/SW1 -> PCB (+20 AWG Red/Black)
    ax.plot([-21, -5.5], [2.2, 2.2], color="#dc2626", lw=2.8, zorder=6)
    ax.plot([-21, -5.5], [-2.2, -2.2], color="#0f172a", lw=2.8, zorder=6)
    ax.text(-13.2, 8.2, "20 AWG\nVBAT+ / GND", ha="center", va="bottom", color="#991b1b", fontsize=7.0, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.2", facecolor="#ffffff", edgecolor="none", alpha=0.85))

    # Head & Tail Optional Servo Channels (clean callouts outside body contour)
    ax.add_patch(Circle((82.0, 0.0), 2.4, facecolor="#10b981", edgecolor="#064e3b", lw=1.4, zorder=5))
    ax.plot([25, 82], [0, 0], color="#10b981", lw=1.6, ls="-.", zorder=4)
    ax.annotate("Neck Pivot (+82mm)\nOpt J10 (GPIO25)\n+ Head I2C PCA9685",
                xy=(82, 2.5), xytext=(78, 30),
                ha="center", va="bottom", color="#065f46", fontsize=7.5, fontweight="bold",
                arrowprops=dict(arrowstyle="->", color="#059669", lw=1.2))

    ax.add_patch(Circle((-78.0, 0.0), 2.4, facecolor="#10b981", edgecolor="#064e3b", lw=1.4, zorder=5))
    ax.plot([-5.5, -78], [0, 0], color="#10b981", lw=1.6, ls="-.", zorder=4)
    ax.annotate("Tail Clevis (-78mm)\nOpt J11 (GPIO26)",
                xy=(-78, 2.5), xytext=(-85, 29),
                ha="center", va="bottom", color="#065f46", fontsize=7.5, fontweight="bold",
                arrowprops=dict(arrowstyle="->", color="#059669", lw=1.2))

    # Forward direction arrow
    ax.annotate("", xy=(104, 0), xytext=(89, 0), arrowprops=dict(arrowstyle="-|>", color="#0f172a", lw=2.5))
    ax.text(96.5, -5.5, "+X FWD", ha="center", va="top", color="#0f172a", fontsize=8.5, fontweight="bold")

    # RIGHT PANEL: HEADER PINOUT & WIRE SPEC TABLES (Generous padding so lines never touch box borders)
    def info_card(x, y, w, h, title, lines, col):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.6,rounding_size=2.0",
                                    facecolor="#f8fafc", edgecolor=col, lw=1.8, zorder=2))
        ax.text(x + 2.8, y + h - 4.2, title, ha="left", va="center", color=col, fontsize=9.2, fontweight="bold")
        ax.plot([x + 2.0, x + w - 2.0], [y + h - 7.0, y + h - 7.0], color=col, lw=0.8, alpha=0.45)
        yy = y + h - 10.5
        step = (h - 13.5) / max(1, len(lines) - 1) if len(lines) > 1 else 4.0
        step = min(4.3, step)
        for ln in lines:
            ax.text(x + 2.8, yy, ln, ha="left", va="center", color="#1e293b", fontsize=7.3, family="monospace")
            yy -= step

    info_card(114, 46, 94, 40, "PCB CONNECTOR PINOUTS (J1 - J11)",
        [
            "J1  (2S LiPo JST-PH): 1=VBAT_RAW (Red)  2=GND (Black)",
            "J2  (USB-UART Prog):  1=+3V3 2=GND 3=TX0 4=RX0 5=EN 6=IO0",
            "J3  (RC/Telem UART2): 1=+5V  2=GND 3=TX2(IO14) 4=RX2(IO13)",
            "J4  (PCA9685 21-DOF): 1=+3V3 2=GND 3=SDA(IO21) 4=SCL(IO22)",
            "J5  (VL53L0X ToF):    1..4=I2C     5=XSHUT(IO32)",
            "J6-J9   (MG90S Hips): 1=SIG(IO16-19) 2=+5V(Red) 3=GND(Brn)",
            "J10-J11 (Neck/Tail):  1=SIG(IO25/26) 2=+5V(Red) 3=GND(Brn)",
        ], "#1d4ed8")

    info_card(114, -2, 94, 41, "WIRE GAUGE & CHASSIS ROUTING RULES",
        [
            "Battery -> F1/SW1 -> TPS54302:   20 AWG Silicone (5A Peak)",
            "Buck +5V -> J6-J9 Servo Bus:     24 AWG Twisted (+470uF)",
            "Servo PWM / I2C / UART2 Signals: 28 AWG Flexible Ribbon",
            "-----------------------------------------------------------",
            "Chamber Clearance Rule: Route all servo harnesses through",
            "the 4 internal channels at Z=+/-14mm BELOW the Y=8mm floor.",
            "Keep X=[+/-21..51], |Z|>18mm 100% clear of loose wires!",
        ], "#dc2626")

    info_card(114, -50, 94, 41, "STRAPPING PINS & BATTERY PROTECTION RULES",
        [
            "R1=20k, R2=10k (1%) -> V_BAT_SENSE = V_BAT / 3.0 -> GPIO34",
            "Hardware Cutoff: TPS54302 EN divider (100k/24k) ~6.2V UVLO",
            "Software Cutoff: Auto-park Neutral & Buzzer at 6.80V",
            "-----------------------------------------------------------",
            "GPIO2 (LED_RUN) is boot strapping (no external pullup)",
            "GPIO23 Buzzer via MMBT2222A NPN + R21 10k base pulldown",
            "D5 1N4148 Flyback across BZ1 protects +5V logic rail",
        ], "#059669")

    # Wire color legend well below bottom foot labels
    ax.plot([-105, -93], [-102, -102], color="#f97316", lw=3)
    ax.text(-91, -102, "Orange: Servo PWM (IO16-19, 25, 26)", va="center", color="#0f172a", fontsize=8.5, fontweight="bold")
    ax.plot([-18, -6], [-102, -102], color="#ef4444", lw=3)
    ax.text(-4, -102, "Red: +5V Servo / VBAT Power", va="center", color="#0f172a", fontsize=8.5, fontweight="bold")
    ax.plot([56, 68], [-102, -102], color="#78350f", lw=3)
    ax.text(70, -102, "Brown/Black: Common GND", va="center", color="#0f172a", fontsize=8.5, fontweight="bold")

    save_both(fig, "lizard_wiring_harness_diagram")


if __name__ == "__main__":
    generate_system_block_diagram()
    generate_wiring_harness_diagram()
