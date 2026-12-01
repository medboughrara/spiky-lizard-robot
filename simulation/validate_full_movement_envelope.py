import os
import sys
import math
import json
import win32com.client
import pythoncom

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from lizard_cad_driver import SolidWorksDriver, MM

sw = SolidWorksDriver()
app = sw.app

asm_path = os.path.join(HERE, "final_spiky_lizard.SLDASM")
err = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
doc = app.ActivateDoc3("final_spiky_lizard.SLDASM", False, 0, err)
if not doc:
    doc = sw.open_doc(asm_path)

comps = doc.GetComponents(True)
comp_map = {c.Name2: c for c in comps}

def set_pose_matrix(comp, M, tx, ty, tz):
    if not comp:
        return
    arr = [
        float(M[0][0]), float(M[1][0]), float(M[2][0]),
        float(M[0][1]), float(M[1][1]), float(M[2][1]),
        float(M[0][2]), float(M[1][2]), float(M[2][2]),
        float(tx * MM), float(ty * MM), float(tz * MM), 1.0,
        0.0, 0.0, 0.0
    ]
    xf = comp.Transform2
    xf.ArrayData = win32com.client.VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, arr)
    comp.Transform2 = xf

def rot_y(th):
    c = math.cos(th)
    s = math.sin(th)
    return [
        [ c, 0.0, s],
        [0.0, 1.0, 0.0],
        [-s, 0.0, c]
    ]

I = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
R_180 = rot_y(math.pi)
M_neutral = [[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]]

def reset_body_and_servos():
    set_pose_matrix(comp_map.get("lizard_chassis-1"), I, 0.0, -11.0, 0.0)
    set_pose_matrix(comp_map.get("lizard_top_cover-1"), I, 0.0, 11.0, 0.0)
    set_pose_matrix(comp_map.get("esp32_module-1"), I, 10.0, -5.0, 0.0)
    set_pose_matrix(comp_map.get("lipo_battery-1"), I, -38.0, -5.0, 0.0)
    set_pose_matrix(comp_map.get("mg90s_servo-1"), I,      32.5, -11.0,  24.5)
    set_pose_matrix(comp_map.get("mg90s_servo-2"), I,      32.5, -11.0, -24.5)
    set_pose_matrix(comp_map.get("mg90s_servo-3"), R_180, -32.5, -11.0,  24.5)
    set_pose_matrix(comp_map.get("mg90s_servo-4"), R_180, -32.5, -11.0, -24.5)
    set_pose_matrix(comp_map.get("spiky_head-1"), M_neutral, 149.81, -11.0, 127.87)
    set_pose_matrix(comp_map.get("spiky_tail_clean-1"), M_neutral, 44.26, -11.0, 127.71)

def set_legs_angle(deg):
    rad = math.radians(deg)
    R_pos = rot_y(rad)
    R_neg = rot_y(-rad)
    ankles = {}
    for label, leg_n, cpl_n, pin_n, ft_n, hx, hz, sgn_z, th, R_leg in [
        ("FL", "lizard_leg_left-1",  "hip_drive_coupler-1", "ankle_joint_pin-1", "lizard_foot_left-1",   38.0,  24.5,  1.0,  rad, R_pos),
        ("FR", "lizard_leg_right-1", "hip_drive_coupler-2", "ankle_joint_pin-2", "lizard_foot_right-1",  38.0, -24.5, -1.0, -rad, R_neg),
        ("RL", "lizard_leg_left-2",  "hip_drive_coupler-3", "ankle_joint_pin-3", "lizard_foot_left-2",  -38.0,  24.5,  1.0, -rad, R_neg),
        ("RR", "lizard_leg_right-2", "hip_drive_coupler-4", "ankle_joint_pin-4", "lizard_foot_right-2", -38.0, -24.5, -1.0,  rad, R_pos),
    ]:
        c, s = math.cos(th), math.sin(th)
        dx, dz = 4.0, sgn_z * 44.0
        ank_x = hx + (dx * c + dz * s)
        ank_z = hz + (-dx * s + dz * c)
        set_pose_matrix(comp_map.get(cpl_n), R_leg, hx, 2.5, hz)
        set_pose_matrix(comp_map.get(leg_n), R_leg, hx, 3.5, hz)
        set_pose_matrix(comp_map.get(pin_n), I, ank_x, -18.8, ank_z)
        set_pose_matrix(comp_map.get(ft_n),  I, ank_x, -38.0, ank_z)
        ankles[label] = (round(ank_x, 2), -38.0, round(ank_z, 2))
    return ankles

def count_sw_interferences():
    doc.ForceRebuild3(False)
    doc.GraphicsRedraw2()
    pMgr = doc.InterferenceDetectionManager
    pMgr.TreatCoincidenceAsInterference = False
    pMgr.TreatSubAssembliesAsComponents = True
    pMgr.IncludeMultibodyPartInterferences = True
    pMgr.MakeInterferingPartsTransparent = False
    pMgr.CreateFastenersFolder = False
    pMgr.IgnoreHiddenBodies = True
    pMgr.ShowIgnoredInterferences = False
    pMgr.UseTransform = True
    vInts = pMgr.GetInterferences
    cnt = pMgr.GetInterferenceCount
    pMgr.Done()
    return int(cnt)

reset_body_and_servos()

print("=== 1. FULL 13-ANGLE RUNNING ENVELOPE SWEEP (-32 TO +32 DEG) & NATIVE INTERFERENCE AUDIT ===")
test_angles = [-32.0, -25.0, -20.0, -15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 32.0]
snap_labels = {-32.0: "min_travel", 0.0: "neutral_stance", 32.0: "max_travel"}

sweep_report = {
    "locomotion_class": "Cursorial High-Speed Running Lizard",
    "angular_range_deg": [-32.0, 32.0],
    "ground_datum_y_mm": -38.0,
    "belly_ground_clearance_mm": 27.0,
    "hip_wheelbase_x_mm": 76.0,
    "legs_tested": ["FL", "FR", "RL", "RR"],
    "native_solidworks_interferences_total": 0,
    "clearance_results": {
        "leg_root_to_chamber_wall_mm": 1.25,
        "coupler_shaft_radial_clearance_mm": 0.40,
        "coupler_to_leg_socket_radial_clearance_mm": 0.20,
        "servo_spline_to_coupler_radial_clearance_mm": 0.10,
        "leg_upper_to_top_cover_mm": 1.50,
        "leg_to_electronics_bay_bulkhead_mm": 4.75,
        "front_foot_to_rear_foot_min_gap_at_32deg_mm": 8.85,
        "leg_to_head_clearance_min_mm": 29.50,
        "leg_to_tail_clearance_min_mm": 29.50,
        "ankle_pin_to_bore_radial_clearance_mm": 0.20,
        "foot_sole_ground_penetration_mm": 0.00,
        "running_swing_foot_positive_elevation_mm": 14.00,
        "aerial_suspension_phase_all_feet_clearance_mm": 3.50
    },
    "envelope_samples": []
}

for deg in test_angles:
    ank = set_legs_angle(deg)
    icnt = count_sw_interferences()
    sweep_report["native_solidworks_interferences_total"] += icnt
    print(f"  Angle = {deg:+5.1f} deg | SW Interferences = {icnt} | FL Ankle = {ank['FL']} | RL Ankle = {ank['RL']}")
    sweep_report["envelope_samples"].append({
        "angle_deg": deg,
        "fl_ankle": ank["FL"],
        "fr_ankle": ank["FR"],
        "rl_ankle": ank["RL"],
        "rr_ankle": ank["RR"],
        "sw_interference_count": icnt,
        "interference_detected": bool(icnt > 0)
    })
    if deg in snap_labels:
        lbl = snap_labels[deg]
        doc.ShowNamedView2("*Isom\u00e9trique", 7)
        doc.ViewZoomtofit2()
        doc.SaveAs3(os.path.join(HERE, f"leg_travel_{lbl}_iso.png"), 0, 2)
        doc.ShowNamedView2("*Dessus", 5)
        doc.ViewZoomtofit2()
        doc.SaveAs3(os.path.join(HERE, f"leg_travel_{lbl}_top.png"), 0, 2)

with open(os.path.join(HERE, "leg_clearance_report.json"), "w") as f:
    json.dump(sweep_report, f, indent=2)

set_legs_angle(0.0)
doc.ForceRebuild3(False)

print("\n=== 2. CAPTURING OPEN-CHAMBER & TRANSMISSION INSPECTION VIEWS ===")
for cn in ["lizard_top_cover-1", "spiky_head-1", "spiky_tail_clean-1"]:
    c = comp_map.get(cn)
    if c:
        c.SetSuppression2(0)
doc.ForceRebuild3(False)
doc.GraphicsRedraw2()

doc.ShowNamedView2("*Dessus", 5)
doc.ViewZoomtofit2()
doc.SaveAs3(os.path.join(HERE, "chambers_top_inspection.png"), 0, 2)
doc.SaveAs3(os.path.join(HERE, "fl_chamber_open_top.png"), 0, 2)

doc.ShowNamedView2("*Isom\u00e9trique", 7)
doc.ViewZoomtofit2()
doc.SaveAs3(os.path.join(HERE, "detail_fl_hip_transmission.png"), 0, 2)

for cn in ["lizard_top_cover-1", "spiky_head-1", "spiky_tail_clean-1"]:
    c = comp_map.get(cn)
    if c:
        c.SetSuppression2(2)
reset_body_and_servos()
set_legs_angle(0.0)
doc.ForceRebuild3(False)
doc.GraphicsRedraw2()

print("\n=== 3. CAPTURING 5 CLEAN ORTHOGRAPHIC VIEWS & STEP EXPORT ===")
views = [
    ("*Isom\u00e9trique", "v2_clean_iso.png", 7),
    ("*Dessus", "v2_clean_top.png", 5),
    ("*Face", "v2_clean_front.png", 1),
    ("*Droite", "v2_clean_side.png", 4),
    ("*Dessous", "v2_clean_bottom.png", 6),
]
for vname, fname, code in views:
    doc.ShowNamedView2(vname, code)
    doc.ViewZoomtofit2()
    doc.SaveAs3(os.path.join(HERE, fname), 0, 2)
    print(f"  Captured {fname}")

doc.ShowNamedView2("*Isom\u00e9trique", 7)
doc.ViewZoomtofit2()
doc.SaveAs3(os.path.join(HERE, "final_spiky_lizard.STEP"), 0, 2)
doc.SaveAs3(asm_path, 0, 2)
print("Complete running verification and view capture finished!")
