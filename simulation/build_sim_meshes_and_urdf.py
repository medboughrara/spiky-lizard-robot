import os
import json
import math
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
RAW_DIR = os.path.join(HERE, "raw_sw_meshes")
SIM_DIR = os.path.join(HERE, "sim_meshes")
os.makedirs(SIM_DIR, exist_ok=True)

MANIFEST_PATH = os.path.join(RAW_DIR, "assembly_manifest.json")
URDF_PATH = os.path.join(HERE, "final_spiky_lizard.urdf")

# Rigid right-handed rotation from SolidWorks Assembly Y-up (mm) to URDF Z-up (m):
# (x_u, y_u, z_u) = (x_sw, -z_sw, +y_sw) * 0.001  --> det = +1.0 (preserves outward normals)
R_SW2U = np.array([
    [1.0, 0.0,  0.0],
    [0.0, 0.0, -1.0],
    [0.0, 1.0,  0.0],
], dtype=np.float64)


def parse_sw_transform(arr):
    """Extract 3x3 rotation matrix M and translation vector t_mm from SolidWorks Transform2.ArrayData."""
    M = np.array([
        [arr[0], arr[3], arr[6]],
        [arr[1], arr[4], arr[7]],
        [arr[2], arr[5], arr[8]],
    ], dtype=np.float64)
    t_mm = np.array([arr[9], arr[10], arr[11]], dtype=np.float64) * 1000.0
    return M, t_mm


def sw_part_to_urdf_world(mesh_sw_part, transform_arr, part_box_mm=None):
    """Transform a raw SolidWorks part STL (mm) -> SolidWorks assembly (mm) -> URDF world (m)."""
    m = mesh_sw_part.copy()
    verts = m.vertices.astype(np.float64)

    # Guard: if SolidWorks shifted STL to positive octant despite preference, restore part origin first
    if part_box_mm is not None and len(part_box_mm) == 6:
        sw_min = np.array(part_box_mm[0:3], dtype=np.float64)
        stl_min = verts.min(axis=0)
        if np.max(np.abs(stl_min - sw_min)) > 1.0 and np.max(np.abs(stl_min)) < 0.5:
            verts = verts + (sw_min - stl_min)

    M, t_mm = parse_sw_transform(transform_arr)
    verts_asm_mm = (M @ verts.T).T + t_mm
    verts_urdf_m = ((R_SW2U @ verts_asm_mm.T).T) * 0.001
    m.vertices = verts_urdf_m
    m.fix_normals()
    return m, verts_asm_mm


def verify_assembly_gate(manifest, raw_meshes):
    """Verify every component STL placed into SW assembly coordinates matches SW GetBox within tolerance."""
    print("=== 1. VERIFYING RAW PART -> ASSEMBLY PLACEMENT AGAINST SOLIDWORKS GETBOX ===", flush=True)
    comp_meshes_urdf = {}
    comp_map = {c["name"]: c for c in manifest["components"]}
    parts_meta = manifest["parts"]

    for cname, cinfo in sorted(comp_map.items()):
        if cinfo.get("suppressed", False):
            continue
        pname = os.path.splitext(os.path.basename(cinfo["path"]))[0]
        raw_m = raw_meshes[pname]
        pbox = parts_meta[pname]["part_box_mm"]
        # Only use pbox for positive-shift guard on parametric parts (mesh bodies have dummy GetPartBox)
        use_pbox = pbox if pname not in ("spiky_head", "spiky_tail_clean") else None
        urdf_m, verts_asm_mm = sw_part_to_urdf_world(raw_m, cinfo["transform_arr"], use_pbox)
        comp_meshes_urdf[cname] = urdf_m

        v_min = verts_asm_mm.min(axis=0)
        v_max = verts_asm_mm.max(axis=0)
        wbox = np.array(cinfo["world_box_mm"], dtype=np.float64)
        w_min, w_max = wbox[0:3], wbox[3:6]

        if pname not in ("spiky_head", "spiky_tail_clean"):
            err_min = float(np.max(np.abs(v_min - w_min)))
            err_max = float(np.max(np.abs(v_max - w_max)))
            err = max(err_min, err_max)
            print(f"  {cname:24s} | SW err={err:5.3f}mm | URDF bounds=[{urdf_m.bounds[0][0]:+.4f},{urdf_m.bounds[1][0]:+.4f}] x [{urdf_m.bounds[0][1]:+.4f},{urdf_m.bounds[1][1]:+.4f}] x [{urdf_m.bounds[0][2]:+.4f},{urdf_m.bounds[1][2]:+.4f}]m", flush=True)
            assert err < 1.5, f"Assembly placement mismatch on {cname}: {err:.3f} mm"
        else:
            # Organic mesh body: SW GetBox includes empty reference origin padding on the unselected axis
            if pname == "spiky_head":
                snout_err = abs(v_max[0] - w_max[0])
                y_err = max(abs(v_min[1] - w_min[1]), abs(v_max[1] - w_max[1]))
                z_ctr = 0.5 * (v_min[2] + v_max[2])
                print(f"  {cname:24s} | ORGANIC HEAD  snout_err={snout_err:.3f}mm y_err={y_err:.3f}mm z_ctr={z_ctr:.3f}mm | URDF X=[{urdf_m.bounds[0][0]:+.4f},{urdf_m.bounds[1][0]:+.4f}]", flush=True)
                assert snout_err < 1.5 and y_err < 1.5 and abs(z_ctr) < 1.5
                assert 72.0 <= v_min[0] <= 84.0, f"Head root X out of expected neck range: {v_min[0]}"
            else:
                tip_err = abs(v_min[0] - w_min[0])
                ymin_err = abs(v_min[1] - w_min[1])
                z_ctr = 0.5 * (v_min[2] + v_max[2])
                print(f"  {cname:24s} | ORGANIC TAIL  tip_err={tip_err:.3f}mm ymin_err={ymin_err:.3f}mm z_ctr={z_ctr:.3f}mm | URDF X=[{urdf_m.bounds[0][0]:+.4f},{urdf_m.bounds[1][0]:+.4f}]", flush=True)
                assert tip_err < 1.5 and ymin_err < 1.5 and v_max[1] <= w_max[1] + 0.5 and abs(z_ctr) < 1.5
                assert -84.0 <= v_max[0] <= -72.0, f"Tail root X out of expected clevis range: {v_max[0]}"

    return comp_meshes_urdf


def translate_copy(mesh, offset):
    m = mesh.copy()
    m.vertices = m.vertices + np.asarray(offset, dtype=np.float64)
    return m


def save_stl(mesh, name):
    out_path = os.path.join(SIM_DIR, name)
    mesh.export(out_path, file_type="stl")
    print(f"  Saved sim_meshes/{name:22s} | faces={len(mesh.faces):5d} | min={np.round(mesh.bounds[0],4)} max={np.round(mesh.bounds[1],4)}", flush=True)
    return out_path


def clip_mesh_halfspace(mesh, plane_normal, plane_origin, add_cap=True):
    """Exact pure-NumPy half-space triangle clipper keeping dot(v - origin, normal) >= 0."""
    n = np.asarray(plane_normal, dtype=np.float64)
    n = n / np.linalg.norm(n)
    o = np.asarray(plane_origin, dtype=np.float64)

    tris = mesh.vertices[mesh.faces].astype(np.float64)  # (F, 3, 3)
    d = np.einsum("fvc,c->fv", tris - o, n)              # (F, 3)
    inside = d >= 0.0
    cnt = inside.sum(axis=1)

    out_tris = []
    cap_edges = []

    # 3 vertices inside -> keep whole triangle
    mask3 = cnt == 3
    if np.any(mask3):
        out_tris.append(tris[mask3])

    # 1 vertex inside
    for idx in np.flatnonzero(cnt == 1):
        in_idx = int(np.argmax(inside[idx]))
        # Rotate cyclically so inside vertex is index 0
        tri = np.roll(tris[idx], -in_idx, axis=0)
        di = np.roll(d[idx], -in_idx)
        a, b, c = tri[0], tri[1], tri[2]
        da, db, dc = di[0], di[1], di[2]
        p_ab = a + (da / (da - db)) * (b - a)
        p_ac = a + (da / (da - dc)) * (c - a)
        out_tris.append(np.array([[a, p_ab, p_ac]], dtype=np.float64))
        cap_edges.append((p_ab, p_ac))

    # 2 vertices inside
    for idx in np.flatnonzero(cnt == 2):
        out_idx = int(np.argmin(inside[idx]))
        # Rotate cyclically so outside vertex is index 2
        shift = (2 - out_idx) % 3
        tri = np.roll(tris[idx], shift, axis=0)
        di = np.roll(d[idx], shift)
        a, b, c = tri[0], tri[1], tri[2]
        da, db, dc = di[0], di[1], di[2]
        p_ac = a + (da / (da - dc)) * (c - a)
        p_bc = b + (db / (db - dc)) * (c - b)
        out_tris.append(np.array([[a, b, p_bc], [a, p_bc, p_ac]], dtype=np.float64))
        cap_edges.append((p_bc, p_ac))

    if add_cap and cap_edges:
        pts = np.array([e[0] for e in cap_edges] + [e[1] for e in cap_edges], dtype=np.float64)
        c_cap = pts.mean(axis=0)
        cap_tris = []
        cap_normal = -n
        for p1, p2 in cap_edges:
            if np.linalg.norm(p2 - p1) < 1e-8:
                continue
            cross = np.cross(p1 - c_cap, p2 - c_cap)
            if np.dot(cross, cap_normal) >= 0.0:
                cap_tris.append([c_cap, p1, p2])
            else:
                cap_tris.append([c_cap, p2, p1])
        if cap_tris:
            out_tris.append(np.array(cap_tris, dtype=np.float64))

    if not out_tris:
        return None
    all_tris = np.concatenate(out_tris, axis=0)
    flat_verts = all_tris.reshape(-1, 3)
    flat_faces = np.arange(len(flat_verts), dtype=np.int64).reshape(-1, 3)
    clipped = trimesh.Trimesh(vertices=flat_verts, faces=flat_faces, process=True)
    clipped.fix_normals()
    return clipped


def slice_tail_segments(tail_mesh_urdf, root_x=-0.078, n_segs=4, overlap_m=0.0025):
    """Slice sculpted tail along -X into n_segs articulated overlapping segments (in Z-up meters)."""
    x_min = float(tail_mesh_urdf.bounds[0][0])
    # Equal spacing from root_x down to tip
    edges = np.linspace(root_x, x_min, n_segs + 1)
    pivots = edges[:-1]  # [x0=-0.078, x1, x2, x3]
    segs = []
    print(f"  Slicing sculpted tail (X=[{x_min:.4f}, {tail_mesh_urdf.bounds[1][0]:.4f}]) into {n_segs} segments at X={np.round(pivots,4)}:", flush=True)

    for k in range(n_segs):
        m = tail_mesh_urdf.copy()
        # Keep x <= pivots[k] + overlap (except segment 0 keeps full front inside clevis)
        if k > 0:
            x_front = float(pivots[k] + overlap_m)
            m = clip_mesh_halfspace(
                m, plane_normal=[-1.0, 0.0, 0.0], plane_origin=[x_front, 0.0, 0.0], add_cap=True
            )
        # Keep x >= edges[k+1] - 0.0005 (except last segment keeps tip)
        if k < n_segs - 1:
            x_back = float(edges[k + 1] - 0.0005)
            m = clip_mesh_halfspace(
                m, plane_normal=[1.0, 0.0, 0.0], plane_origin=[x_back, 0.0, 0.0], add_cap=True
            )
        if m is None or len(m.faces) < 20:
            raise RuntimeError(f"Tail slice {k+1} degenerate! faces={0 if m is None else len(m.faces)}")
        # Recenter in joint frame: origin at (pivots[k], 0, 0)
        m_local = translate_copy(m, [-float(pivots[k]), 0.0, 0.0])
        segs.append((float(pivots[k]), m_local))
    return segs


def write_urdf(tail_segs):
    # Tail joint origins relative to parent link frame
    t_pivots = [s[0] for s in tail_segs]
    t_origins = [t_pivots[0]] + [t_pivots[k] - t_pivots[k - 1] for k in range(1, len(tail_segs))]
    t_masses = [0.008, 0.007, 0.006, 0.005]

    leg_specs = [
        ("fl", +0.038, +0.0245, +1.0, "leg_left.stl",  "foot_left.stl"),
        ("fr", +0.038, -0.0245, -1.0, "leg_right.stl", "foot_right.stl"),
        ("rl", -0.038, +0.0245, +1.0, "leg_left.stl",  "foot_left.stl"),
        ("rr", -0.038, -0.0245, -1.0, "leg_right.stl", "foot_right.stl"),
    ]

    lines = [
        '<?xml version="1.0" encoding="utf-8"?>',
        '<robot name="final_spiky_lizard">',
        '',
        '  <!-- ================= MATERIALS ================= -->',
        '  <material name="chassis_graphite"><color rgba="0.22 0.24 0.27 1.0"/></material>',
        '  <material name="cover_green"><color rgba="0.18 0.52 0.26 1.0"/></material>',
        '  <material name="reptile_green"><color rgba="0.24 0.62 0.30 1.0"/></material>',
        '  <material name="servo_blue"><color rgba="0.12 0.32 0.78 1.0"/></material>',
        '  <material name="pcb_green"><color rgba="0.08 0.28 0.14 1.0"/></material>',
        '  <material name="lipo_pack"><color rgba="0.18 0.45 0.78 1.0"/></material>',
        '  <material name="limb_bronze"><color rgba="0.72 0.56 0.32 1.0"/></material>',
        '  <material name="foot_pad"><color rgba="0.34 0.30 0.26 1.0"/></material>',
        '',
        '  <!-- ================= BASE / CHASSIS ================= -->',
        '  <link name="base_link">',
        '    <inertial>',
        '      <origin xyz="0.0 0.0 0.002" rpy="0 0 0"/>',
        '      <mass value="0.212"/>',
        '      <inertia ixx="0.000105" ixy="0.0" ixz="0.0" iyy="0.000420" iyz="0.0" izz="0.000480"/>',
        '    </inertial>',
        '    <visual>',
        '      <origin xyz="0 0 0" rpy="0 0 0"/>',
        '      <geometry><mesh filename="sim_meshes/base_chassis.stl" scale="1 1 1"/></geometry>',
        '      <material name="chassis_graphite"/>',
        '    </visual>',
        '    <visual>',
        '      <origin xyz="0 0 0" rpy="0 0 0"/>',
        '      <geometry><mesh filename="sim_meshes/base_top_cover.stl" scale="1 1 1"/></geometry>',
        '      <material name="cover_green"/>',
        '    </visual>',
        '    <visual>',
        '      <origin xyz="0 0 0" rpy="0 0 0"/>',
        '      <geometry><mesh filename="sim_meshes/base_servos.stl" scale="1 1 1"/></geometry>',
        '      <material name="servo_blue"/>',
        '    </visual>',
        '    <visual>',
        '      <origin xyz="0 0 0" rpy="0 0 0"/>',
        '      <geometry><mesh filename="sim_meshes/base_esp32.stl" scale="1 1 1"/></geometry>',
        '      <material name="pcb_green"/>',
        '    </visual>',
        '    <visual>',
        '      <origin xyz="0 0 0" rpy="0 0 0"/>',
        '      <geometry><mesh filename="sim_meshes/base_battery.stl" scale="1 1 1"/></geometry>',
        '      <material name="lipo_pack"/>',
        '    </visual>',
        '    <collision>',
        '      <origin xyz="0.001 0.0 0.002" rpy="0 0 0"/>',
        '      <geometry><box size="0.160 0.056 0.024"/></geometry>',
        '    </collision>',
        '  </link>',
        '',
        '  <!-- ================= SCULPTED SPIKY HEAD ================= -->',
        '  <link name="head_link">',
        '    <inertial>',
        '      <origin xyz="0.020 0.0 0.002" rpy="0 0 0"/>',
        '      <mass value="0.025"/>',
        '      <inertia ixx="0.000018" ixy="0.0" ixz="0.0" iyy="0.000020" iyz="0.0" izz="0.000022"/>',
        '    </inertial>',
        '    <visual>',
        '      <origin xyz="0 0 0" rpy="0 0 0"/>',
        '      <geometry><mesh filename="sim_meshes/head_spiky.stl" scale="1 1 1"/></geometry>',
        '      <material name="reptile_green"/>',
        '    </visual>',
        '    <collision>',
        '      <origin xyz="0.020 0.0 0.002" rpy="0 0 0"/>',
        '      <geometry><box size="0.040 0.032 0.022"/></geometry>',
        '    </collision>',
        '  </link>',
        '  <joint name="neck_joint" type="revolute">',
        '    <parent link="base_link"/>',
        '    <child link="head_link"/>',
        '    <origin xyz="0.082 0.0 0.0" rpy="0 0 0"/>',
        '    <axis xyz="0 0 1"/>',
        '    <limit lower="-0.52" upper="0.52" effort="0.25" velocity="10.5"/>',
        '    <dynamics damping="0.02" friction="0.01"/>',
        '  </joint>',
        '',
        '  <!-- ================= 4x 2-DOF LEGS + 2-DOF LEVELING ANKLES ================= -->',
    ]

    for side, hx, hy, sgn_y, leg_stl, foot_stl in leg_specs:
        leg_cy = sgn_y * 0.028
        ank_y = sgn_y * 0.044
        lines.extend([
            f'  <!-- LEG {side.upper()} -->',
            f'  <link name="{side}_hip_coupler_link">',
            '    <inertial>',
            '      <origin xyz="0 0 0.001" rpy="0 0 0"/>',
            '      <mass value="0.010"/>',
            '      <inertia ixx="0.000015" ixy="0" ixz="0" iyy="0.000015" iyz="0" izz="0.000015"/>',
            '    </inertial>',
            '    <visual>',
            '      <origin xyz="0 0 0" rpy="0 0 0"/>',
            '      <geometry><mesh filename="sim_meshes/coupler.stl" scale="1 1 1"/></geometry>',
            '      <material name="limb_bronze"/>',
            '    </visual>',
            '  </link>',
            f'  <joint name="{side}_hip_yaw_joint" type="revolute">',
            '    <parent link="base_link"/>',
            f'    <child link="{side}_hip_coupler_link"/>',
            f'    <origin xyz="{hx:.4f} {hy:.4f} 0.0035" rpy="0 0 0"/>',
            '    <axis xyz="0 0 1"/>',
            '    <limit lower="-0.56" upper="0.56" effort="0.45" velocity="12.0"/>',
            '    <dynamics damping="0.015" friction="0.01"/>',
            '  </joint>',
            f'  <link name="{side}_leg_link">',
            '    <inertial>',
            f'      <origin xyz="0.002 {leg_cy:.4f} -0.010" rpy="0 0 0"/>',
            '      <mass value="0.015"/>',
            '      <inertia ixx="0.000018" ixy="0" ixz="0" iyy="0.000015" iyz="0" izz="0.000018"/>',
            '    </inertial>',
            '    <visual>',
            '      <origin xyz="0 0 0" rpy="0 0 0"/>',
            f'      <geometry><mesh filename="sim_meshes/{leg_stl}" scale="1 1 1"/></geometry>',
            '      <material name="limb_bronze"/>',
            '    </visual>',
            '    <collision>',
            f'      <origin xyz="0.002 {leg_cy:.4f} -0.007" rpy="0 0 0"/>',
            '      <geometry><box size="0.012 0.036 0.022"/></geometry>',
            '    </collision>',
            '  </link>',
            f'  <joint name="{side}_hip_lift_joint" type="revolute">',
            f'    <parent link="{side}_hip_coupler_link"/>',
            f'    <child link="{side}_leg_link"/>',
            '    <origin xyz="0 0 0" rpy="0 0 0"/>',
            '    <axis xyz="1 0 0"/>',
            '    <limit lower="-0.38" upper="0.38" effort="0.60" velocity="12.0"/>',
            '    <dynamics damping="0.015" friction="0.01"/>',
            '  </joint>',
            f'  <link name="{side}_ankle_link">',
            '    <inertial>',
            '      <origin xyz="0 0 0" rpy="0 0 0"/>',
            '      <mass value="0.010"/>',
            '      <inertia ixx="0.000015" ixy="0" ixz="0" iyy="0.000015" iyz="0" izz="0.000015"/>',
            '    </inertial>',
            '  </link>',
            f'  <joint name="{side}_ankle_yaw_joint" type="revolute">',
            f'    <parent link="{side}_leg_link"/>',
            f'    <child link="{side}_ankle_link"/>',
            f'    <origin xyz="0.0040 {ank_y:.4f} -0.02875" rpy="0 0 0"/>',
            '    <axis xyz="0 0 1"/>',
            '    <limit lower="-0.65" upper="0.65" effort="0.20" velocity="15.0"/>',
            '    <dynamics damping="0.01" friction="0.005"/>',
            '  </joint>',
            f'  <link name="{side}_foot_link">',
            '    <inertial>',
            '      <origin xyz="0.006 0.0 -0.008" rpy="0 0 0"/>',
            '      <mass value="0.010"/>',
            '      <inertia ixx="0.000015" ixy="0" ixz="0" iyy="0.000015" iyz="0" izz="0.000015"/>',
            '    </inertial>',
            '    <visual>',
            '      <origin xyz="0 0 0" rpy="0 0 0"/>',
            f'      <geometry><mesh filename="sim_meshes/{foot_stl}" scale="1 1 1"/></geometry>',
            '      <material name="foot_pad"/>',
            '    </visual>',
            '    <collision>',
            '      <origin xyz="0.007 0.0 -0.0110" rpy="0 0 0"/>',
            '      <geometry><box size="0.024 0.022 0.0035"/></geometry>',
            '    </collision>',
            '  </link>',
            f'  <joint name="{side}_ankle_roll_joint" type="revolute">',
            f'    <parent link="{side}_ankle_link"/>',
            f'    <child link="{side}_foot_link"/>',
            '    <origin xyz="0 0 0" rpy="0 0 0"/>',
            '    <axis xyz="1 0 0"/>',
            '    <limit lower="-0.45" upper="0.45" effort="0.25" velocity="15.0"/>',
            '    <dynamics damping="0.01" friction="0.005"/>',
            '  </joint>',
            '',
        ])

    lines.append('  <!-- ================= 4-SEGMENT ARTICULATED SCULPTED SPIKY TAIL ================= -->')
    for idx, (px, m_loc) in enumerate(tail_segs):
        seg_num = idx + 1
        parent = "base_link" if idx == 0 else f"tail_seg_{idx}"
        ox = t_origins[idx]
        mass = t_masses[idx]
        w_scale = 0.016 - 0.0025 * idx
        h_scale = 0.014 - 0.0020 * idx
        lines.extend([
            f'  <link name="tail_seg_{seg_num}">',
            '    <inertial>',
            '      <origin xyz="-0.012 0.0 -0.003" rpy="0 0 0"/>',
            f'      <mass value="{mass:.3f}"/>',
            '      <inertia ixx="0.000015" ixy="0" ixz="0" iyy="0.000015" iyz="0" izz="0.000015"/>',
            '    </inertial>',
            '    <visual>',
            '      <origin xyz="0 0 0" rpy="0 0 0"/>',
            f'      <geometry><mesh filename="sim_meshes/tail_seg_{seg_num}.stl" scale="1 1 1"/></geometry>',
            '      <material name="reptile_green"/>',
            '    </visual>',
            '    <collision>',
            '      <origin xyz="-0.013 0.0 -0.003" rpy="0 0 0"/>',
            f'      <geometry><box size="0.022 {w_scale:.4f} {h_scale:.4f}"/></geometry>',
            '    </collision>',
            '  </link>',
            f'  <joint name="tail_joint_{seg_num}" type="revolute">',
            f'    <parent link="{parent}"/>',
            f'    <child link="tail_seg_{seg_num}"/>',
            f'    <origin xyz="{ox:.5f} 0.0 0.0" rpy="0 0 0"/>',
            '    <axis xyz="0 0 1"/>',
            '    <limit lower="-0.35" upper="0.35" effort="0.20" velocity="15.0"/>',
            '    <dynamics damping="0.015" friction="0.005"/>',
            '  </joint>',
            '',
        ])

    lines.append('</robot>')
    with open(URDF_PATH, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"\nWrote authoritative 21-DOF URDF: {URDF_PATH}", flush=True)


def main():
    with open(MANIFEST_PATH, "r", encoding="utf-8") as f:
        manifest = json.load(f)

    raw_meshes = {}
    for pname, pinfo in manifest["parts"].items():
        raw_meshes[pname] = trimesh.load(pinfo["raw_stl"], force="mesh")

    comp_meshes = verify_assembly_gate(manifest, raw_meshes)

    print("\n=== 2. SAVING JOINT-CENTERED Z-UP METER MESHES INTO sim_meshes/ ===", flush=True)
    # Remove any stale STLs in sim_meshes first
    for old_f in os.listdir(SIM_DIR):
        if old_f.lower().endswith(".stl"):
            os.remove(os.path.join(SIM_DIR, old_f))

    # Base link parts (already in base_link frame!)
    save_stl(comp_meshes["lizard_chassis-1"], "base_chassis.stl")
    save_stl(comp_meshes["lizard_top_cover-1"], "base_top_cover.stl")
    save_stl(comp_meshes["esp32_module-1"], "base_esp32.stl")
    save_stl(comp_meshes["lipo_battery-1"], "base_battery.stl")
    servos_merged = trimesh.util.concatenate([
        comp_meshes["mg90s_servo-1"],
        comp_meshes["mg90s_servo-2"],
        comp_meshes["mg90s_servo-3"],
        comp_meshes["mg90s_servo-4"],
    ])
    save_stl(servos_merged, "base_servos.stl")

    # Head centered at neck_joint (+0.082, 0, 0)
    head_local = translate_copy(comp_meshes["spiky_head-1"], [-0.082, 0.0, 0.0])
    save_stl(head_local, "head_spiky.stl")

    # Hip coupler centered at FL hip (+0.038, +0.0245, +0.0035)
    fl_hip = np.array([+0.0380, +0.0245, +0.0035])
    fr_hip = np.array([+0.0380, -0.0245, +0.0035])
    fl_ankle = np.array([+0.0420, +0.0685, -0.02525])
    fr_ankle = np.array([+0.0420, -0.0685, -0.02525])

    coupler_local = translate_copy(comp_meshes["hip_drive_coupler-2"], -fl_hip)
    save_stl(coupler_local, "coupler.stl")

    # Left leg (URDF +Y) = SW lizard_leg_right-1 + ankle_joint_pin-2, centered at FL hip
    leg_left_world = trimesh.util.concatenate([
        comp_meshes["lizard_leg_right-1"],
        comp_meshes["ankle_joint_pin-2"],
    ])
    save_stl(translate_copy(leg_left_world, -fl_hip), "leg_left.stl")

    # Right leg (URDF -Y) = SW lizard_leg_left-1 + ankle_joint_pin-1, centered at FR hip
    leg_right_world = trimesh.util.concatenate([
        comp_meshes["lizard_leg_left-1"],
        comp_meshes["ankle_joint_pin-1"],
    ])
    save_stl(translate_copy(leg_right_world, -fr_hip), "leg_right.stl")

    # Feet centered at respective ankle pivots
    foot_left_local = translate_copy(comp_meshes["lizard_foot_right-1"], -fl_ankle)
    foot_right_local = translate_copy(comp_meshes["lizard_foot_left-1"], -fr_ankle)
    save_stl(foot_left_local, "foot_left.stl")
    save_stl(foot_right_local, "foot_right.stl")

    # Assert exact foot sole Z flush at -0.01275 m (-38.0 mm world minus -25.25 mm ankle)
    assert abs(foot_left_local.bounds[0][2] - (-0.01275)) < 1e-4, f"foot_left min_z={foot_left_local.bounds[0][2]}"
    assert abs(foot_right_local.bounds[0][2] - (-0.01275)) < 1e-4, f"foot_right min_z={foot_right_local.bounds[0][2]}"

    # Sculpted tail sliced into 4 articulated segments
    tail_segs = slice_tail_segments(comp_meshes["spiky_tail_clean-1"], root_x=-0.078, n_segs=4, overlap_m=0.0025)
    for idx, (_, m_loc) in enumerate(tail_segs):
        save_stl(m_loc, f"tail_seg_{idx+1}.stl")

    write_urdf(tail_segs)
    print("\n=== STEP 2 & 3 COMPLETE! ===", flush=True)


if __name__ == "__main__":
    main()
