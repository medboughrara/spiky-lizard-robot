import os
import sys
import time
import json
import subprocess
import numpy as np
import trimesh
import pythoncom
import win32gui
import win32con
import win32com.client

HERE = os.path.dirname(os.path.abspath(__file__))
RAW_DIR = os.path.join(HERE, "raw_sw_meshes")
os.makedirs(RAW_DIR, exist_ok=True)


def dismiss_sw_popups():
    def cb(h, _):
        try:
            if win32gui.IsWindowVisible(h):
                cls = win32gui.GetClassName(h)
                txt = win32gui.GetWindowText(h)
                if cls == "#32770" and ("SOLIDWORKS" in txt.upper() or txt != ""):
                    print(f"  Dismissing dialog HWND={h} Title='{txt}'", flush=True)
                    win32gui.PostMessage(h, win32con.WM_KEYDOWN, win32con.VK_RETURN, 0)
                    win32gui.PostMessage(h, win32con.WM_KEYUP, win32con.VK_RETURN, 0)
                    time.sleep(0.2)
                    if win32gui.IsWindow(h) and win32gui.IsWindowVisible(h):
                        win32gui.PostMessage(h, win32con.WM_CLOSE, 0, 0)
        except Exception:
            pass
    win32gui.EnumWindows(cb, None)


def connect_rot():
    rot = pythoncom.GetRunningObjectTable()
    ctx = pythoncom.CreateBindCtx()
    enum = rot.EnumRunning()
    while True:
        m = enum.Next(1)
        if not m:
            break
        name = m[0].GetDisplayName(ctx, None)
        if "SolidWorks_PID" in name or "{6AF263BB-EB9F-4176-89E9-4F892EB0CA3D}" in name.upper():
            unk = rot.GetObject(m[0])
            disp = unk.QueryInterface(pythoncom.IID_IDispatch)
            return win32com.client.Dispatch(disp)
    return None


def connect_solidworks(timeout_s=45.0):
    pythoncom.CoInitialize()
    print("=== 1. CONNECTING TO RUNNING SOLIDWORKS 2025 INSTANCE ===", flush=True)
    app = connect_rot()
    if app is None:
        try:
            app = win32com.client.GetActiveObject("SldWorks.Application")
        except Exception:
            app = None
    if app is None:
        app = win32com.client.Dispatch("SldWorks.Application")
    app.Visible = True
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        dismiss_sw_popups()
        try:
            if app.StartupProcessCompleted:
                print(f"  Connected to SolidWorks Revision {app.RevisionNumber} in {time.time() - t0:.1f}s", flush=True)
                return app
        except Exception:
            pass
        time.sleep(1.0)
    print("  Startup wait elapsed; proceeding with active handle...", flush=True)
    return app


def set_stl_export_prefs(app):
    print("=== 2. CONFIGURING SOLIDWORKS STL EXPORT PREFERENCES ===", flush=True)
    # Verified swconst.dll enum integers:
    # swUserPreferenceToggle_e:
    #   69 = swSTLBinaryFormat
    #   70 = swSTLShowInfoOnSave
    #   71 = swSTLDontTranslateToPositive
    #   72 = swSTLComponentsIntoOneFile
    #  191 = swSTLPreview
    # swUserPreferenceIntegerValue_e:
    #   78 = swSTLQuality (2 = Fine)
    #  211 = swExportStlUnits (0 = swMM)
    prefs_toggle = [
        (69, True,  "swSTLBinaryFormat"),
        (70, False, "swSTLShowInfoOnSave"),
        (71, True,  "swSTLDontTranslateToPositive"),
        (72, True,  "swSTLComponentsIntoOneFile"),
        (191, False, "swSTLPreview"),
    ]
    for eid, val, label in prefs_toggle:
        app.SetUserPreferenceToggle(eid, val)
        readback = app.GetUserPreferenceToggle(eid)
        print(f"  Toggle {label} ({eid}) = {val} (readback={readback})", flush=True)

    prefs_int = [
        (78, 2, "swSTLQuality (Fine)"),
        (211, 0, "swExportStlUnits (swMM)"),
    ]
    for eid, val, label in prefs_int:
        ok = app.SetUserPreferenceIntegerValue(eid, val)
        readback = app.GetUserPreferenceIntegerValue(eid)
        print(f"  IntVal {label} ({eid}) = {val} -> {ok} (readback={readback})", flush=True)


def close_all_docs(app):
    for _ in range(30):
        try:
            d = app.ActiveDoc
            if not d:
                break
            t = d.GetTitle
            app.CloseDoc(t)
        except Exception:
            break


def open_doc(app, filepath, doc_type):
    errors = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warnings = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    doc = app.OpenDoc6(filepath, doc_type, 1 if doc_type == 1 else 0, "", errors, warnings)
    if not doc:
        doc = app.OpenDoc6(filepath, doc_type, 0, "", errors, warnings)
    dismiss_sw_popups()
    return doc


def main():
    app = connect_solidworks(timeout_s=45.0)
    set_stl_export_prefs(app)
    close_all_docs(app)

    manifest = {
        "assembly_path": os.path.join(HERE, "final_spiky_lizard.SLDASM"),
        "components": [],
        "parts": {},
    }

    # 3. Open Assembly & record exact neutral transforms & bounding boxes
    print("\n=== 3. EXTRACTING ASSEMBLY MANIFEST (final_spiky_lizard.SLDASM) ===", flush=True)
    asm_doc = open_doc(app, manifest["assembly_path"], 2)
    if not asm_doc:
        raise RuntimeError(f"Failed to open assembly {manifest['assembly_path']}")

    asm_doc.ForceRebuild3(False)
    comps = asm_doc.GetComponents(True)
    print(f"  Assembly has {len(comps)} top-level components:", flush=True)

    for c in comps:
        cname = c.Name2
        cpath = c.GetPathName
        sup = c.IsSuppressed
        xf = c.Transform2
        arr = [float(x) for x in xf.ArrayData] if xf else None
        box = c.GetBox(False, False) if not sup else None
        box_mm = [float(v) * 1000.0 for v in box] if box else None
        t_mm = [arr[9] * 1000.0, arr[10] * 1000.0, arr[11] * 1000.0] if arr else None
        manifest["components"].append({
            "name": cname,
            "path": cpath,
            "suppressed": bool(sup),
            "transform_arr": arr,
            "world_box_mm": box_mm,
        })
        b_str = (
            f"X=[{box_mm[0]:6.2f},{box_mm[3]:6.2f}] Y=[{box_mm[1]:6.2f},{box_mm[4]:6.2f}] Z=[{box_mm[2]:6.2f},{box_mm[5]:6.2f}]"
            if box_mm else "None"
        )
        print(f"    {cname:26s} | Sup={str(sup):5s} | t_mm={np.round(t_mm, 2) if t_mm else None} | {b_str}", flush=True)

    asm_title = asm_doc.GetTitle
    app.CloseDoc(asm_title)
    close_all_docs(app)

    # 4. Export all 13 unique parts cleanly with ClearSelection2(True)
    print("\n=== 4. EXPORTING CLEAN BINARY MILLIMETER STLs FOR ALL 13 PARTS ===", flush=True)
    part_names = [
        "lizard_chassis",
        "lizard_top_cover",
        "esp32_module",
        "lipo_battery",
        "mg90s_servo",
        "hip_drive_coupler",
        "lizard_leg_left",
        "lizard_leg_right",
        "ankle_joint_pin",
        "lizard_foot_left",
        "lizard_foot_right",
        "spiky_head",
        "spiky_tail_clean",
    ]

    for pname in part_names:
        prt_path = os.path.join(HERE, f"{pname}.SLDPRT")
        stl_path = os.path.join(RAW_DIR, f"{pname}.stl")
        if os.path.exists(stl_path):
            os.remove(stl_path)

        pdoc = open_doc(app, prt_path, 1)
        if not pdoc:
            raise RuntimeError(f"Failed to open part {prt_path}")

        pdoc.ClearSelection2(True)
        pdoc.ForceRebuild3(False)
        pdoc.ClearSelection2(True)

        pbox = pdoc.GetPartBox(True)
        pbox_mm = [float(v) * 1000.0 for v in pbox] if pbox else None
        sw_extents = None
        if pbox_mm is not None and len(pbox_mm) == 6:
            sw_ext = np.array([
                pbox_mm[3] - pbox_mm[0],
                pbox_mm[4] - pbox_mm[1],
                pbox_mm[5] - pbox_mm[2],
            ], dtype=float)
            if np.all(sw_ext > 0.01) and np.all(sw_ext < 10000.0):
                sw_extents = sw_ext

        # Crucial: clear selection so SolidWorks exports the ENTIRE solid/mesh body, not a hole feature!
        pdoc.ClearSelection2(True)
        res_save = pdoc.SaveAs3(stl_path, 0, 2)
        dismiss_sw_popups()

        ptitle = pdoc.GetTitle
        app.CloseDoc(ptitle)

        if not os.path.exists(stl_path):
            raise RuntimeError(f"Failed to export STL for {pname}: {stl_path}")

        mesh = trimesh.load(stl_path, force="mesh")
        n_faces = len(mesh.faces)
        b_min = mesh.bounds[0]
        b_max = mesh.bounds[1]
        ext = mesh.extents

        ext_err = float(np.max(np.abs(ext - sw_extents))) if sw_extents is not None else 0.0
        print(
            f"  {pname:20s} | faces={n_faces:6d} | "
            f"STL min={np.round(b_min,2)} max={np.round(b_max,2)} ext={np.round(ext,2)} | "
            f"SW ext={np.round(sw_extents,2) if sw_extents is not None else 'N/A'} | err={ext_err:.3f}mm",
            flush=True
        )

        assert n_faces >= 12, f"{pname}: too few faces ({n_faces})"
        if pname not in ("spiky_head", "spiky_tail_clean") and sw_extents is not None:
            assert ext_err < 1.0, f"{pname}: STL extent mismatch {ext_err:.3f} mm vs GetPartBox!"

        manifest["parts"][pname] = {
            "sldprt": prt_path,
            "raw_stl": stl_path,
            "part_box_mm": pbox_mm,
            "stl_faces": int(n_faces),
            "stl_bounds_min_mm": [float(x) for x in b_min],
            "stl_bounds_max_mm": [float(x) for x in b_max],
            "stl_extents_mm": [float(x) for x in ext],
        }

    manifest_path = os.path.join(RAW_DIR, "assembly_manifest.json")
    with open(manifest_path, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)
    print(f"\nSaved assembly & part manifest to: {manifest_path}", flush=True)

    print("\n=== 5. CLOSING SOLIDWORKS CLEANLY TO FREE VRAM ===", flush=True)
    close_all_docs(app)
    try:
        app.ExitApp()
    except Exception as e:
        print(f"  ExitApp note: {e}", flush=True)
    time.sleep(3.0)
    dismiss_sw_popups()
    print("Clean STL export complete!", flush=True)


if __name__ == "__main__":
    main()
