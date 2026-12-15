"""Render clean, Printables/Thingiverse-ready zoomed 3D exploded assembly images.

Outputs 6 images to docs/images/:
  1. 01_exploded.png                 — Full exploded overview
  2. 02_print_orientations.png       — Print-bed orientations (flat on Z=0)
  3. 03_step1_left_clamp.png         — Step 1: Load back hardware into 02 Left Clamp
  4. 04_step2_cam_plunger.png        — Step 2: Back washer, cam (at OFF), plunger & chassis
  5. 05_step3_clutch_bezel_knob.png  — Step 3: Clutch, locking bezel, spring & wing knob
  6. 06_step4_clamshell_mount.png    — Step 4: Hinge 01 Right Clamp, clamp knob & mounted view
"""

from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import proj3d
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
import trimesh
from build123d import Axis, Part, export_stl

from build_cad import build_all, cam_bolt_positions, orient_for_print, rear_bolt_positions
from params import DEFAULT_PARAMS

OUT_DIR = Path("docs/images")


def to_mpl_mesh(part: Part, tmp_stl: Path) -> trimesh.Trimesh:
    export_stl(part, str(tmp_stl), tolerance=0.05, angular_tolerance=0.16)
    m = trimesh.load(str(tmp_stl), force="mesh")
    v = m.vertices.copy()
    # CAD (X=rear, Y=up, Z=left) -> MPL (X=rear, Y=-Z=right, Z=Y=up)
    v_mpl = np.column_stack([v[:, 0], -v[:, 2], v[:, 1]])
    return trimesh.Trimesh(vertices=v_mpl, faces=m.faces, process=False)


def raw_mesh(part: Part, tmp_stl: Path) -> trimesh.Trimesh:
    export_stl(part, str(tmp_stl), tolerance=0.06, angular_tolerance=0.18)
    return trimesh.load(str(tmp_stl), force="mesh")


def draw_mesh(ax, mesh: trimesh.Trimesh, rgb, alpha=1.0, light_dir=(0.35, -0.55, 0.75)):
    v, f, n = mesh.vertices, mesh.faces, mesh.face_normals
    ld = np.array(light_dir, dtype=float)
    ld /= np.linalg.norm(ld)
    inten = np.clip(0.38 + 0.62 * np.abs(n @ ld), 0.28, 1.0)
    fc = np.zeros((len(f), 4))
    fc[:, :3] = np.clip(inten[:, None] * np.array(rgb)[None, :], 0.0, 1.0)
    fc[:, 3] = alpha
    ax.add_collection3d(Poly3DCollection(v[f], facecolors=fc, edgecolors="none"))


def draw_meshes_merged(ax, items: list[tuple[trimesh.Trimesh, tuple[float, float, float]]], alpha=1.0, light_dir=(0.35, -0.55, 0.75)):
    """Merge multiple meshes into one Poly3DCollection so matplotlib depth-sorts every triangle cleanly."""
    ld = np.array(light_dir, dtype=float)
    ld /= np.linalg.norm(ld)
    all_tris = []
    all_fc = []
    for mesh, rgb in items:
        v, f, n = mesh.vertices, mesh.faces, mesh.face_normals
        inten = np.clip(0.38 + 0.62 * np.abs(n @ ld), 0.28, 1.0)
        fc = np.zeros((len(f), 4))
        fc[:, :3] = np.clip(inten[:, None] * np.array(rgb)[None, :], 0.0, 1.0)
        fc[:, 3] = alpha
        all_tris.append(v[f])
        all_fc.append(fc)
    ax.add_collection3d(Poly3DCollection(np.concatenate(all_tris, axis=0), facecolors=np.concatenate(all_fc, axis=0), edgecolors="none"))


def clean_3d(ax):
    ax.set_axis_off()
    ax.grid(False)


def add_callout_2d(
    ax,
    txt: str,
    xy_frac: tuple[float, float],
    p_tip: tuple[float, float, float],
    ec: str = "#4a5568",
    fc: str = "white",
    fs: float = 10.5,
    ha: str = "center",
    va: str = "center",
    rad: float = 0.04,
):
    """Project a 3D anchor tip to 2D axes data coords and draw a crisp foreground callout."""
    x2, y2, _ = proj3d.proj_transform(p_tip[0], p_tip[1], p_tip[2], ax.get_proj())
    ax.annotate(
        txt,
        xy=(x2, y2),
        xycoords="data",
        xytext=xy_frac,
        textcoords="axes fraction",
        fontsize=fs,
        fontweight="bold",
        ha=ha,
        va=va,
        color="#1a202c",
        bbox=dict(boxstyle="round,pad=0.35", facecolor=fc, edgecolor=ec, lw=1.45, alpha=0.98),
        arrowprops=dict(
            arrowstyle="-|>",
            color=ec,
            lw=1.55,
            shrinkA=2,
            shrinkB=3,
            connectionstyle=f"arc3,rad={rad}",
        ),
        zorder=100,
    )


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    tmp_stl = OUT_DIR / "_tmp.stl"
    p = DEFAULT_PARAMS
    parts = build_all(p)

    # Color scheme matching ASA (charcoal/slate/gray) + PETG (red knobs, yellow text) + bright internals
    pal = {
        "01_clamp_right": (0.23, 0.26, 0.31),
        "02_clamp_left": (0.33, 0.37, 0.43),
        "03_chassis_plate": (0.45, 0.49, 0.56),
        "03b_chassis_plate_text": (0.98, 0.84, 0.10),
        "04_spiral_cam_hub": (0.16, 0.56, 0.88),
        "05_guided_plunger": (0.22, 0.66, 0.44),
        "06_locking_bezel": (0.56, 0.44, 0.78),
        "07_wing_knob": (0.86, 0.18, 0.16),
        "08_clamp_thumbknob": (0.86, 0.18, 0.16),
        "09a_friction_washer_back": (0.72, 0.46, 0.18),
        "09b_friction_washer_front": (0.72, 0.46, 0.18),
    }

    # =========================================================================
    # 1. FULL EXPLODED OVERVIEW (larger, punchy callouts)
    # =========================================================================
    z_off = {
        "01_clamp_right": -75.0,
        "02_clamp_left": 0.0,
        "09a_friction_washer_back": 54.0,
        "04_spiral_cam_hub": 96.0,
        "05_guided_plunger": 106.0,
        "03_chassis_plate": 176.0,
        "03b_chassis_plate_text": 176.0,
        "09b_friction_washer_front": 224.0,
        "06_locking_bezel": 274.0,
        "07_wing_knob": 344.0,
        "08_clamp_thumbknob": 70.0,
    }
    fig = plt.figure(figsize=(16.5, 8.2), dpi=160)
    ax = fig.add_subplot(111, projection="3d")
    for k, dz in z_off.items():
        draw_mesh(ax, to_mpl_mesh(parts[k].translate((0, 0, dz)), tmp_stl), pal[k])

    ax.plot([p.cam_x, p.cam_x], [-18, -420], [0, 0], "k--", lw=1.4, alpha=0.55)
    ax.plot([p.clamp_bolt_x, p.clamp_bolt_x], [105, -112], [p.clamp_bolt_y, p.clamp_bolt_y], "r--", lw=1.2, alpha=0.45)

    ax.set_xlim(-95, 110); ax.set_ylim(-455, 140); ax.set_zlim(-140, 145)
    ax.set_box_aspect([1.0, 2.70, 1.05])
    ax.view_init(elev=14, azim=-172)
    clean_3d(ax)

    # Staggered high/low perimeter callouts with large fs=10.6 text
    callouts_1 = [
        # Top row (left -> right)
        ("01 Right Clamp\n(M4 hex nut)", (0.04, 0.77), (25, 92, 16), "#2d3748", "white"),
        ("02 Left Clamp\n(M4×45, 4× nuts, 2× M4×16)", (0.24, 0.94), (20, -20, 18), "#2d3748", "white"),
        ("05 Plunger\n(M4 Nyloc + M4×10 pan)", (0.50, 0.78), (5, -138, 8), "#2f855a", "#f0fff4"),
        ("09b Front Washer\n+ Belleville + M4 Nyloc", (0.73, 0.94), (-30, -257, 6), "#975a16", "#fffaf0"),
        ("07 Wing Knob\n+ Spring, washers & Nyloc", (0.94, 0.77), (-30, -398, 22), "#c53030", "#fff5f5"),
        # Bottom row (left -> right)
        ("08 Clamp Knob\n(M4×60 hex)", (0.09, 0.08), (6, -98, -40), "#c53030", "#fff5f5"),
        ("09a Back Washer", (0.29, 0.23), (-30, -81, -8), "#975a16", "#fffaf0"),
        ("04 Spiral Cam", (0.47, 0.07), (-30, -128, -20), "#0077b6", "#ebf8ff"),
        ("03 Chassis Plate\n(2× M4 nuts + text)", (0.68, 0.21), (10, -208, -18), "#4a5568", "#edf2f7"),
        ("06 Locking Bezel\n(4× M4×20 pan)", (0.91, 0.08), (-30, -312, -22), "#6b46c1", "#faf5ff"),
    ]
    for txt, xy_f, tip, ec, fc in callouts_1:
        add_callout_2d(ax, txt, xy_f, tip, ec=ec, fc=fc, fs=10.6)

    fig.suptitle("DEWALT DCS374B Rotary Trigger Actuator — Exploded View", fontsize=17.5, fontweight="bold", y=0.98)
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.02, top=0.92)
    fig.savefig(OUT_DIR / "01_exploded.png", bbox_inches="tight", pad_inches=0.20)
    plt.close(fig)

    # =========================================================================
    # 2. PRINT-BED ORIENTATIONS GALLERY (bigger titles + Orca overhang note)
    # =========================================================================
    gallery = [
        ("01_clamp_right", "01 Right Clamp\n(no supports)"),
        ("02_clamp_left", "02 Left Clamp\n(no supports)"),
        ("03_chassis_plate", "03 Chassis Plate (3MF)\n(text face-down, no supports)"),
        ("04_spiral_cam_hub", "04 Spiral Cam\n(no supports)"),
        ("05_guided_plunger", "05 Plunger\n(flat on side, no supports)"),
        ("06_locking_bezel", "06 Locking Bezel\n(face-down, no supports)"),
        ("07_wing_knob", "07 Wing Knob\n(Orca overhangs or tree supports)"),
        ("08_clamp_thumbknob", "08 Clamp Knob\n(no supports)"),
    ]
    fig = plt.figure(figsize=(16.5, 9.4), dpi=160)
    for idx, (key, title) in enumerate(gallery, 1):
        ax = fig.add_subplot(2, 4, idx, projection="3d")
        if key == "03_chassis_plate":
            ch_rot = parts["03_chassis_plate"].rotate(Axis.X, 180)
            tx_rot = parts["03b_chassis_plate_text"].rotate(Axis.X, 180)
            bb = ch_rot.bounding_box()
            sh = (-0.5 * (bb.min.X + bb.max.X), -0.5 * (bb.min.Y + bb.max.Y), -bb.min.Z)
            m1 = raw_mesh(ch_rot.translate(sh), tmp_stl)
            m2 = raw_mesh(tx_rot.translate(sh), tmp_stl)
            draw_mesh(ax, m1, pal["03_chassis_plate"])
            draw_mesh(ax, m2, pal["03b_chassis_plate_text"])
            v = m1.vertices
        else:
            ori = orient_for_print(key, parts[key])
            m = raw_mesh(ori, tmp_stl)
            draw_mesh(ax, m, pal[key])
            v = m.vertices
        bmin, bmax = v.min(axis=0), v.max(axis=0)
        mid = 0.5 * (bmin + bmax)
        half = 0.54 * float(np.max(bmax - bmin))
        ax.set_xlim(mid[0] - half, mid[0] + half)
        ax.set_ylim(mid[1] - half, mid[1] + half)
        ax.set_zlim(mid[2] - half, mid[2] + half)
        ax.set_box_aspect([1, 1, 1])
        ax.view_init(elev=28, azim=-48)
        clean_3d(ax)
        ax.set_title(title, fontsize=12.4, fontweight="bold", pad=4)
    fig.suptitle("Print-Bed Orientations (All STLs & 3MF Are Pre-Oriented Flat on the Bed)", fontsize=16.5, fontweight="bold", y=0.98)
    fig.subplots_adjust(left=0.02, right=0.98, bottom=0.02, top=0.86, hspace=0.20, wspace=0.06)
    fig.savefig(OUT_DIR / "02_print_orientations.png", bbox_inches="tight", pad_inches=0.20)
    plt.close(fig)

    # =========================================================================
    # 3. STEP 1: LOAD HARDWARE INTO BACK OF 02 LEFT CLAMP (single big view!)
    # =========================================================================
    m_l = to_mpl_mesh(parts["02_clamp_left"], tmp_stl)
    fig = plt.figure(figsize=(13.5, 7.0), dpi=160)
    ax = fig.add_subplot(111, projection="3d")
    draw_mesh(ax, m_l, pal["02_clamp_left"])
    ax.plot([p.cam_x, p.cam_x], [18, -32], [0, 0], color="#dd6b20", lw=2.6, ls="--")
    for bx, by in cam_bolt_positions(p):
        ax.scatter([bx], [-20.5], [by], s=110, c="#3182ce", edgecolors="white", lw=1.3, zorder=10)
    for bx, by in rear_bolt_positions(p):
        ax.plot([bx, bx], [12, -32], [by, by], color="#2f855a", lw=2.4, ls="--")

    bmin2, bmax2 = m_l.vertices.min(axis=0), m_l.vertices.max(axis=0)
    mid2 = 0.5 * (bmin2 + bmax2)
    half2 = 0.54 * float(np.max(bmax2 - bmin2))
    ax.set_xlim(mid2[0] - half2, mid2[0] + half2)
    ax.set_ylim(mid2[1] - half2, mid2[1] + half2)
    ax.set_zlim(mid2[2] - half2, mid2[2] + half2)
    ax.set_box_aspect([1, 1, 1])
    ax.view_init(elev=18, azim=65)
    clean_3d(ax)

    add_callout_2d(
        ax,
        "2× M4×16 Pan Screws\n(drop into deep round pockets\ninside grip, pointing OUT)",
        (0.18, 0.85),
        (34.0, 2.0, 11.5),
        "#2f855a",
        "#f0fff4",
        fs=11.5,
    )
    add_callout_2d(
        ax,
        "4× M4 Hex Nuts\n(press into 4 corner\nhex traps on back)",
        (0.83, 0.85),
        (-9.4, -20.5, 21.1),
        "#2b6cb0",
        "#ebf8ff",
        fs=11.5,
    )
    add_callout_2d(
        ax,
        "M4×45 Hex Bolt\n(drop into center hex pocket\nfrom back, pointing OUT)",
        (0.68, 0.12),
        (p.cam_x, -19.5, 0.0),
        "#c05621",
        "#fffaf0",
        fs=11.5,
    )

    fig.suptitle("Step 1: Load Hardware into Back of 02 Left Clamp", fontsize=16.5, fontweight="bold", y=0.98)
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.02, top=0.90)
    fig.savefig(OUT_DIR / "03_step1_left_clamp.png", bbox_inches="tight", pad_inches=0.20)
    plt.close(fig)

    # =========================================================================
    # 4. STEP 2 ZOOMED EXPLODED: Cam (at OFF!), Plunger & Chassis Plate
    # =========================================================================
    fig = plt.figure(figsize=(14.0, 6.8), dpi=160)
    ax = fig.add_subplot(111, projection="3d")
    step2_off = {
        "02_clamp_left": 0.0,
        "09a_friction_washer_back": 38.0,
        "04_spiral_cam_hub": 74.0,
        "05_guided_plunger": 84.0,
        "03_chassis_plate": 146.0,
        "03b_chassis_plate_text": 146.0,
    }
    meshes2 = {}
    for k, dz in step2_off.items():
        meshes2[k] = to_mpl_mesh(parts[k].translate((0, 0, dz)), tmp_stl)
        draw_mesh(ax, meshes2[k], pal[k])

    ax.plot([p.cam_x, p.cam_x], [-18, -205], [0, 0], "k--", lw=1.6, alpha=0.6)
    for bx, by in rear_bolt_positions(p):
        ax.plot([bx, bx], [-14, -190], [by, by], color="#2f855a", ls="--", lw=1.5, alpha=0.65)

    ax.set_xlim(-98, 108); ax.set_ylim(-225, 25); ax.set_zlim(-88, 92)
    ax.set_box_aspect([1.05, 1.45, 0.95])
    ax.view_init(elev=18, azim=-148)
    clean_3d(ax)

    add_callout_2d(
        ax,
        "1. 09a Back Washer\n(slides onto center M4×45 bolt)",
        (0.22, 0.87),
        (-30, -64, 10),
        "#975a16",
        "#fffaf0",
        fs=9.4,
    )
    add_callout_2d(
        ax,
        "3. 05 Plunger:\n• Slide M4 Nyloc into side slot\n• Thread M4×10 Pan Screw from\n  trigger side (smooth head pushes trigger)",
        (0.76, 0.86),
        (-4, -112, 8),
        "#2f855a",
        "#f0fff4",
        fs=9.4,
    )
    add_callout_2d(
        ax,
        "2. 04 Spiral Cam at OFF:\n• Fattest lobe points LEFT\n  (away from handle)\n• Flat sides on hub sit VERTICAL",
        (0.20, 0.14),
        (-38, -108, -16),
        "#0077b6",
        "#ebf8ff",
        fs=9.4,
    )
    add_callout_2d(
        ax,
        "4. 03 Chassis Plate:\n• Press 2× M4 Hex Nuts into front tail traps\n• Slide over cam & tighten 2× M4×16\n  screws from inside 02 Left Clamp",
        (0.79, 0.14),
        (28, -182, -12),
        "#4a5568",
        "#edf2f7",
        fs=9.4,
    )

    fig.suptitle("Step 2: Install Back Washer, Spiral Cam (at OFF), Plunger & Chassis Plate", fontsize=15.0, fontweight="bold", y=0.98)
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.02, top=0.91)
    fig.savefig(OUT_DIR / "04_step2_cam_plunger.png", bbox_inches="tight", pad_inches=0.18)
    plt.close(fig)

    # =========================================================================
    # 5. STEP 3 ZOOMED EXPLODED: Clutch Stack, Locking Bezel, Spring & Wing Knob
    # =========================================================================
    fig = plt.figure(figsize=(14.0, 6.8), dpi=160)
    ax = fig.add_subplot(111, projection="3d")
    step3_off = {
        "03_chassis_plate": 0.0,
        "03b_chassis_plate_text": 0.0,
        "04_spiral_cam_hub": 0.0,
        "09b_friction_washer_front": 48.0,
        "06_locking_bezel": 100.0,
        "07_wing_knob": 176.0,
    }
    meshes3 = {}
    for k, dz in step3_off.items():
        meshes3[k] = to_mpl_mesh(parts[k].translate((0, 0, dz)), tmp_stl)
        draw_mesh(ax, meshes3[k], pal[k])

    ax.plot([p.cam_x, p.cam_x], [-26, -256], [0, 0], "k--", lw=1.6, alpha=0.6)
    for bx, by in cam_bolt_positions(p):
        ax.plot([bx, bx], [-26, -156], [by, by], color="#6b46c1", ls="--", lw=1.2, alpha=0.55)

    ax.set_xlim(-92, 65); ax.set_ylim(-272, -10); ax.set_zlim(-90, 92)
    ax.set_box_aspect([1.0, 1.65, 0.98])
    ax.view_init(elev=16, azim=-150)
    clean_3d(ax)

    add_callout_2d(
        ax,
        "1. Friction Clutch (inside hub):\n• 09b Front Washer\n• M4 Belleville / Wave Washer\n• M4 Nyloc Nut (tune drag w/ 7 mm socket)",
        (0.24, 0.86),
        (-30, -80, 6),
        "#975a16",
        "#fffaf0",
        fs=9.4,
    )
    add_callout_2d(
        ax,
        "3. Push-to-Turn Spring:\n• M4 Flat Washer\n• 0.7×7×20 mm Spring (10-lap)\n• M4 Flat Washer",
        (0.75, 0.86),
        (-30, -184, 2),
        "#2f855a",
        "#f0fff4",
        fs=9.4,
    )
    add_callout_2d(
        ax,
        "2. 06 Locking Bezel:\n• Big notch at 12 o'clock (OFF)\n• Fasten with 4× M4×20 Pan Screws\n  (heads bury flush in counterbores)",
        (0.25, 0.14),
        (-30, -142, -22),
        "#6b46c1",
        "#faf5ff",
        fs=9.4,
    )
    add_callout_2d(
        ax,
        "4. 07 Wing Knob:\n• Point wing UP at OFF\n• Secure w/ M4 Washer + M4 Nyloc\n  (snug just enough to pop OUT & push IN)",
        (0.76, 0.14),
        (-30, -234, -18),
        "#c53030",
        "#fff5f5",
        fs=9.4,
    )

    fig.suptitle("Step 3: Tune the Friction Clutch, Bolt the Bezel & Install the Spring + Knob", fontsize=15.0, fontweight="bold", y=0.98)
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.02, top=0.91)
    fig.savefig(OUT_DIR / "05_step3_clutch_bezel_knob.png", bbox_inches="tight", pad_inches=0.18)
    plt.close(fig)

    # =========================================================================
    # 6. STEP 4: ATTACH RIGHT CLAMP & CLAMP KNOB + MOUNTED OPERATOR VIEW
    # =========================================================================
    pts_scan = np.load("output/aligned_scan_pts.npy")
    pts_vis = pts_scan[::max(1, len(pts_scan) // 18000)]
    pts_vis_mpl = np.column_stack([pts_vis[:, 0], -pts_vis[:, 2], pts_vis[:, 1]])

    fig = plt.figure(figsize=(15.5, 7.2), dpi=160)

    # Left panel: Exploded final clamshell join (finished left assembly + 01 Right Clamp + 08 Clamp Knob)
    ax1 = fig.add_subplot(1, 2, 1, projection="3d")
    left_assembled_keys = [
        "02_clamp_left",
        "03_chassis_plate",
        "03b_chassis_plate_text",
        "04_spiral_cam_hub",
        "05_guided_plunger",
        "06_locking_bezel",
        "07_wing_knob",
        "09a_friction_washer_back",
        "09b_friction_washer_front",
    ]
    left_meshes = {k: to_mpl_mesh(parts[k], tmp_stl) for k in left_assembled_keys}
    m_r_exp = to_mpl_mesh(parts["01_clamp_right"].translate((0, 0, -52.0)), tmp_stl)
    m_tk_exp = to_mpl_mesh(parts["08_clamp_thumbknob"].translate((0, 0, 38.0)), tmp_stl)
    draw_meshes_merged(
        ax1,
        [(m_r_exp, pal["01_clamp_right"])]
        + [(left_meshes[k], pal[k]) for k in left_assembled_keys]
        + [(m_tk_exp, pal["08_clamp_thumbknob"])],
    )

    # Bolt guide lines
    ax1.plot([p.hinge_x, p.hinge_x], [14, 14], [-58, 28], color="#2b6cb0", ls="--", lw=2.0)
    ax1.plot([p.clamp_bolt_x, p.clamp_bolt_x], [92, -88], [p.clamp_bolt_y, p.clamp_bolt_y], color="#c53030", ls="--", lw=2.0)

    all_v4a = np.vstack([m_r_exp.vertices, m_tk_exp.vertices] + [m.vertices for m in left_meshes.values()])
    mid4a = 0.5 * (all_v4a.min(axis=0) + all_v4a.max(axis=0))
    half4a = 0.54 * float(np.max(all_v4a.max(axis=0) - all_v4a.min(axis=0)))
    ax1.set_xlim(mid4a[0] - half4a, mid4a[0] + half4a)
    ax1.set_ylim(mid4a[1] - half4a, mid4a[1] + half4a)
    ax1.set_zlim(mid4a[2] - half4a, mid4a[2] + half4a)
    ax1.set_box_aspect([1, 1, 1])
    ax1.view_init(elev=18, azim=-154)
    clean_3d(ax1)
    ax1.set_title("Step 4A: Hinge 01 Right Clamp & Prep Clamp Knob", fontsize=13.5, fontweight="bold", pad=4)

    add_callout_2d(
        ax1,
        "Rear Hinge:\nM4×60 Hex Bolt\n+ M4 Nyloc Nut",
        (0.20, 0.86),
        (p.hinge_x, 14, 14),
        "#2b6cb0",
        "#ebf8ff",
        fs=10.5,
    )
    add_callout_2d(
        ax1,
        "Completed Left\nAssembly (Steps 1–3)",
        (0.79, 0.86),
        (-28, -56, 20),
        "#4a5568",
        "white",
        fs=10.5,
    )
    add_callout_2d(
        ax1,
        "01 Right Clamp:\nSuperglue 1× M4 Hex Nut\ninto lower pocket",
        (0.24, 0.13),
        (p.clamp_bolt_x, 78, p.clamp_bolt_y),
        "#c53030",
        "#fff5f5",
        fs=10.5,
    )
    add_callout_2d(
        ax1,
        "08 Clamp Knob:\nSuperglue M4×60 Hex Bolt\ninto hex pocket",
        (0.77, 0.13),
        (p.clamp_bolt_x, -74, p.clamp_bolt_y),
        "#c53030",
        "#fff5f5",
        fs=10.5,
    )

    # Right panel: Ultra-clean Front Operator View mounted on DCS374B!
    ax2 = fig.add_subplot(1, 2, 2, projection="3d")
    ax2.scatter(pts_vis_mpl[:, 0], pts_vis_mpl[:, 1], pts_vis_mpl[:, 2], s=1.0, c="#d69e2e", alpha=0.6)
    act_m = {k: to_mpl_mesh(parts[k], tmp_stl) for k in pal}
    draw_meshes_merged(ax2, [(act_m[k], pal[k]) for k in pal], alpha=0.98)
    all_v6 = np.vstack([pts_vis_mpl] + [m.vertices for m in act_m.values()])
    mid6 = 0.5 * (all_v6.min(axis=0) + all_v6.max(axis=0))
    half6 = 0.50 * float(np.max(all_v6.max(axis=0) - all_v6.min(axis=0)))
    ax2.set_xlim(mid6[0] - half6, mid6[0] + half6)
    ax2.set_ylim(mid6[1] - half6, mid6[1] + half6)
    ax2.set_zlim(mid6[2] - half6, mid6[2] + half6)
    ax2.set_box_aspect([1, 1, 1])
    ax2.view_init(elev=0, azim=-90)
    clean_3d(ax2)
    ax2.set_title("Step 4B: Mounted Operator View (Lock-Off Free)", fontsize=13.5, fontweight="bold", pad=4)

    fig.suptitle("Step 4: Attach Right Clamp, Mount on Saw & Dial In Full Speed", fontsize=16.5, fontweight="bold", y=0.98)
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.02, top=0.89, wspace=0.04)
    fig.savefig(OUT_DIR / "06_step4_clamshell_mount.png", bbox_inches="tight", pad_inches=0.20)
    plt.close(fig)

    if tmp_stl.exists():
        tmp_stl.unlink()
    print(f"Generated 6 Printables-ready assembly images in {OUT_DIR}/")


if __name__ == "__main__":
    main()
