"""Align 'Mesh_Portasaw Handle.stl' into the CAD datum frame and extract smooth B-Rep loft profiles.

Raw Scan Axes (verified from cross-sections & user screenshot):
  +X_s : Upward along handle (ribbed grip -> trigger -> lock-off button -> upper elbow)
  +Y_s : Leftward (handle symmetry axis, +Y_s = LEFT side of saw facing user)
  +Z_s : Rearward (trigger front face at Z_s ~ -267 -> rear palm spine at Z_s ~ -195)

Target CAD Datum Frame (Right-Handed):
  +X_cad : Rearward (trigger depression direction; X_cad = 0 at front face of relaxed trigger)
  +Y_cad : Upward along handle (Y_cad = 0 at vertical center of trigger)
  +Z_cad : Leftward toward operator on LEFT side of handle (Z_cad = 0 at handle symmetry midplane)

Notice: (X_cad, Y_cad, Z_cad) = (Z_s, X_s, Y_s) is a PROPER rotation (det = +1)!
We also remove the small scan yaw/pitch/roll (~5.3 deg yaw around X_cad, ~4 deg grip pitch)
using PCA / symmetry-plane fitting on the handle body.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh


SCAN_PATH = Path("/Users/will/code/bandsaw-trigger/Mesh_Portasaw Handle.stl")
PROFILE_JSON = Path("/Users/will/code/bandsaw-trigger/scan_profiles.json")


def fit_alignment(v_raw: np.ndarray) -> tuple[np.ndarray, dict]:
    """Compute exact rigid transform from raw scan vertices -> aligned CAD frame."""
    # Step 1: Proper permutation (X_cad, Y_cad, Z_cad) = (Z_s, X_s, Y_s), det = +1
    v0 = np.column_stack([v_raw[:, 2], v_raw[:, 0], v_raw[:, 1]])

    # Step 2: Fit handle symmetry plane Z_cad = a * X_cad + b * Y_cad + c
    # Sample pairs of (min Z, max Z) midpoints across the grip & housing body (exclude lock-off ears!)
    mid_pts = []
    for y_val in np.linspace(12.0, 68.0, 20):
        for x_val in np.linspace(-235.0, -205.0, 6):
            mask = (np.abs(v0[:, 1] - y_val) < 1.5) & (np.abs(v0[:, 0] - x_val) < 2.0)
            pts = v0[mask]
            if len(pts) > 30:
                z_lo, z_hi = np.percentile(pts[:, 2], [2, 98])
                if z_hi - z_lo > 20.0:
                    mid_pts.append([x_val, y_val, 0.5 * (z_lo + z_hi)])
    mid_pts = np.array(mid_pts)
    A = np.column_stack([mid_pts[:, 0], mid_pts[:, 1], np.ones(len(mid_pts))])
    coef, *_ = np.linalg.lstsq(A, mid_pts[:, 2], rcond=None)
    # Plane normal: n_z = (-coef[0], -coef[1], 1)
    z_axis = np.array([-coef[0], -coef[1], 1.0])
    z_axis /= np.linalg.norm(z_axis)

    # Step 3: Find grip spine axis in the symmetry plane (fit line to rear spine ridge over Y_s in [10..65])
    spine_pts = []
    for y_val in np.linspace(10.0, 65.0, 24):
        mask = (np.abs(v0[:, 1] - y_val) < 1.5) & (np.abs(v0[:, 2] - (coef[0]*(-200) + coef[1]*y_val + coef[2])) < 4.0)
        pts = v0[mask]
        if len(pts) > 20:
            x_spine = np.percentile(pts[:, 0], 98)
            spine_pts.append([x_spine, y_val])
    spine_pts = np.array(spine_pts)
    # Fit X_spine vs Y: note the back spine is gently curved, so align +Y_cad with the average
    # handle direction from Y_s = 10..70 (so trigger pulls almost purely in +X_cad!)
    # Check trigger sides (Y_s in [42..62], X_s < -255) to verify trigger pull axis!
    slope_xy, _ = np.polyfit(spine_pts[:, 1], spine_pts[:, 0], 1)
    y_axis = np.array([slope_xy, 1.0, 0.0])
    # Orthogonalize y_axis against z_axis
    y_axis = y_axis - np.dot(y_axis, z_axis) * z_axis
    y_axis /= np.linalg.norm(y_axis)
    x_axis = np.cross(y_axis, z_axis)
    x_axis /= np.linalg.norm(x_axis)

    R = np.vstack([x_axis, y_axis, z_axis])  # rows are new basis vectors in v0 coords
    assert np.linalg.det(R) > 0.999, f"Expected proper rotation, got det={np.linalg.det(R)}"

    v1 = v0 @ R.T

    # Step 4: Locate exact datum origins!
    # Z_origin: median Z midpoint on grip body
    z_center = float(np.median((mid_pts @ R.T)[:, 2]))
    v1[:, 2] -= z_center

    # Locate the lock-off button (+Z protrusion near upper housing) to anchor search robustly
    lo_cand = v1[v1[:, 2] > np.percentile(v1[:, 2], 99.2)]
    y_lockoff_lo = float(np.percentile(lo_cand[:, 1], 5.0))
    y_lockoff_hi = float(np.percentile(lo_cand[:, 1], 95.0))

    # The trigger sits immediately BELOW the lock-off button (y in [y_lockoff_lo - 40, y_lockoff_lo - 3])
    # and is narrower in Z (|Z| < 9 mm) while protruding forward (lowest X_cad in that Y band!)
    trig_band = v1[
        (v1[:, 1] > y_lockoff_lo - 38.0)
        & (v1[:, 1] < y_lockoff_lo - 3.0)
        & (np.abs(v1[:, 2]) < 8.5)
    ]
    # Note: the finger face of the trigger is slightly open/concave; measure the vertical trigger
    # lip edges (left/right walls of trigger at |Z| in [5.5, 8.5]) right near the trigger vertical center!
    y_trig_min = y_lockoff_lo - 35.0
    y_trig_max = y_lockoff_lo - 4.0
    y_trig_center = 0.5 * (y_trig_min + y_trig_max)

    # Trigger front saddle X at y_trig_center ± 5 mm
    trig_center_pts = trig_band[np.abs(trig_band[:, 1] - y_trig_center) < 5.0]
    x_trig_front = float(np.percentile(trig_center_pts[:, 0], 2.0))

    v1[:, 0] -= x_trig_front
    v1[:, 1] -= y_trig_center

    meta = {
        "rotation_from_v0": R.tolist(),
        "x_trig_front_v1": x_trig_front,
        "y_trig_center_v1": y_trig_center,
        "z_center_v1": z_center,
        "trigger_y_min": y_trig_min - y_trig_center,
        "trigger_y_max": y_trig_max - y_trig_center,
        "trigger_length_y": y_trig_max - y_trig_min,
        "lockoff_y_min": y_lockoff_lo - y_trig_center,
        "lockoff_y_max": y_lockoff_hi - y_trig_center,
    }
    return v1, meta


def extract_slice_contour(
    v: np.ndarray,
    y_target: float,
    half_band: float = 1.6,
    n_angles: int = 72,
    radial_offset: float = 0.6,
    exclude_trigger_x: float | None = None,
) -> dict | None:
    """Extract a smooth, closed, outward-offset (X, Z) cross-section contour at Y = y_target.

    Uses polar envelope around the slice centroid (with left-right symmetry enforced via
    max(|Z_left|, |Z_right|) so minor scan noise or slight asymmetry never causes a pinch!).
    """
    mask = np.abs(v[:, 1] - y_target) <= half_band
    pts = v[mask]
    if exclude_trigger_x is not None:
        pts = pts[pts[:, 0] >= exclude_trigger_x]
    if len(pts) < 100:
        return None

    # Symmetrize points across Z = 0 by mirroring (so outer envelope covers BOTH sides cleanly!)
    pts_sym = np.vstack([
        pts[:, [0, 2]],
        np.column_stack([pts[:, 0], -pts[:, 2]]),
    ])

    # Use a consistent polar center inside the grip spine cross-section
    x_min_s, x_max_s = np.percentile(pts_sym[:, 0], [1, 99.5])
    cx = 0.5 * (x_min_s + x_max_s)
    cz = 0.0

    dx = pts_sym[:, 0] - cx
    dz = pts_sym[:, 1] - cz
    ang = np.arctan2(dz, dx)  # [-pi, pi]
    rad = np.hypot(dx, dz)

    # Bin into n_angles angular sectors and take the 98th percentile outer radius
    edges = np.linspace(-math.pi, math.pi, n_angles + 1)
    centers = 0.5 * (edges[:-1] + edges[1:])
    r_bins = np.full(n_angles, np.nan)
    for i in range(n_angles):
        in_bin = (ang >= edges[i]) & (ang < edges[i + 1])
        if np.sum(in_bin) >= 5:
            r_bins[i] = float(np.percentile(rad[in_bin], 98.5))

    # Interpolate any missing angular sectors smoothly (e.g. open underside/trigger cut!)
    valid = ~np.isnan(r_bins)
    if np.sum(valid) < n_angles // 2:
        return None
    idx_all = np.arange(n_angles)
    # Periodic linear interpolation across missing sectors
    valid_idx = idx_all[valid]
    valid_r = r_bins[valid]
    ext_idx = np.concatenate([valid_idx - n_angles, valid_idx, valid_idx + n_angles])
    ext_r = np.concatenate([valid_r, valid_r, valid_r])
    r_interp = np.interp(idx_all, ext_idx, ext_r)

    # Low-order periodic Fourier smoothing (k <= 6 harmonics):
    # Completely eliminates micro-textures/scan grain -> glass-smooth simple curves!
    fft = np.fft.rfft(r_interp)
    fft[7:] = 0.0
    r_smooth = np.fft.irfft(fft, n=n_angles)

    # Enforce exact left-right symmetry (angle +a == angle -a) and add radial clearance offset
    r_sym = 0.5 * (r_smooth + r_smooth[::-1]) + radial_offset

    # Gentle local envelope correction (only where macro contour dips below real surface,
    # smoothed broadly across 40 deg so curves stay simple and never chase micro-textures!)
    local_def = np.zeros(n_angles)
    for i in range(n_angles):
        if not np.isnan(r_bins[i]):
            x_pt = cx + r_bins[i] * math.cos(centers[i])
            if exclude_trigger_x is None or x_pt >= exclude_trigger_x + 1.5:
                local_def[i] = max(0.0, (r_bins[i] + 0.4) - r_sym[i])
    if np.max(local_def) > 0.0:
        # Smooth local deficit broadly (low-pass k <= 6) and apply symmetric envelope
        fft_d = np.fft.rfft(local_def)
        fft_d[7:] = 0.0
        def_smooth = np.maximum(0.0, np.fft.irfft(fft_d, n=n_angles)) * 1.15
        r_sym = r_sym + 0.5 * (def_smooth + def_smooth[::-1])

    # Subsample to 36 clean control points (every 10 deg) for ultra-clean B-Rep lofting
    xs = cx + r_sym[::2] * np.cos(centers[::2])
    zs = cz + r_sym[::2] * np.sin(centers[::2])

    return {
        "y": float(y_target),
        "cx": float(cx),
        "x_min": float(xs.min()),
        "x_max": float(xs.max()),
        "z_half_max": float(zs.max()),
        "pts_xz": [[round(float(x), 3), round(float(z), 3)] for x, z in zip(xs, zs)],
    }


def main():
    print(f"Loading {SCAN_PATH} ...")
    m = trimesh.load(str(SCAN_PATH), process=False)
    v_aligned, meta = fit_alignment(m.vertices)

    print("Alignment metadata:")
    for k, val in meta.items():
        if k != "rotation_from_v0":
            print(f"  {k}: {val}")

    # Measure key landmarks in aligned CAD frame!
    print("\nAligned Scan Bounding Box:")
    print(f"  X_cad (rearward): {v_aligned[:,0].min():.2f} .. {v_aligned[:,0].max():.2f} mm")
    print(f"  Y_cad (upward)  : {v_aligned[:,1].min():.2f} .. {v_aligned[:,1].max():.2f} mm")
    print(f"  Z_cad (leftward): {v_aligned[:,2].min():.2f} .. {v_aligned[:,2].max():.2f} mm")

    # Find lock-off button exact location (points sticking out furthest in +Z above trigger)
    lo_mask = (v_aligned[:, 1] > 15.0) & (v_aligned[:, 2] > 20.5)
    if np.any(lo_mask):
        lo = v_aligned[lo_mask]
        print(f"\nLock-off button (+Z left protrusion):")
        print(f"  X: {lo[:,0].min():.1f} .. {lo[:,0].max():.1f} mm")
        print(f"  Y: {lo[:,1].min():.1f} .. {lo[:,1].max():.1f} mm")
        print(f"  Z_max: {lo[:,2].max():.1f} mm")

    # Extract smooth loft cross-sections along Y = -56 .. +20 mm (every 4 mm)
    # In the trigger zone (Y in [-16 .. +20]), exclude the protruding trigger & upper hood (X < 14.0)
    # and cap Z-width smoothly below lock-off ears so the loft forms a clean watertight B-Rep!
    y_slices = list(np.arange(-56.0, 22.0, 4.0))
    slices = []
    for y_val in y_slices:
        excl = 14.0 if (y_val >= -16.0) else None
        # Also ignore lock-off button ears at Y >= 16 (|Z| > 20.5)
        v_use = v_aligned[np.abs(v_aligned[:, 2]) <= 20.5] if y_val >= 16.0 else v_aligned
        sl = extract_slice_contour(v_use, y_val, half_band=1.8, n_angles=72, radial_offset=0.6, exclude_trigger_x=excl)
        if sl is not None:
            slices.append(sl)
            print(f"  Y={y_val:+5.1f} mm -> X=[{sl['x_min']:5.1f}, {sl['x_max']:5.1f}] (depth={sl['x_max']-sl['x_min']:4.1f}), W_Z={2*sl['z_half_max']:4.1f}")

    # Save dense aligned scan point cloud (~300k points) for exact point-in-solid clearance checks!
    pts_check = v_aligned[::max(1, len(v_aligned) // 300000)].astype(np.float32)
    np.save(Path("output/aligned_scan_pts.npy"), pts_check)
    print(f"Saved {len(pts_check)} aligned scan points to output/aligned_scan_pts.npy")

    # Save profile JSON
    out_data = {"meta": meta, "slices": slices}
    PROFILE_JSON.write_text(json.dumps(out_data, indent=2))
    print(f"\nSaved {len(slices)} loft cross-sections to {PROFILE_JSON}")

    # Save a lightweight decimated aligned reference STL (~35k faces) for Fusion 360 & rendering
    step_face = max(1, len(m.faces) // 35000)
    faces_sub = m.faces[::step_face]
    uniq_v, inv = np.unique(faces_sub, return_inverse=True)
    m_aligned_lite = trimesh.Trimesh(vertices=v_aligned[uniq_v], faces=inv.reshape(-1, 3), process=False)
    ref_stl_path = Path("output/step/00_aligned_scan_ref_lite.stl")
    ref_stl_path.parent.mkdir(parents=True, exist_ok=True)
    m_aligned_lite.export(str(ref_stl_path))
    print(f"Exported lightweight aligned scan ({len(m_aligned_lite.faces)} faces) to {ref_stl_path}")

    # Diagnostic visual verification plot!
    fig, axes = plt.subplots(2, 3, figsize=(16, 10), dpi=140)

    # Panel 1: Side elevation (X_cad vs Y_cad) with trigger, lock-off & slice bands
    ax = axes[0, 0]
    sub = v_aligned[::max(1, len(v_aligned)//45000)]
    ax.scatter(sub[:, 0], sub[:, 1], s=0.4, c=sub[:, 2], cmap="coolwarm", alpha=0.55)
    ax.axvline(0.0, color="red", ls="--", lw=1.4, label="Trigger Front (X=0)")
    ax.axhline(0.0, color="green", ls="--", lw=1.2, label="Trigger Center (Y=0)")
    ax.axhline(meta["trigger_y_min"], color="orange", ls=":", lw=1.0)
    ax.axhline(meta["trigger_y_max"], color="orange", ls=":", lw=1.0)
    ax.set_aspect("equal"); ax.grid(True, alpha=0.3)
    ax.set_title("Aligned Left-Side Elevation (X_cad vs Y_cad)")
    ax.set_xlabel("X_cad (Rearward / Trigger Pull, mm)")
    ax.set_ylabel("Y_cad (Upward along Handle, mm)")
    ax.legend(fontsize=8)

    # Panel 2: Top view (X_cad vs Z_cad)
    ax = axes[0, 1]
    ax.scatter(sub[:, 0], sub[:, 2], s=0.4, c=sub[:, 1], cmap="viridis", alpha=0.55)
    ax.axvline(0.0, color="red", ls="--", lw=1.4)
    ax.axhline(0.0, color="black", ls=":", lw=1.0, label="Symmetry Midplane (Z=0)")
    ax.set_aspect("equal"); ax.grid(True, alpha=0.3)
    ax.set_title("Aligned Top View (X_cad vs Z_cad)")
    ax.set_xlabel("X_cad (Rearward, mm)")
    ax.set_ylabel("Z_cad (Leftward, mm)")
    ax.legend(fontsize=8)

    # Panels 3..6: Overlay raw scan points vs extracted offset B-spline contours at 4 key Y heights!
    check_ys = [-46.0, -26.0, 0.0, 14.0]
    for ax_s, y_q in zip([axes[0, 2], axes[1, 0], axes[1, 1], axes[1, 2]], check_ys):
        sl = min(slices, key=lambda s: abs(s["y"] - y_q))
        y_act = sl["y"]
        pts_raw = v_aligned[np.abs(v_aligned[:, 1] - y_act) < 1.5]
        pts_raw = pts_raw[::max(1, len(pts_raw)//8000)]
        ax_s.scatter(pts_raw[:, 0], pts_raw[:, 2], s=1.0, c="#d69e2e", alpha=0.7, label="Raw 3D Scan")
        cpts = np.array(sl["pts_xz"] + [sl["pts_xz"][0]])
        ax_s.plot(cpts[:, 0], cpts[:, 1], color="#2b6cb0", lw=2.2, label="Loft Pocket (+0.6 mm clear)")
        ax_s.set_aspect("equal"); ax_s.grid(True, alpha=0.35)
        ax_s.set_title(f"Fit Check at Y = {y_act:+.0f} mm (W_Z={2*sl['z_half_max']:.1f} mm)")
        ax_s.set_xlabel("X_cad (mm)"); ax_s.set_ylabel("Z_cad (mm)")
        ax_s.legend(fontsize=8, loc="upper right")

    fig.suptitle("3D Scan Alignment & Loft Pocket Fit Verification", fontsize=14, fontweight="bold")
    plt.tight_layout()
    Path("output/renders").mkdir(parents=True, exist_ok=True)
    fig.savefig("output/renders/scan_alignment_check.png")
    plt.close(fig)
    print("Saved output/renders/scan_alignment_check.png")


if __name__ == "__main__":
    main()
