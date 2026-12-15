"""Parametric CAD generator for the DEWALT DCS374B Rotary Trigger Actuator.

Generates:
  - output/step/*.step        Individual STEP files (for Fusion 360 / CNC CAM)
  - output/step/assembly_*.step Full multi-body assemblies (with & without ref handle)
  - output/stl/*.stl          Print-bed-oriented STL files (zero supports!)
  - output/dxf/*.dxf          2D CNC profiles for 2.5D machinable parts

Run:
  .venv/bin/python build_cad.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Iterable

from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    Cylinder,
    FontStyle,
    Locations,
    Mesher,
    Mode,
    Part,
    Plane,
    PolarLocations,
    Polyline,
    Rectangle,
    RectangleRounded,
    RegularPolygon,
    Rotation,
    Spline,
    Text,
    Vector,
    chamfer,
    ExportDXF,
    export_step,
    export_stl,
    extrude,
    fillet,
    loft,
    make_face,
    section,
)

from params import DEFAULT_PARAMS, Params

SCAN_PROFILES_PATH = Path(__file__).parent / "scan_profiles.json"


# =============================================================================
# Helper math for Spiral Cam
# =============================================================================

def cam_radius_at_local_deg(theta_deg: float, p: Params) -> float:
    """Radius r(theta) of the spiral cam in cam-local coordinates.

    Looking at the LEFT side of the handle (+Z pointing at viewer):
      - Rotating the cam CLOCKWISE by alpha in [0, 180] deg brings the local
        angle theta_local = +alpha to the +X (3 o'clock) plunger contact point.
      - 0..deadband_deg  : constant r_min (OFF dwell while clearing lock notch)
      - deadband..180 deg: smooth linear Archimedean ramp r_min -> r_max
      - 180..360 deg     : smooth cosine return r_max -> r_min (never contacts plunger)
    """
    t = theta_deg % 360.0
    if t <= p.cam_deadband_deg:
        return p.cam_r_min
    if t <= p.cam_max_deg:
        # Smooth 4-deg ease-in at deadband start to avoid sharp corner stress
        u = (t - p.cam_deadband_deg) / (p.cam_max_deg - p.cam_deadband_deg)
        return p.cam_r_min + p.cam_stroke * u
    # Smooth cosine return from 180 -> 360 deg (stays strictly <= r_max)
    u = (t - p.cam_max_deg) / (360.0 - p.cam_max_deg)
    return p.cam_r_min + 0.5 * p.cam_stroke * (1.0 + math.cos(math.pi * u))


def cam_bolt_positions(p: Params) -> list[tuple[float, float]]:
    """4x M4 Bezel + Chassis + Left-Clamshell through-bolt XY centers."""
    pts = []
    for ang_deg in (45.0, 135.0, 225.0, 315.0):
        rad = math.radians(ang_deg)
        pts.append((p.cam_x + p.cam_bolt_r * math.cos(rad), p.cam_y + p.cam_bolt_r * math.sin(rad)))
    return pts


def rear_bolt_positions(p: Params) -> list[tuple[float, float]]:
    """2x M4 rear Chassis -> Left-Clamshell through-bolt XY centers."""
    return [
        (p.chassis_rear_bolt_x, p.chassis_rear_bolt_y),
        (p.chassis_rear_bolt_x, -p.chassis_rear_bolt_y),
    ]


def double_d_wire(radius: float, flat_across: float, center: tuple[float, float] = (0.0, 0.0)):
    """Create a 2D face of a circle trimmed symmetrically by vertical flats."""
    with BuildSketch() as sk:
        with Locations([center]):
            Circle(radius)
            Rectangle(flat_across, radius * 2.4, mode=Mode.INTERSECT)
    return sk.sketch


# =============================================================================
# 0. Reference DCS374B Handle (ghost solid for assembly & collision checks)
# =============================================================================

def build_ref_handle(p: Params) -> Part:
    """Reference DCS374B handle solid (uses exact smooth scan loft when available + trigger + lock-off)."""
    if SCAN_PROFILES_PATH.exists():
        with BuildPart() as part:
            # Smooth scan-fitted handle core
            part.part = _build_grip_cutout(p)
            # Flat-faced trigger block matching real scan (flat face at X = -1.1 mm across Z = -7.8..+7.8, Y = -12..+12)
            with BuildSketch(Plane.XY.offset(-p.trigger_width_z / 2.0)):
                with Locations([(6.7, 0.0)]):
                    RectangleRounded(15.6, p.trigger_height_y, 2.0)
            extrude(amount=p.trigger_width_z)
            # Cross-bolt lock-off button swept through BOTH sides (Z = -26..+26, X = 14..30.3, Y = 19.2..26.8)
            with BuildSketch(Plane.XY.offset(-26.0)):
                with Locations([(22.15, 23.0)]):
                    RectangleRounded(16.5, 8.0, 3.5)
            extrude(amount=52.0)
        return part.part

    cx_grip = p.grip_front_x + p.grip_depth_x / 2.0
    with BuildPart() as part:
        # Rear grip spine (Y = -56 to +44)
        with BuildSketch(Plane.XY.offset(-p.grip_half_z)):
            with Locations([(cx_grip, -6.0)]):
                Rectangle(p.grip_depth_x, 100.0)
        extrude(amount=p.grip_width_z)
        # Round the vertical edges of the grip spine (parallel to Y)
        fillet(part.edges().filter_by(Axis.Y), radius=p.grip_corner_r)

        # Front guard bar (closed D-handle front bridge, X = -40 to -28, Z = -12 to +12)
        with BuildSketch(Plane.XY.offset(-12.0)):
            with Locations([(p.window_front_bar_x - 6.0, -8.0)]):
                RectangleRounded(12.0, 96.0, 3.0)
        extrude(amount=24.0)

        # Bottom battery bridge connecting front guard to rear grip (Y = -64 to -52)
        bridge_x0 = p.window_front_bar_x - 12.0
        bridge_x1 = p.grip_rear_x
        bridge_w = bridge_x1 - bridge_x0
        bridge_cx = 0.5 * (bridge_x0 + bridge_x1)
        with BuildSketch(Plane.XY.offset(-16.0)):
            with Locations([(bridge_cx, -58.0)]):
                RectangleRounded(bridge_w, 12.0, 4.0)
        extrude(amount=32.0)

        # Top motor housing bridge (Y = +34 to +48)
        with BuildSketch(Plane.XY.offset(-17.0)):
            with Locations([(bridge_cx, 41.0)]):
                RectangleRounded(bridge_w, 14.0, 4.0)
        extrude(amount=34.0)

        # Variable-speed trigger (relaxed front face at X = 0, protrudes from grip_front_x)
        trig_depth = p.grip_front_x + 2.0
        with BuildSketch(Plane.XY.offset(-p.trigger_width_z / 2.0)):
            with Locations([(trig_depth / 2.0, 0.0)]):
                RectangleRounded(trig_depth, p.trigger_height_y, 3.0)
        extrude(amount=p.trigger_width_z)

        # Cross-bolt lock-off safety button above trigger
        with BuildSketch(Plane.XY.offset(-(p.grip_half_z + 5.0))):
            with Locations([(p.grip_front_x + 5.0, 29.0)]):
                Circle(5.0)
        extrude(amount=p.grip_width_z + 10.0)

    return part.part


# =============================================================================
# 1 & 2. Clamshell Halves (Right & Left — 3D Printed, Scan-Contoured, Quick-Detach)
# =============================================================================

_CACHED_GRIP_CUTOUT: Part | None = None


def _build_grip_cutout(p: Params) -> Part:
    """Exact smooth B-Rep loft extracted from the user's 3D scan (scan_profiles.json).

    Falls back to a parametric rounded-rectangle spine if scan_profiles.json is absent.
    """
    global _CACHED_GRIP_CUTOUT
    if _CACHED_GRIP_CUTOUT is not None:
        return _CACHED_GRIP_CUTOUT

    if SCAN_PROFILES_PATH.exists():
        data = json.loads(SCAN_PROFILES_PATH.read_text())
        slices = data["slices"]
        # Build smooth periodic spline faces on XZ planes at each Y height, then loft!
        # Plane(origin=(0, y, 0), x_dir=(1,0,0), z_dir=(0,-1,0)) -> local_x = X, local_y = +Z!
        with BuildPart() as cut:
            for sl in slices:
                y_val = sl["y"]
                pts = [(pt[0], pt[1]) for pt in sl["pts_xz"]]
                pl = Plane(origin=(0.0, y_val, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
                with BuildSketch(pl):
                    with BuildLine():
                        Spline(pts, periodic=True)
                    make_face()
            loft(ruled=False)
        _CACHED_GRIP_CUTOUT = cut.part
        return _CACHED_GRIP_CUTOUT

    w_z = p.grip_width_z + 2.0 * p.grip_liner_gap
    d_x = p.grip_depth_x + 2.0 * p.grip_liner_gap
    cx = p.grip_front_x + p.grip_depth_x / 2.0
    r = p.grip_corner_r + p.grip_liner_gap
    with BuildPart() as cut:
        with BuildSketch(Plane.XY.offset(-w_z / 2.0)):
            with Locations([(cx, -5.0)]):
                Rectangle(d_x, 120.0)
        extrude(amount=w_z)
        fillet(cut.edges().filter_by(Axis.Y), radius=r)
    _CACHED_GRIP_CUTOUT = cut.part
    return _CACHED_GRIP_CUTOUT


def _add_hinge_knuckles(p: Params, y_ranges: list[tuple[float, float]], side_z_start: float, side_z_end: float) -> Part:
    """Build interleaved cylindrical hinge knuckles along Y at X = p.hinge_x, Z = 0."""
    # Note: Plane(x_dir=(1,0,0), z_dir=(0,-1,0)) has right-handed y_dir = z x x = (0,0,+1) = +Z!
    # Starting at y = y1 and extruding +h goes in -Y from y1 down to y0.
    with BuildPart() as kn:
        for y0, y1 in y_ranges:
            h = y1 - y0
            pl = Plane(origin=(p.hinge_x, y1, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
            with BuildSketch(pl):
                Circle(p.hinge_knuckle_r)
                # Web bridging knuckle cleanly ONLY into this clamshell half's side of Z
                z_mid = 0.5 * (side_z_start + side_z_end)
                z_w = abs(side_z_end - side_z_start)
                with Locations([(-4.0, z_mid)]):
                    Rectangle(8.0, z_w)
            extrude(amount=h)
        # Drill hinge pin bore straight through all knuckles
        pl_bore = Plane(origin=(p.hinge_x, p.clamp_y_max + 5.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
        with BuildSketch(pl_bore):
            Circle(p.hinge_pin_d / 2.0)
        extrude(amount=(p.clamp_y_max - p.clamp_y_min) + 10.0, mode=Mode.SUBTRACT)
    return kn.part


def build_clamp_right(p: Params) -> Part:
    """Part 01: Right Clamshell Half (Z = clamp_right_outer_z .. -0.3 mm)."""
    z_out = p.clamp_right_outer_z
    z_split = -0.3  # 0.6 mm total closing gap between halves for firm clamping
    grip_cut = _build_grip_cutout(p)

    # Outer clamshell silhouette around rear grip + lower-window clamping tab
    x_rear = p.grip_rear_x + p.clamp_rear_wall_x
    x_front_grip = p.grip_front_x - 3.0

    with BuildPart() as part:
        # Main rear-grip clamshell body (Z = z_out .. z_split)
        with BuildSketch(Plane.XY.offset(z_out)):
            # Rear grip wrap
            w_x = x_rear - x_front_grip
            h_y = p.clamp_y_max - p.clamp_y_min
            with Locations([((x_rear + x_front_grip) / 2.0, (p.clamp_y_max + p.clamp_y_min) / 2.0)]):
                RectangleRounded(w_x, h_y, 6.0)
            # Lower D-handle window clamping arm (centered on clamp_bolt_y)
            with Locations([(p.clamp_bolt_x + 4.0, p.clamp_bolt_y)]):
                RectangleRounded(26.0, 17.0, 5.0)
        extrude(amount=(z_split - z_out))

        # Subtract conformal grip pocket
        part.part -= grip_cut

        # Relief for trigger & upper hood on the inner half (Y = -20 .. +20, X < 16.5)
        with BuildSketch(Plane.XY.offset(-p.grip_half_z - p.grip_liner_gap)):
            with Locations([(-1.75, 0.0)]):
                Rectangle(36.5, 40.0)
        extrude(amount=(z_split - (-p.grip_half_z - p.grip_liner_gap) + 1.0), mode=Mode.SUBTRACT)

        # Interleaved rear hinge knuckles (total span 54 mm: [-43..-29.5] and [-2.5..+11] -> fits M4×60 + Nyloc cleanly!)
        kn = _add_hinge_knuckles(p, [(-43.0, -29.5), (-2.5, 11.0)], z_out, z_split)
        part.part += kn
        part.part -= grip_cut  # Ensure zero intrusion into grip pocket

        # Through-bore for M4 clamping thumbscrew + captive M4 hex nut trap on outer face
        with BuildSketch(Plane.XY.offset(z_out - 1.0)):
            with Locations([(p.clamp_bolt_x, p.clamp_bolt_y)]):
                Circle(p.clamp_bolt_d / 2.0)
        extrude(amount=(z_split - z_out) + 2.0, mode=Mode.SUBTRACT)

        # M4 Hex nut trap recessed 3.8 mm into outer face of Right Half
        with BuildSketch(Plane.XY.offset(z_out)):
            with Locations([(p.clamp_bolt_x, p.clamp_bolt_y)]):
                RegularPolygon(p.m4_nut_af / math.sqrt(3.0), side_count=6)
        extrude(amount=3.8, mode=Mode.SUBTRACT)

        # Subtle chamfer on outer perimeter edges at z_out for print bed elephant-foot relief
    return part.part


def build_clamp_left(p: Params) -> Part:
    """Part 02: Left Clamshell Half (Z = +0.3 mm .. clamp_left_outer_z).

    Includes:
      - Conformal rear-grip pocket
      - Flat forward chassis backing flange (Z = +18 .. +23.6 mm) supporting
        the entire Chassis Plate and capturing the fixed M6x45 center bolt head
      - Pass-through slot for the Guided Plunger's inward trigger arm
      - Captive M4 hex nut traps for all 6 Chassis/Bezel mounting bolts
      - Interleaved rear hinge knuckles + lower-window M5 clamping boss
    """
    z_split = 0.3
    z_out = p.clamp_left_outer_z  # = 23.6 mm
    z_flange_back = p.grip_half_z + p.grip_liner_gap  # = 17.6 mm (6.0 mm thick backing flange)
    grip_cut = _build_grip_cutout(p)

    x_rear = p.grip_rear_x + p.clamp_rear_wall_x
    x_front_grip = p.grip_front_x - 3.0

    with BuildPart() as part:
        # 1. Main rear-grip wrap + lower-window indexing boss (Z = z_split .. z_out)
        with BuildSketch(Plane.XY.offset(z_split)):
            w_x = x_rear - x_front_grip
            h_y = p.clamp_y_max - p.clamp_y_min
            with Locations([((x_rear + x_front_grip) / 2.0, (p.clamp_y_max + p.clamp_y_min) / 2.0)]):
                RectangleRounded(w_x, h_y, 6.0)
            # Lower D-handle window indexing & clamping boss
            with Locations([(p.clamp_bolt_x + 4.0, p.clamp_bolt_y)]):
                RectangleRounded(26.0, 17.0, 5.0)
        extrude(amount=(z_out - z_split))

        # Subtract conformal grip pocket
        part.part -= grip_cut

        # Clear trigger & upper hood zone inside the D-handle window (Z = z_split .. z_flange_back)
        with BuildSketch(Plane.XY.offset(z_split - 1.0)):
            with Locations([(-1.75, 0.0)]):
                Rectangle(36.5, 40.0)
        extrude(amount=(z_flange_back - z_split + 1.0), mode=Mode.SUBTRACT)

        # 2. Forward Chassis Backing Flange (Z = z_flange_back .. z_out, 6.0 mm thick!)
        #    Clear of front guard bar (Z = ±12 mm) and lock-off button (Y >= 19.2 mm)!
        with BuildSketch(Plane.XY.offset(z_flange_back)):
            # Circular backing behind cam pod (matches Chassis Plate outer contour!)
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.chassis_cam_r)
            # 4 mounting ear pads around cam
            for bx, by in cam_bolt_positions(p):
                with Locations([(bx, by)]):
                    Circle(6.0)
            # Bridge connecting cam backing cleanly into rear grip wrap (top <= clamp_y_max = 16.5!)
            with Locations([(-4.0, -1.5)]):
                RectangleRounded(48.0, 36.0, 6.0)
        extrude(amount=(z_out - z_flange_back))

        # 3. Tight Pass-through Channel + Twin 11 mm Inward Vertical Guide Rails for Plunger Arm!
        #    Arm is Y = -7.0..+4.0 mm (11.0 mm tall).
        #    Channel is Y = -7.2..+4.2 mm (11.4 mm tall -> 0.20 mm/side, matching 03_chassis_plate!)
        #    Twin 3.5 mm thick guide rails protrude 11.1 mm inward (Z = z_flange_back -> +9.5 mm,
        #    cleanly clear of trigger at Z = +8.0 mm!) above & below the arm -> ZERO vertical wiggle,
        #    prints straight upward off the bed with ZERO overhangs/supports!
        y_arm_bot = -p.plunger_height_y / 2.0                   # -7.0 mm
        y_arm_top = y_arm_bot + p.plunger_arm_height_y          # +4.0 mm
        y_arm_mid = 0.5 * (y_arm_bot + y_arm_top)               # -1.5 mm
        slot_h_y = p.plunger_arm_height_y + 2.0 * p.plunger_clear  # 11.4 mm (0.20 mm/side!)

        # First add the twin inward guide rails (Z = +9.5 .. z_flange_back, X = -16.5 .. +10.0)
        z_rail_tip = 9.5
        rail_x0, rail_x1 = -16.5, 10.0
        rail_cx = 0.5 * (rail_x0 + rail_x1)
        rail_w_x = rail_x1 - rail_x0
        rail_thick_y = 3.5
        with BuildSketch(Plane.XY.offset(z_rail_tip)):
            # Upper guide rail (Y = +4.2 .. +7.7 mm)
            with Locations([(rail_cx, y_arm_top + p.plunger_clear + rail_thick_y / 2.0)]):
                RectangleRounded(rail_w_x, rail_thick_y, 1.0)
            # Lower guide rail (Y = -10.7 .. -7.2 mm)
            with Locations([(rail_cx, y_arm_bot - p.plunger_clear - rail_thick_y / 2.0)]):
                RectangleRounded(rail_w_x, rail_thick_y, 1.0)
        extrude(amount=(z_flange_back - z_rail_tip) + 1.0)

        # Cut the tight 11.4 mm tall pass-through channel straight through the flange (X = -16.7 .. +10.9)
        with BuildSketch(Plane.XY.offset(z_rail_tip - 1.0)):
            with Locations([(-2.9, y_arm_mid)]):
                RectangleRounded(27.6, slot_h_y, 0.8)
        extrude(amount=(z_out - z_rail_tip) + 2.0, mode=Mode.SUBTRACT)

        # 4. Fixed M4x45 center bolt hole + non-rotating M4 hex head/nut capture pocket on back!
        #    Depth = 3.6 mm (fits ISO 4017 M4 hex head 2.8 mm OR M4 jam nut 3.2 mm cleanly!)
        with BuildSketch(Plane.XY.offset(z_flange_back - 1.0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.center_bolt_d / 2.0)
        extrude(amount=(z_out - z_flange_back) + 2.0, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.XY.offset(z_flange_back)):
            with Locations([(p.cam_x, p.cam_y)]):
                RegularPolygon(p.m4_nut_af / math.sqrt(3.0), side_count=6)
        extrude(amount=3.6, mode=Mode.SUBTRACT)

        # 5A. 4x front M4 Bezel+Chassis mounting holes + captive M4 hex nut traps on back (3.6 mm deep)
        front_m4 = cam_bolt_positions(p)
        with BuildSketch(Plane.XY.offset(z_flange_back - 1.0)):
            with Locations(front_m4):
                Circle(p.mount_bolt_d / 2.0)
        extrude(amount=(z_out - z_flange_back) + 2.0, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.XY.offset(z_flange_back)):
            with Locations(front_m4):
                RegularPolygon(p.m4_nut_af / math.sqrt(3.0), side_count=6)
        extrude(amount=3.6, mode=Mode.SUBTRACT)

        # 5B. 2x rear tail M4 holes: screw enters from inner contoured pocket!
        #     - Through-bore punches all the way from Z=10.0 mm (deep inside contoured grip pocket) to z_out
        #     - Generous Ø8.8 mm counterbore recess (Z=10.0 .. z_out - 3.2 mm) buries an M4 SHCS (Ø7.0×4.0)
        #       OR M4 Hex head (8.1 across corners × 2.8) completely below the contoured grip surface!
        #     - Captive M4 hex nuts live on the outer face of 03_chassis_plate -> zero risk of long bolts hitting saw!
        rear_m4 = rear_bolt_positions(p)
        z_cb_floor = z_out - 3.2  # Leaves 3.2 mm solid clamping web (4.6–7.4 mm recess below grip contour!)
        with BuildSketch(Plane.XY.offset(10.0)):
            with Locations(rear_m4):
                Circle(p.mount_bolt_d / 2.0)
        extrude(amount=(z_out - 10.0) + 1.0, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.XY.offset(10.0)):
            with Locations(rear_m4):
                Circle(4.4)  # Ø8.8 mm counterbore (fits M4 cap head OR M4 hex head!)
        extrude(amount=(z_cb_floor - 10.0), mode=Mode.SUBTRACT)

        # 6. Lower-window M5 quick-detach thumbscrew clearance hole (countersink pocket on outer face)
        with BuildSketch(Plane.XY.offset(z_split - 1.0)):
            with Locations([(p.clamp_bolt_x, p.clamp_bolt_y)]):
                Circle(p.clamp_bolt_d / 2.0)
        extrude(amount=(z_out - z_split) + 2.0, mode=Mode.SUBTRACT)

        # 7. Interleaved rear hinge knuckles (center knuckle [-28.9..-3.1] -> 0.6 mm axial gap, 54 mm total span)
        kn = _add_hinge_knuckles(p, [(-28.9, -3.1)], z_split, z_out)
        part.part += kn
        part.part -= grip_cut  # Ensure zero intrusion into grip pocket

    return part.part


# =============================================================================
# 3. Chassis Plate (Pure 2.5D — 3D Print OR CNC 6061-T6 Aluminum)
# =============================================================================

def build_chassis_plate_text(p: Params) -> Part:
    """Part 03b: Flush embedded multicolor circumferential legends (0.60 mm = 3x 0.20 mm layers).

    Placed concentrically around the knob circumference on 03_chassis_plate's outer rim
    (completely outside the R = 30.0 mm knob wing sweep AND clear of the 4 bezel bolt ears!):
      - 12 o'clock (above knob): Bold 'OFF' — red pointer wing points straight AT it when locked OFF
      - 3 o'clock arc (right rim, 60°..120° CW): Curved tapered CW speed-ramp wedge + arrowhead
      - 6 o'clock (below knob) : Bold 'MAX' — red pointer wing points straight AT it at full speed
    """
    z1 = p.chassis_z1
    inlay_depth = 0.60  # 3 crisp 0.20 mm layers flush on the build plate (only 3 filament swaps!)
    cx, cy = p.cam_x, p.cam_y

    # Build curved tapered CW speed-ramp wedge between 1:30 & 4:30 bezel ears (math +30° down to -20°)
    # + crisp CW arrowhead from -20° to -30° (100% clear of both ears & R=30 knob wing!)
    n_arc = 20
    a_top = 30.0     # math deg (+30° = 60° CW from 12 o'clock)
    a_bot = -20.0    # math deg (-20° = 110° CW from 12 o'clock)
    a_tip = -30.0    # math deg (-30° = 120° CW -> arrowhead tip pointing CW toward MAX!)
    r_inner = 31.8   # 1.8 mm clear outside R = 30.0 mm knob wing sweep!
    outer_pts = []
    inner_pts = []
    for i in range(n_arc + 1):
        u = i / n_arc
        ang = math.radians(a_top + (a_bot - a_top) * u)
        # Taper thickness smoothly from 1.2 mm (top) -> 3.8 mm (bottom)
        w = 1.2 + 2.6 * u
        r_out = r_inner + w
        outer_pts.append((cx + r_out * math.cos(ang), cy + r_out * math.sin(ang)))
        inner_pts.append((cx + r_inner * math.cos(ang), cy + r_inner * math.sin(ang)))
    # Add crisp CW arrowhead flares at a_bot and tip at a_tip
    ang_b = math.radians(a_bot)
    ang_t = math.radians(a_tip)
    r_mid_arrow = r_inner + 1.9
    arrow_pts = [
        (cx + (r_inner + 5.0) * math.cos(ang_b), cy + (r_inner + 5.0) * math.sin(ang_b)),
        (cx + r_mid_arrow * math.cos(ang_t), cy + r_mid_arrow * math.sin(ang_t)),
        (cx + (r_inner - 0.6) * math.cos(ang_b), cy + (r_inner - 0.6) * math.sin(ang_b)),
    ]
    ramp_poly = outer_pts + arrow_pts + list(reversed(inner_pts))

    with BuildPart() as txt:
        with BuildSketch(Plane.XY.offset(z1 - inlay_depth)):
            # Bold OFF centered directly above knob (12 o'clock, R = 34.6 mm)
            with Locations([(cx, cy + 34.6)]):
                Text("OFF", font_size=5.4, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
            # Bold MAX centered directly below knob (6 o'clock, R = 34.6 mm)
            with Locations([(cx, cy - 34.6)]):
                Text("MAX", font_size=5.4, font_style=FontStyle.BOLD, align=(Align.CENTER, Align.CENTER))
            # Curved tapered CW speed-ramp arrow along the right circumference
            with BuildLine():
                Polyline(ramp_poly, close=True)
            make_face()
        extrude(amount=inlay_depth)
    return txt.part


def build_chassis_plate(p: Params) -> Part:
    """Part 03: Mechanism Chassis Plate (Z = chassis_z0 .. chassis_z1).

    Single-setup 2.5D part (all pockets cut from back face Z = chassis_z0):
      - Circular Spiral Cam pocket (depth 8.0 mm, R = 26.2 mm)
      - Guided Plunger linear channel (depth 8.0 mm, width 14.4 mm)
      - Through-bore Ø22.5 mm for Cam bearing journal
      - 4x M4 front Bezel+Chassis through-holes + 2x rear captive M4 hex nut traps
      - Concentric top/bottom/right legend rim (R = 38.8 mm at 12 & 6 o'clock) with
        0.60 mm flush embedded OFF / curved CW speed-ramp / MAX multicolor inlay pockets!
    """
    z0 = p.chassis_z0
    z_tot = p.chassis_thickness
    pocket_r = p.cam_r_max + 0.7  # 26.2 mm (0.7 mm radial clearance)
    chan_w = p.plunger_height_y + 2.0 * p.plunger_clear  # 14.4 mm

    with BuildPart() as part:
        # Outer 2.5D silhouette
        with BuildSketch(Plane.XY.offset(z0)):
            # Main circular cam housing
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.chassis_cam_r)
            # Clean concentric top (OFF) & bottom (MAX) label rim tabs + right speed-ramp flange
            with Locations([(p.cam_x, p.cam_y + 34.6)]):
                RectangleRounded(22.0, 9.6, 4.5)
            with Locations([(p.cam_x, p.cam_y - 34.6)]):
                RectangleRounded(22.0, 9.6, 4.5)
            # Smoothly blend right circumference out to R = 38.2 mm between the 1:30 & 4:30 bezel ears!
            n_rim = 24
            rim_pts = [(p.cam_x, p.cam_y)]
            for i in range(n_rim + 1):
                a = math.radians(38.0 - 76.0 * (i / n_rim))
                rim_pts.append((p.cam_x + 38.2 * math.cos(a), p.cam_y + 38.2 * math.sin(a)))
            with BuildLine():
                Polyline(rim_pts, close=True)
            make_face()
            # 4 mounting ears around cam
            for bx, by in cam_bolt_positions(p):
                with Locations([(bx, by)]):
                    Circle(6.0)
            # Rear plunger-guide tail extending to X = chassis_tail_x (Y = -16.5..+16.5, flush w/ clamp)
            tail_w = p.chassis_tail_x - p.cam_x
            with Locations([((p.cam_x + p.chassis_tail_x) / 2.0, 0.0)]):
                RectangleRounded(tail_w, 33.0, 5.0)
        extrude(amount=z_tot)

        # Pocket from back face (Z = z0 .. z0 + chassis_pocket_depth):
        # Cam cavity + Plunger linear guide channel
        with BuildSketch(Plane.XY.offset(z0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(pocket_r)
            # Plunger channel from cam center to rear clearance past MAX stroke
            chan_x0 = p.cam_x
            chan_x1 = p.cam_x + p.cam_r_min + p.plunger_slider_len_x + p.cam_stroke + 3.0
            with Locations([((chan_x0 + chan_x1) / 2.0, 0.0)]):
                Rectangle(chan_x1 - chan_x0, chan_w)
        extrude(amount=p.chassis_pocket_depth, mode=Mode.SUBTRACT)

        # Through-bore for Cam Hub Ø22 mm bearing journal
        with BuildSketch(Plane.XY.offset(z0 - 1.0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.hub_journal_d / 2.0 + p.hub_journal_clear)
        extrude(amount=z_tot + 2.0, mode=Mode.SUBTRACT)

        # 4x M4 front Bezel+Chassis through-holes
        with BuildSketch(Plane.XY.offset(z0 - 1.0)):
            with Locations(cam_bolt_positions(p)):
                Circle(p.mount_bolt_d / 2.0)
        extrude(amount=z_tot + 2.0, mode=Mode.SUBTRACT)

        # 2x M4 rear tail bolts + captive M4 hex nut traps on outer front face (4.0 mm deep)
        # (Screws enter from inner contoured recess in 02_clamp_left -> excess length exits outward safely!)
        with BuildSketch(Plane.XY.offset(z0 - 1.0)):
            with Locations(rear_bolt_positions(p)):
                Circle(p.mount_bolt_d / 2.0)
        extrude(amount=z_tot + 2.0, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.XY.offset(z0 + z_tot - 4.0)):
            with Locations(rear_bolt_positions(p)):
                RegularPolygon(p.m4_nut_af / math.sqrt(3.0), side_count=6)
        extrude(amount=5.0, mode=Mode.SUBTRACT)

        # Subtract exact 0.60 mm flush multicolor text inlay pockets from front face
        part.part -= build_chassis_plate_text(p)

    return part.part


# =============================================================================
# 4. Spiral Cam + Integral Double-D Drive Hub (3D Print OR CNC Delrin/6061)
# =============================================================================

def build_spiral_cam_hub(p: Params) -> Part:
    """Part 04: Archimedean Spiral Cam + Bearing Journal + Double-D Drive Sleeve.

    Built in OFF (alpha = 0 deg) orientation, centered at (cam_x, cam_y).
    Z span:
      - Cam flange : chassis_z0 + fric_washer_z .. chassis_web_z0 - 0.3
      - Journal    : through Chassis Plate front web (Ø20.0 mm)
      - Double-D   : extends hub_sleeve_len_z past chassis_z1 for Sliding Knob
      - Internal   : Ø16.2 mm clutch counterbore down to 4.0 mm internal flange
                     with Ø6.4 mm bore for the fixed M6 center bolt.
    """
    z_cam0 = p.chassis_z0 + p.fric_washer_z          # 24.6 mm (sits on back friction washer)
    z_cam1 = p.chassis_web_z0 - 0.3                  # 31.3 mm (6.7 mm thick cam lobe)
    z_journal1 = p.chassis_z1                        # 35.6 mm
    z_sleeve1 = p.chassis_z1 + p.hub_sleeve_len_z    # 48.6 mm

    # Sample spiral cam profile smoothly (every 3 degrees -> 120 points)
    n_pts = 120
    pts = []
    for i in range(n_pts):
        ang = i * (360.0 / n_pts)
        r = cam_radius_at_local_deg(ang, p)
        rad = math.radians(ang)
        pts.append((p.cam_x + r * math.cos(rad), p.cam_y + r * math.sin(rad)))

    with BuildPart() as part:
        # 1. Spiral Cam Flange
        with BuildSketch(Plane.XY.offset(z_cam0)):
            with BuildLine():
                Spline(pts, periodic=True)
            make_face()
        extrude(amount=(z_cam1 - z_cam0))

        # 2. Cylindrical Bearing Journal (Ø20.0 mm) through Chassis front web
        with BuildSketch(Plane.XY.offset(z_cam1)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.hub_journal_d / 2.0)
        extrude(amount=(z_journal1 - z_cam1))

        # 3. Double-D Drive Sleeve extending forward for Sliding Knob
        with BuildSketch(Plane.XY.offset(z_journal1)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.hub_journal_d / 2.0)
                Rectangle(p.hub_flat_across, p.hub_journal_d + 4.0, mode=Mode.INTERSECT)
        extrude(amount=(z_sleeve1 - z_journal1))

        # 4. Center through-bore for fixed M6 bolt
        with BuildSketch(Plane.XY.offset(z_cam0 - 1.0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.center_bolt_d / 2.0)
        extrude(amount=(z_sleeve1 - z_cam0) + 2.0, mode=Mode.SUBTRACT)

        # 5. Internal clutch counterbore (Ø16.2 mm) down to 4.0 mm internal flange
        #    Note: Ø16.2 vs 16.0 mm across-flats? Wait! Check wall thickness at Double-D flats!
        #    16.0 mm across flats -> half-width = 8.0 mm; Ø16.2 -> radius = 8.1 mm -> WOULD BREAK THROUGH FLATS!
        #    Let's check: M6 Nyloc Nut is 10 mm across flats (11.55 mm across corners),
        #    and Belleville washer is Ø12.5 mm! A Ø13.2 mm counterbore gives 1.4 mm solid wall
        #    at the 16.0 mm Double-D flats (and fits a 10 mm needle-nose / thin-wall socket OR
        #    make Double-D flats 17.6 mm across on Ø20 mm -> 1.8 mm wall with Ø14.0 mm bore!).
        #    Wait: let's check Ø13.6 mm bore with 17.6 mm flats on Ø20.0 mm sleeve!
        #    - M6 Nyloc Nut corners = 11.55 mm (plenty of room inside Ø13.6 mm! Standard 10 mm
        #      3/8" or 1/4" drive socket is Ø14.0–14.5 mm, so if we use Ø14.6 mm counterbore with
        #      Ø21.0 mm hub journal & 18.0 mm flats -> 1.7 mm solid wall everywhere AND any 1/4"-drive
        #      10 mm socket fits right inside!! Even better: keep M6 nut right near the front or
        #      use a 1/4"-drive 10 mm socket which is Ø14.2 mm OD!)
        cb_r = min(p.hub_counterbore_d / 2.0, p.hub_flat_across / 2.0 - 1.5)
        with BuildSketch(Plane.XY.offset(z_cam0 + p.hub_flange_z)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(cb_r)
        extrude(amount=(z_sleeve1 - (z_cam0 + p.hub_flange_z)) + 1.0, mode=Mode.SUBTRACT)

    return part.part


# =============================================================================
# 5. Guided Plunger with Inward Trigger Arm (Pure 2.5D X-Z Extrusion!)
# =============================================================================

def build_guided_plunger(p: Params) -> Part:
    """Part 05: Captive L-Shaped Guided Plunger (built in OFF position, X_left = cam_x + cam_r_min).

    Key features:
      - Bottom face (Y = -7.0 mm) is 100% flat on print bed -> continuous filament wraps L-bend, ZERO supports!
      - Slider block is 14.0 mm tall (Y = -7..+7) while Trigger Arm steps down to 11.0 mm tall (Y = -7..+4)
        and starts 2.0 mm behind the cam nose -> captured on TOP rail, FRONT nose, and REAR tail behind
        02_clamp_left so it CANNOT fall out or tilt even when off the saw!
      - Closed-wall side-insert captive M4 Nyloc Nut slot (5.3 mm wide in X, 7.2 mm tall in Y, entered from
        Z = -6 mm tip) -> nut is backed by 2.6 mm solid plastic on BOTH sides so it can NEVER push out,
        and Nyloc ring keeps the M4 screw rock-solid with zero rattle!
    """
    x_left = p.cam_x + p.cam_r_min                           # -17.5 mm at OFF
    x_arm_front = x_left + p.plunger_arm_x_offset            # -15.5 mm at OFF (2.0 mm front capture lip!)
    x_arm_back = x_arm_front + p.plunger_arm_x_width         # -5.0 mm at OFF (bumper reaches -1.5..-4.0 mm)
    x_tail = x_left + p.plunger_slider_len_x                 # +14.0 mm at OFF (+26.5 mm at MAX)

    z_sl0 = p.chassis_z0 + 0.25                              # 26.85 mm (0.25 mm clear of Left Clamshell)
    z_sl1 = z_sl0 + p.plunger_thickness_z                    # 34.35 mm (0.25 mm clear of Chassis web 34.6)
    z_arm_end = p.plunger_arm_z_end                          # -6.0 mm (straddles trigger Z=0)

    y_bot = -p.plunger_height_y / 2.0                        # -7.0 mm (flat on print bed!)
    y_arm_top = y_bot + p.plunger_arm_height_y               # +4.0 mm (leaves 3.0 mm top capture rail!)
    y_screw = 0.5 * (y_bot + y_arm_top)                      # -1.5 mm (centered on 11 mm trigger arm!)

    # Plane(origin=(0, y_top, 0), x_dir=(1,0,0), z_dir=(0,-1,0)): local_x = X, local_y = +Z, extrude goes in -Y!
    pl_slider = Plane(origin=(0.0, p.plunger_height_y / 2.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
    pl_arm = Plane(origin=(0.0, y_arm_top, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))

    pts_slider = [
        (x_left, z_sl1),
        (x_tail, z_sl1),
        (x_tail, z_sl0),
        (x_left, z_sl0),
    ]
    pts_arm = [
        (x_arm_front, z_sl0 + 1.5),
        (x_arm_back + 4.0, z_sl0 + 1.5),
        (x_arm_back + 4.0, z_sl0),
        (x_arm_back, z_sl0 - 4.0),   # 45-deg reinforcing corner gusset!
        (x_arm_back, z_arm_end),
        (x_arm_front, z_arm_end),
    ]

    with BuildPart() as part:
        # 1. Full-height Slider Block (Y = -7.0..+7.0 mm)
        with BuildSketch(pl_slider):
            with BuildLine():
                Polyline(pts_slider, close=True)
            make_face()
        extrude(amount=p.plunger_height_y)

        # 2. Stepped Trigger Arm (Y = -7.0..+4.0 mm -> 3.0 mm top retention rail!)
        with BuildSketch(pl_arm):
            with BuildLine():
                Polyline(pts_arm, close=True)
            make_face()
        extrude(amount=p.plunger_arm_height_y)

        # 3. Crowned follower nose (R = plunger_nose_r) on the -X contact edge of the slider
        with BuildSketch(Plane.XY.offset(z_sl0 - 0.5)):
            with Locations([(x_left + p.plunger_nose_r / 2.0, 0.0)]):
                Rectangle(p.plunger_nose_r, p.plunger_height_y + 2.0)
            with Locations([(x_left + p.plunger_nose_r, 0.0)]):
                Circle(p.plunger_nose_r, mode=Mode.SUBTRACT)
            with Locations([(x_left + p.plunger_nose_r + 5.0, 0.0)]):
                Rectangle(10.0, p.plunger_height_y + 2.0, mode=Mode.SUBTRACT)
        extrude(amount=(z_sl1 - z_sl0) + 1.0, mode=Mode.SUBTRACT)

        # 4. M4 screw through-bore centered at (Y = y_screw = -1.5, Z = 0.0)
        pl_yz_front = Plane(origin=(x_arm_front - 1.0, y_screw, 0.0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
        with BuildSketch(pl_yz_front):
            Circle(p.bumper_screw_d / 2.0)
        extrude(amount=p.plunger_arm_x_width + 2.0, mode=Mode.SUBTRACT)

        # 5. Side-insert CAPTIVE M4 Nyloc Nut slot (entered from Z = -6.0 free tip to Z = +4.1 mm!)
        #    Generous 5.5 mm × 7.5 mm slot (tuned for ASA shrinkage + 6.92×4.9 mm M4 Nyloc nuts!)
        #    Backed by 2.2 mm solid plastic on BOTH -X and +X walls -> easy drop-in, zero wall cracking!
        x_arm_mid = 0.5 * (x_arm_front + x_arm_back)
        slot_w_x = p.plunger_nyloc_thick  # 5.5 mm
        slot_h_y = p.plunger_nyloc_af     # 7.5 mm (locks 7.99 mm hex corners cleanly!)
        z_slot_end = 4.1                  # Centers hex nut cleanly on Z = 0
        with BuildSketch(Plane.XY.offset(z_arm_end - 0.5)):
            with Locations([(x_arm_mid, y_screw)]):
                Rectangle(slot_w_x, slot_h_y)
        extrude(amount=(z_slot_end - z_arm_end) + 0.5, mode=Mode.SUBTRACT)

    return part.part


# =============================================================================
# 6. Push-to-Turn Locking Bezel (Pure 2.5D — Zero Undercuts!)
# =============================================================================

def build_locking_bezel(p: Params) -> Part:
    """Part 06: Balanced 3-Point Tripod Push-to-Turn Locking Bezel (Z = bezel_z0 .. bezel_z1).

    Single-setup 2.5D CNC or zero-support 3D print (face-down on Z = bezel_z1):
      - Front 3.5 mm (bezel_ring_z0 .. bezel_z1): solid ring with 3 unequal-spacing tripod
        notches at CW angles (0°, 100°, 220°) — gaps 100°/120°/140° (<180° each so center
        spring lies STRICTLY inside the 3-lug support triangle -> ZERO knob tilt!):
          * 0° (12 o'clock): primary lock notch out to R = 19.6 mm (width 5.2 mm)
          * 100° & 220° CW : shallow balance notches out to R = 16.8 mm (width 4.6 mm)
        Because all 3 gaps are unequal AND 0° lug (R=18.6) is longer than the 100°/220° notches,
        all 3 lugs ONLY align at 0° OFF (never accidentally locking at any running angle!).
      - Back 4.0 mm (bezel_z0 .. bezel_ring_z0):
          * Full 360° inner clearance track (R = 16.8 mm) so balance lugs glide freely all around
          * Right-semicircle outer track (R = 19.6 mm, +100° CW to -100°) for primary 0° lug,
            giving solid built-in 0° CCW and 180° CW hard stops!
      - 4.2 mm deep Ø8.0 mm M4 SHCS counterbores on front face + OFF / + / MAX legends.
    """
    z0 = p.bezel_z0
    z1 = p.bezel_z1
    z_tot = z1 - z0
    r_outer = 24.5

    with BuildPart() as part:
        # 1. Outer bezel body + 4x M4 mounting ears
        with BuildSketch(Plane.XY.offset(z0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(r_outer)
            for bx, by in cam_bolt_positions(p):
                with Locations([(bx, by)]):
                    Circle(6.4)  # 6.4 mm ear radius -> 2.1 mm solid wall around Ø8.6 mm pan-head counterbore!
                ang = math.degrees(math.atan2(by - p.cam_y, bx - p.cam_x))
                mx = 0.5 * (p.cam_x + bx)
                my = 0.5 * (p.cam_y + by)
                dist = math.hypot(bx - p.cam_x, by - p.cam_y)
                with Locations([(mx, my)]):
                    Rectangle(dist, 10.0, rotation=ang)
        extrude(amount=z_tot)

        # 2. Through-bore for Knob Barrel (Ø26.2 mm)
        with BuildSketch(Plane.XY.offset(z0 - 1.0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.bezel_bore_d / 2.0)
        extrude(amount=z_tot + 2.0, mode=Mode.SUBTRACT)

        # 3. Three Tripod Lock Notches cut ALL THE WAY THROUGH at CW angles (0°, 100°, 220°)
        #    Note: math angle = 90° - cw_deg!
        notch_specs = [
            (0.0, p.lock_notch_w, p.lock_pocket_r_outer),         # 12 o'clock primary notch
            (100.0, p.balance_notch_w, p.balance_pocket_r_outer), # ~3:20 balance notch
            (220.0, p.balance_notch_w, p.balance_pocket_r_outer), # ~7:20 balance notch
        ]
        with BuildSketch(Plane.XY.offset(z0 - 1.0)):
            for cw_deg, nw, nr in notch_specs:
                math_deg = 90.0 - cw_deg
                rad = math.radians(math_deg)
                cx_n = p.cam_x + (nr / 2.0) * math.cos(rad)
                cy_n = p.cam_y + (nr / 2.0) * math.sin(rad)
                with Locations([(cx_n, cy_n)]):
                    Rectangle(nr, nw, rotation=math_deg)
        extrude(amount=z_tot + 2.0, mode=Mode.SUBTRACT)

        # 4. Internal Clearance Pocket milled from BACK face (Z = z0 .. z0 + bezel_gap_z):
        #    - Full 360° inner circle (R = balance_pocket_r_outer) for 100° & 220° balance lugs
        #    - Right-semicircle outer arc (+100° CW to -100°, R = lock_pocket_r_outer) for primary 0° lug
        #      -> leaves solid left outer wall as built-in 0° CCW and 180° CW hard stops!
        n_arc = 40
        arc_pts = [(p.cam_x, p.cam_y)]
        a_start = 100.0
        a_end = -100.0
        for i in range(n_arc + 1):
            a = math.radians(a_start + (a_end - a_start) * (i / n_arc))
            arc_pts.append((p.cam_x + p.lock_pocket_r_outer * math.cos(a), p.cam_y + p.lock_pocket_r_outer * math.sin(a)))
        with BuildSketch(Plane.XY.offset(z0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.balance_pocket_r_outer)
            with BuildLine():
                Polyline(arc_pts, close=True)
            make_face()
        extrude(amount=p.bezel_gap_z, mode=Mode.SUBTRACT)

        # 5. 4x M4 smooth through-holes (Ø4.6 mm) + 4.5 mm deep Ø8.6 mm counterbores on front face!
        #    Buries BOTH M4 Pan-Head (Ø8.0 × 3.1 mm) AND M4 SHCS (Ø7.0 × 4.0 mm) heads completely flush
        #    below z1 so pushed-in Wing Knob clears all 4 heads and M4×20 screws engage cleanly!
        with BuildSketch(Plane.XY.offset(z0 - 1.0)):
            with Locations(cam_bolt_positions(p)):
                Circle(p.mount_bolt_d / 2.0)
        extrude(amount=z_tot + 2.0, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.XY.offset(z1 - 4.5)):
            with Locations(cam_bolt_positions(p)):
                Circle(4.3)  # Ø8.6 mm counterbore (fits M4 Pan Head Ø8.0 & SHCS Ø7.0; 3.0 mm flange left!)
        extrude(amount=5.5, mode=Mode.SUBTRACT)

    return part.part


# =============================================================================
# 7. Push-to-Turn Wing Knob (3D Print — Zero Supports when printed face-down!)
# =============================================================================

def build_wing_knob(p: Params) -> Part:
    """Part 07: Ergonomic Push-to-Turn Wing Knob (built in LOCKED-OUT, OFF=0° position).

    Z positions when LOCKED OUT (spring extended):
      - Locking lug : bezel_ring_z0 + 0.25 .. bezel_ring_z0 + 3.25 (inside 0° notch!)
      - Barrel      : bezel_ring_z0 + 0.25 .. knob_flange_z0
      - Grip flange : bezel_z1 + push_travel + 0.5 .. +13.0 mm (clears bezel when pushed IN!)
      - End wall    : 4.0 mm thick with Ø6.6 mm center bore for fixed M6 bolt
      - Cap recess  : outer M6 washer + nyloc nut sits flush inside top face
    """
    z_lug0 = p.bezel_ring_z0 + 0.25                  # 39.85 mm (35.85 when pushed IN 4.0 mm!)
    z_lug1 = z_lug0 + p.lock_lug_z                   # 42.85 mm (38.85 when pushed IN!)
    z_flange0 = p.bezel_z1 + p.knob_push_travel + 0.6  # 47.7 mm (43.7 when IN -> 0.6 clear of 43.1!)
    z_wall0 = z_flange0 + 5.5                        # spring ceiling (~16 mm spring room!)
    z_wall1 = z_wall0 + 4.0                          # 4 mm end wall
    z_top = z_wall1 + 8.5                            # outer M4×45 hex bolt + washer + nyloc sits 100% flush!

    with BuildPart() as part:
        # 1. Main cylindrical grip body + ergonomic pointer wing (pointing to 12 o'clock = OFF)
        with BuildSketch(Plane.XY.offset(z_flange0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.knob_od / 2.0)
                # Scalloped finger flutes around perimeter (8 flutes, skipping wing at 12 o'clock)
                for ang in (35, 75, 115, 155, 195, 235, 275, 315):
                    rad = math.radians(ang)
                    r_flute = p.knob_od / 2.0 + 1.8
                    with Locations([(r_flute * math.cos(rad), r_flute * math.sin(rad))]):
                        Circle(4.2, mode=Mode.SUBTRACT)
            # Pointer wing pointing straight UP (+Y, 12 o'clock = OFF)
            with Locations([(p.cam_x, p.cam_y + p.knob_wing_len / 2.0)]):
                RectangleRounded(p.knob_wing_w, p.knob_wing_len, 4.0)
        extrude(amount=(z_top - z_flange0))

        # 2. Inner cylindrical barrel (Ø23.4 mm) extending from flange back to z_lug0
        with BuildSketch(Plane.XY.offset(z_lug0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.knob_barrel_od / 2.0)
        extrude(amount=(z_flange0 - z_lug0))

        # 3. Three Balanced Tripod Push-to-Turn Lugs at CW angles (0°, 100°, 220°):
        #    - 0° (12 o'clock): primary lock & 0°/180° stop lug (R = 18.6 mm, width 4.6 mm)
        #    - 100° & 220° CW : balance lugs (R = 16.0 mm, width 4.0 mm) -> center spring sits
        #      strictly inside the 3-lug triangle so axial load is 100% balanced (ZERO knob tilt!)
        lug_specs = [
            (0.0, p.lock_lug_w, p.lock_lug_r_outer),
            (100.0, p.balance_lug_w, p.balance_lug_r_outer),
            (220.0, p.balance_lug_w, p.balance_lug_r_outer),
        ]
        with BuildSketch(Plane.XY.offset(z_lug0)):
            for cw_deg, lw, lr in lug_specs:
                math_deg = 90.0 - cw_deg
                rad = math.radians(math_deg)
                cx_l = p.cam_x + (lr / 2.0) * math.cos(rad)
                cy_l = p.cam_y + (lr / 2.0) * math.sin(rad)
                with Locations([(cx_l, cy_l)]):
                    Rectangle(lr, lw, rotation=math_deg)
        extrude(amount=p.lock_lug_z)

        # 4. Internal Double-D Drive Bore (tighter 0.18 mm radial clearance for crisp zero-wobble slide!)
        #    Runs from z_lug0 all the way up to z_wall0 (deep enough for full 4 mm push-in!)
        dd_r = p.hub_journal_d / 2.0 + p.knob_dd_clear_r          # 11.18 mm
        dd_flat = p.hub_flat_across + 2.0 * p.knob_dd_clear_r     # 18.96 mm (0.18 mm/side clearance)
        with BuildSketch(Plane.XY.offset(z_lug0 - 0.5)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(dd_r)
                Rectangle(dd_flat, dd_r * 2.4, mode=Mode.INTERSECT)
        extrude(amount=(z_wall0 - z_lug0) + 0.5, mode=Mode.SUBTRACT)

        # 5. Center M4 bolt clearance hole through end wall (z_wall0 .. z_wall1)
        with BuildSketch(Plane.XY.offset(z_wall0 - 1.0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(p.center_bolt_d / 2.0 + 0.1)
        extrude(amount=(z_top - z_wall0) + 2.0, mode=Mode.SUBTRACT)

        # 6. Outer M4 retention nut & washer counterbore recess (Ø13.0 mm, fits 7 mm socket!)
        with BuildSketch(Plane.XY.offset(z_wall1)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(6.5)
        extrude(amount=(z_top - z_wall1) + 1.0, mode=Mode.SUBTRACT)

        # 7. Engraved pointer arrow stripe on front face of wing
        with BuildSketch(Plane.XY.offset(z_top - 0.8)):
            with Locations([(p.cam_x, p.cam_y + 18.0)]):
                RectangleRounded(3.0, 14.0, 1.0)
        extrude(amount=1.0, mode=Mode.SUBTRACT)

    return part.part


# =============================================================================
# 8. Printable M4 Clamping Thumbscrew Knob + 9. Friction Washers + 10. M6->M4 Retrofit Kit
# =============================================================================

def build_clamp_thumbknob(p: Params) -> Part:
    """Part 08: Knurled press-fit knob for a standard M4x60 hex bolt (quick-detach)."""
    with BuildPart() as part:
        with BuildSketch(Plane.XY):
            Circle(9.5)
            for i in range(6):
                ang = math.radians(i * 60.0)
                with Locations([(10.0 * math.cos(ang), 10.0 * math.sin(ang))]):
                    Circle(2.4, mode=Mode.SUBTRACT)
        extrude(amount=10.0)
        # M4 through hole
        with BuildSketch(Plane.XY.offset(-1.0)):
            Circle(p.clamp_bolt_d / 2.0)
        extrude(amount=12.0, mode=Mode.SUBTRACT)
        # M4 hex head press-fit pocket (7.2 mm across flats, 3.8 mm deep)
        with BuildSketch(Plane.XY.offset(6.2)):
            RegularPolygon(p.m4_nut_af / math.sqrt(3.0), side_count=6)
        extrude(amount=4.2, mode=Mode.SUBTRACT)
    return part.part


def build_friction_washers(p: Params) -> tuple[Part, Part]:
    """Part 09: Printable TPU/PETG Friction Washers (Back Ø24xØ4.6 + Front Ø14xØ4.6)."""
    # Back friction washer (sits between Left Clamshell and Spiral Cam)
    with BuildPart() as w_back:
        with BuildSketch(Plane.XY.offset(p.chassis_z0)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(12.0)
                Circle(2.3, mode=Mode.SUBTRACT)
        extrude(amount=p.fric_washer_z)

    # Front internal clutch washer (sits inside Cam Hub counterbore under M4 Belleville)
    z_front = p.chassis_z0 + p.fric_washer_z + p.hub_flange_z
    r_front = min(p.hub_counterbore_d / 2.0, p.hub_flat_across / 2.0 - 1.5) - 0.3
    with BuildPart() as w_front:
        with BuildSketch(Plane.XY.offset(z_front)):
            with Locations([(p.cam_x, p.cam_y)]):
                Circle(r_front)
                Circle(2.3, mode=Mode.SUBTRACT)
        extrude(amount=1.0)

    return w_back.part, w_front.part


def build_m6_to_m4_retrofit_adapters(p: Params) -> Compound:
    """Part 10: Drop-in M6->M4 retrofit adapter kit for already-printed M6 parts!

    Prints flat on Z = 0 in ~5 minutes, zero supports, zero reprint of main parts:
      - Adapter A (left, X=-20): Drops into old 02_clamp_left M6 hex pocket (10.2 mm AF x 4.2 mm)
        + pilots into old Ø6.4 mm bore; captures an M4 hex bolt head/nut (7.2 mm AF) cleanly.
      - Adapter B (center, X=0): Flanged sleeve bushing (Ø6.1 -> Ø4.4 mm) for old 04_spiral_cam_hub.
      - Adapter C (right, X=+20): Flanged spring-seat bushing (Ø6.3 -> Ø4.4 mm, Ø12.5 mm spring seat)
        for old 07_wing_knob so a 7 mm OD spring seats squarely and centers on the M4 bolt.
    """
    # Adapter A: M6-hex-to-M4-hex capture insert for old 02_clamp_left
    # Printed with flat back face on bed (M4 hex pocket faces UP -> zero supports!)
    with BuildPart() as ad_a:
        # Outer hex matching old 10.2 mm M6 hex pocket (9.9 mm AF = 0.15 mm/side drop-in fit)
        with BuildSketch(Plane.XY):
            RegularPolygon(9.9 / math.sqrt(3.0), side_count=6)
        extrude(amount=4.1)
        # Pilot boss entering old Ø6.4 mm through-hole (Ø6.1 mm OD, 1.7 mm extra -> total 5.8 mm)
        # Note: print pilot face DOWN? No, flip so pilot points UP on top of hex!
        with BuildSketch(Plane.XY.offset(4.1)):
            Circle(3.05)
        extrude(amount=1.7)
        # Through-bore for M4 bolt (Ø4.4 mm)
        with BuildSketch(Plane.XY.offset(-1.0)):
            Circle(2.2)
        extrude(amount=8.0, mode=Mode.SUBTRACT)
        # Inner M4 hex pocket recessed 3.4 mm from bottom face (Z = 0..3.4 mm -> bridges cleanly over Ø4.4!)
        with BuildSketch(Plane.XY):
            RegularPolygon(p.m4_nut_af / math.sqrt(3.0), side_count=6)
        extrude(amount=3.4, mode=Mode.SUBTRACT)
    # Flip Adapter A upside-down? If printed with Z=0 on bed, the 3.4 mm hex pocket is on bed
    # with only a 1.4 mm horizontal bridge around Ø4.4 -> super clean, zero supports!
    part_a = ad_a.part.translate((-20.0, 0.0, 0.0))
    part_a.label = "10a_clamp_left_m6_to_m4_hex_insert"

    # Adapter B: Flanged sleeve bushing for old 04_spiral_cam_hub (Ø6.4 mm x 4.0 mm flange)
    with BuildPart() as ad_b:
        with BuildSketch(Plane.XY):
            Circle(5.75)  # Ø11.5 mm centering flange (1.0 mm thick, sits inside hub bore)
        extrude(amount=1.0)
        with BuildSketch(Plane.XY.offset(1.0)):
            Circle(3.05)  # Ø6.1 mm sleeve into old Ø6.4 mm bore (3.8 mm tall)
        extrude(amount=3.8)
        with BuildSketch(Plane.XY.offset(-1.0)):
            Circle(2.2)   # Ø4.4 mm M4 bore
        extrude(amount=7.0, mode=Mode.SUBTRACT)
    part_b = ad_b.part
    part_b.label = "10b_cam_hub_m6_to_m4_bushing"

    # Adapter C: Flanged spring-seat bushing for old 07_wing_knob (Ø6.6 mm x 4.0 mm end wall)
    with BuildPart() as ad_c:
        with BuildSketch(Plane.XY):
            Circle(6.25)  # Ø12.5 mm flat spring seat (1.0 mm thick, sits inside knob against spring)
        extrude(amount=1.0)
        with BuildSketch(Plane.XY.offset(1.0)):
            Circle(3.15)  # Ø6.3 mm sleeve into old Ø6.6 mm bore (3.8 mm tall)
        extrude(amount=3.8)
        with BuildSketch(Plane.XY.offset(-1.0)):
            Circle(2.25)  # Ø4.5 mm smooth sliding bore on M4 bolt
        extrude(amount=7.0, mode=Mode.SUBTRACT)
    part_c = ad_c.part.translate((20.0, 0.0, 0.0))
    part_c.label = "10c_wing_knob_m6_to_m4_spring_bushing"

    return Compound(label="10_m6_to_m4_retrofit_adapters", children=[part_a, part_b, part_c])


def build_m5_to_m4_hex_adapters(p: Params) -> Compound:
    """Part 11: Pair (2x) of M5->M4 hex + bore adapters for already-printed M5 clamp parts.

    Drops into BOTH old 01_clamp_right (8.2 mm AF x 5.0 mm M5 nut trap, Ø5.4 bore)
    and old 08_clamp_thumbknob (8.1 mm AF x 4.0 mm M5 bolt-head pocket, Ø5.5 bore):
      - Outer hex : 7.98 mm AF x 3.9 mm tall (snug fit in 8.1-8.2 mm M5 hex pockets)
      - Inner hex : 7.08 mm AF x 3.2 mm deep (0.45 mm wall in pure compression; enable
                    Arachne / 'Detect thin walls' in slicer for a crisp 0.4 mm perimeter!)
      - Floor     : 0.7 mm solid web tying hex walls to pilot barrel
      - Pilot     : Ø5.15 mm OD x Ø4.4 mm ID x 4.5 mm sleeve centering M4 bolt in Ø5.4 bore
    Prints hex-cup down on Z = 0, zero supports (~3 min print).
    """
    pieces = []
    for idx, x_off in enumerate((-8.0, 8.0)):
        with BuildPart() as ad:
            # Outer M5 hex body (7.98 mm AF x 3.9 mm tall)
            with BuildSketch(Plane.XY):
                RegularPolygon(7.98 / math.sqrt(3.0), side_count=6)
            extrude(amount=3.9)
            # Integral pilot sleeve centering M4 bolt inside old Ø5.4-5.5 mm M5 bore
            with BuildSketch(Plane.XY.offset(3.9)):
                Circle(5.15 / 2.0)
            extrude(amount=4.5)
            # M4 through-bore (Ø4.4 mm)
            with BuildSketch(Plane.XY.offset(-1.0)):
                Circle(2.2)
            extrude(amount=11.0, mode=Mode.SUBTRACT)
            # Inner M4 hex pocket (7.08 mm AF x 3.2 mm deep from Z=0; leaves 0.7 mm solid floor)
            with BuildSketch(Plane.XY):
                RegularPolygon(7.08 / math.sqrt(3.0), side_count=6)
            extrude(amount=3.2, mode=Mode.SUBTRACT)
        piece = ad.part.translate((x_off, 0.0, 0.0))
        piece.label = f"11_m5_to_m4_hex_adapter_{idx + 1}"
        pieces.append(piece)
    return Compound(label="11_m5_to_m4_hex_adapters", children=pieces)


# =============================================================================
# Orientation helpers for Print-Bed STL Export (Zero Supports!)
# =============================================================================

def orient_for_print(name: str, part: Part) -> Part:
    """Rotate & place each part flat on Z = 0 in its optimal zero-support print orientation."""
    p = part
    if name == "01_clamp_right":
        # Outer flat face is at z_min -> already facing down!
        pass
    elif name == "02_clamp_left":
        # Outer flat face is at z_max -> flip 180 deg around X so flat mounting face is on bed
        p = p.rotate(Axis.X, 180)
    elif name == "03_chassis_plate":
        # Front solid web is at z_max -> flip 180 deg around X so pockets print face-UP!
        p = p.rotate(Axis.X, 180)
    elif name == "04_spiral_cam_hub":
        # Cam flat back is at z_min, Double-D hub points UP (+Z) -> already optimal!
        pass
    elif name == "05_guided_plunger":
        # Rotate -90 deg around X so Y-flat face lies on print bed -> filament wraps L-bend!
        p = p.rotate(Axis.X, 90)
    elif name == "06_locking_bezel":
        # Front ring face is at z_max -> flip 180 deg around X so clearance pocket prints UP!
        p = p.rotate(Axis.X, 180)
    elif name == "07_wing_knob":
        # Front flat wing face is at z_max -> flip 180 deg around X so barrel prints UP!
        p = p.rotate(Axis.X, 180)
    elif name == "08_clamp_thumbknob":
        pass
    elif name.startswith("09_friction_washer"):
        pass

    bb = p.bounding_box()
    cx = 0.5 * (bb.min.X + bb.max.X)
    cy = 0.5 * (bb.min.Y + bb.max.Y)
    p = p.translate((-cx, -cy, -bb.min.Z))
    return p


# =============================================================================
# Main Builder & Exporter
# =============================================================================

def build_all(p: Params = DEFAULT_PARAMS) -> dict[str, Part]:
    """Construct all assembly parts in their exact assembled world coordinates."""
    w_back, w_front = build_friction_washers(p)
    parts = {
        "00_ref_dcs374b_handle": build_ref_handle(p),
        "01_clamp_right": build_clamp_right(p),
        "02_clamp_left": build_clamp_left(p),
        "03_chassis_plate": build_chassis_plate(p),
        "03b_chassis_plate_text": build_chassis_plate_text(p),
        "04_spiral_cam_hub": build_spiral_cam_hub(p),
        "05_guided_plunger": build_guided_plunger(p),
        "06_locking_bezel": build_locking_bezel(p),
        "07_wing_knob": build_wing_knob(p),
        "08_clamp_thumbknob": build_clamp_thumbknob(p).translate(
            (p.clamp_bolt_x, p.clamp_bolt_y, p.clamp_left_outer_z + 1.0)
        ),
        "09a_friction_washer_back": w_back,
        "09b_friction_washer_front": w_front,
    }
    return parts


def export_all(parts: dict[str, Part], p: Params = DEFAULT_PARAMS, out_dir: Path = Path("output")) -> None:
    step_dir = out_dir / "step"
    stl_dir = out_dir / "stl"
    dxf_dir = out_dir / "dxf"
    for d in (step_dir, stl_dir, dxf_dir):
        d.mkdir(parents=True, exist_ok=True)

    colors = {
        "00_ref_dcs374b_handle": Color(0.95, 0.78, 0.05, 0.45),  # DeWalt Yellow (translucent)
        "01_clamp_right": Color(0.22, 0.24, 0.27),
        "02_clamp_left": Color(0.28, 0.30, 0.34),
        "03_chassis_plate": Color(0.28, 0.30, 0.34),             # Dark Gray / 6061 Aluminum
        "03b_chassis_plate_text": Color(0.98, 0.82, 0.08),       # High-Vis Yellow/White Inlay!
        "04_spiral_cam_hub": Color(0.18, 0.52, 0.82),            # Delrin Blue
        "05_guided_plunger": Color(0.94, 0.94, 0.92),            # White Delrin
        "06_locking_bezel": Color(0.68, 0.72, 0.76),             # 6061 Aluminum
        "07_wing_knob": Color(0.86, 0.16, 0.14),                 # Safety Red
        "08_clamp_thumbknob": Color(0.86, 0.16, 0.14),           # Safety Red
        "09a_friction_washer_back": Color(0.35, 0.25, 0.15),     # Cork/TPU
        "09b_friction_washer_front": Color(0.35, 0.25, 0.15),
    }

    labeled_mech = []
    labeled_all = []

    for name, part in parts.items():
        part.label = name
        part.color = colors.get(name, Color(0.6, 0.6, 0.6))
        labeled_all.append(part)
        if not name.startswith("00_"):
            labeled_mech.append(part)

        # Export individual STEP (assembled coordinates)
        export_step(part, str(step_dir / f"{name}.step"))

        # Export print-bed-oriented STL (skip reference handle & handle 03b locked to 03's frame!)
        if not name.startswith("00_") and name != "03b_chassis_plate_text":
            printable = orient_for_print(name, part)
            export_stl(printable, str(stl_dir / f"{name}.stl"), tolerance=0.02, angular_tolerance=0.1)

    # Export 03_chassis_plate + 03b_chassis_plate_text in IDENTICAL print-bed coordinates
    # (both as matching STL pair AND as a single ready-to-slice multicolor 3MF!)
    ch_rot = parts["03_chassis_plate"].rotate(Axis.X, 180)
    txt_rot = parts["03b_chassis_plate_text"].rotate(Axis.X, 180)
    bb_ch = ch_rot.bounding_box()
    shift_ch = (-0.5 * (bb_ch.min.X + bb_ch.max.X), -0.5 * (bb_ch.min.Y + bb_ch.max.Y), -bb_ch.min.Z)
    ch_bed = ch_rot.translate(shift_ch)
    txt_bed = txt_rot.translate(shift_ch)
    ch_bed.label = "03_chassis_plate_body"
    ch_bed.color = Color(0.28, 0.30, 0.34)
    txt_bed.label = "03b_chassis_plate_text_inlay"
    txt_bed.color = Color(0.98, 0.82, 0.08)
    export_stl(txt_bed, str(stl_dir / "03b_chassis_plate_text.stl"), tolerance=0.02, angular_tolerance=0.1)

    mesher = Mesher()
    mesher.add_shape(ch_bed, linear_deflection=0.02, angular_deflection=0.1)
    mesher.add_shape(txt_bed, linear_deflection=0.02, angular_deflection=0.1)
    mesher.write(str(stl_dir / "03_chassis_plate_multicolor.3mf"))

    # Export multi-body STEP assemblies
    asm_mech = Compound(label="DCS374B_Trigger_Actuator_Assembly", children=labeled_mech)
    export_step(asm_mech, str(step_dir / "assembly_actuator_only.step"))

    asm_full = Compound(label="DCS374B_Trigger_Actuator_With_Handle", children=labeled_all)
    export_step(asm_full, str(step_dir / "assembly_with_ref_handle.step"))

    # Export 2D DXF slices (flattened to XY plane Z=0 for direct 2.5D CNC CAM import)
    pl_plunger_xz = Plane(origin=(0.0, 0.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    dxf_targets = {
        "03_chassis_plate_pocket": section(parts["03_chassis_plate"], section_by=Plane.XY.offset(p.chassis_z0 + 2.0)).translate((0, 0, -(p.chassis_z0 + 2.0))),
        "03_chassis_plate_front": section(parts["03_chassis_plate"], section_by=Plane.XY.offset(p.chassis_z1 - 1.0)).translate((0, 0, -(p.chassis_z1 - 1.0))),
        "04_spiral_cam_profile": section(parts["04_spiral_cam_hub"], section_by=Plane.XY.offset(p.chassis_z0 + 3.5)).translate((0, 0, -(p.chassis_z0 + 3.5))),
        "05_guided_plunger_xz": section(parts["05_guided_plunger"], section_by=pl_plunger_xz).rotate(Axis.X, 90),
        "06_locking_bezel_pocket": section(parts["06_locking_bezel"], section_by=Plane.XY.offset(p.bezel_z0 + 2.0)).translate((0, 0, -(p.bezel_z0 + 2.0))),
        "06_locking_bezel_ring": section(parts["06_locking_bezel"], section_by=Plane.XY.offset(p.bezel_ring_z0 + 1.5)).translate((0, 0, -(p.bezel_ring_z0 + 1.5))),
    }
    for dname, sec in dxf_targets.items():
        dxf = ExportDXF()
        dxf.add_shape(sec)
        dxf.write(str(dxf_dir / f"{dname}.dxf"))

    # Export drop-in M6->M4 retrofit adapter kit (for already-printed M6 parts!)
    adapters = build_m6_to_m4_retrofit_adapters(p)
    adapters.color = Color(0.95, 0.55, 0.10)
    export_step(adapters, str(step_dir / "10_m6_to_m4_retrofit_adapters.step"))
    export_stl(adapters, str(stl_dir / "10_m6_to_m4_retrofit_adapters.stl"), tolerance=0.02, angular_tolerance=0.1)

    # Export pair (2x) of M5->M4 hex + bore adapters (for already-printed M5 right clamp & thumbknob!)
    adapters_m5 = build_m5_to_m4_hex_adapters(p)
    adapters_m5.color = Color(0.95, 0.55, 0.10)
    export_step(adapters_m5, str(step_dir / "11_m5_to_m4_hex_adapters.step"))
    export_stl(adapters_m5, str(stl_dir / "11_m5_to_m4_hex_adapters.stl"), tolerance=0.02, angular_tolerance=0.1)

    print(f"Exported {len(parts) + 2} STEPs, {len(labeled_mech) + 2} STLs, {len(dxf_targets)} DXFs to {out_dir}/")


if __name__ == "__main__":
    all_parts = build_all(DEFAULT_PARAMS)
    export_all(all_parts, DEFAULT_PARAMS)
