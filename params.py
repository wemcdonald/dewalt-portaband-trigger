"""Parametric dimensions for the DEWALT DCS374B Rotary Trigger Actuator.

Coordinate System (Right-Handed):
  +X : Rearward (trigger depression direction, from front guard toward rear grip)
  +Y : Upward (along handle, from battery base toward lock-off button / saw body)
  +Z : Leftward (outward toward operator standing on the LEFT side of the handle)

Datum:
  X = 0 : Front face of relaxed trigger
  Y = 0 : Vertical center of trigger
  Z = 0 : Handle left-right midplane

All units are millimeters (mm) and degrees.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Params:
    # =========================================================================
    # 1. DEWALT DCS374B Handle Dimensions (matched to real 3D scan + calipers!)
    #    Adjust these numbers anytime and re-run build_cad.py.
    # =========================================================================
    grip_width_z: float = 39.6        # Max flared upper rubber shoulder width from scan (34.5 mm lower -> 39.6 mm upper)
    grip_depth_x: float = 59.0        # Spans trigger housing front (14.5) to curved palm spine max (73.5)
    grip_front_x: float = 14.5        # X position of front face of rear grip housing (trigger protrusion)
    grip_corner_r: float = 10.0       # Fallback corner fillet radius (if scan_profiles.json absent)
    grip_liner_gap: float = 0.8       # Extra Z wall offset above widest scanned shoulder

    trigger_width_z: float = 16.0     # Trigger left-to-right width from scan (Z = -8..+8)
    trigger_height_y: float = 31.0    # Trigger vertical height from scan (Y = -15.5..+15.5)
    trigger_stroke_x: float = 9.0     # Measured trigger depression travel (relaxed -> full)

    window_front_bar_x: float = -35.0 # Inner (rear) face of D-handle front guard bar (~35 mm gap)
    window_bottom_y: float = -58.0    # Bottom inner edge of D-handle window
    lockoff_clear_y: float = 16.5     # Top of clamshell (2.7 mm clear below lock-off button at Y=19.2)

    # =========================================================================
    # 2. Clamshell Clamp Geometry (3D-printed, scan-contoured, quick-detach)
    # =========================================================================
    clamp_wall_z: float = 6.0         # Side wall thickness outside widest grip point (each side)
    clamp_rear_wall_x: float = 6.0    # Wall behind rear palm spine bulge (X_max = 73.5 -> 79.5)
    clamp_y_min: float = -48.0        # Bottom of clamshell (30 mm full 360° wrap on ribbed grip!)
    clamp_y_max: float = 16.5         # Top of clamshell (flush with chassis tail, clear below lock-off)
    hinge_pin_d: float = 4.5          # Smooth clearance bore for M4×60 hex hinge bolt (ASA-friendly)
    hinge_knuckle_r: float = 5.5      # Outer radius of hinge knuckles
    clamp_bolt_x: float = 6.5         # Front lower-window quick-detach M4 thumbscrew X (11.5 mm in front of ribbed grip)
    clamp_bolt_y: float = -36.5       # Front lower-window quick-detach M4 thumbscrew Y
    clamp_bolt_d: float = 4.6         # Smooth clearance hole for M4×60 clamping bolt (ASA-friendly)

    # =========================================================================
    # 3. Side-Mounted Mechanism Pod (Left side, Z >= clamp_outer_z)
    #    All parts in this section are pure 2.5D CNC-upgradeable!
    # =========================================================================
    cam_x: float = -30.5              # Spiral cam center X (gives 2.9 mm OFF gap to flat trigger face at X=-1.1)
    cam_y: float = 0.0                # Spiral cam shaft center Y
    cam_bolt_r: float = 29.8          # Radius of 4x M4 Bezel+Chassis+Clamp through-bolts
    chassis_cam_r: float = 30.5       # Outer radius of circular cam housing
    chassis_tail_x: float = 40.0      # Rear end of Chassis Plate in X
    chassis_rear_bolt_x: float = 34.0 # X of 2x rear M4 Chassis->Clamp bolts
    chassis_rear_bolt_y: float = 11.5 # ±Y of 2x rear M4 Chassis->Clamp bolts (clear below lock-off)

    # Spiral Cam kinematics (0°..180° CW looking at knob face)
    cam_r_min: float = 13.0           # Base radius at OFF (0°..deadband)
    cam_stroke: float = 12.5          # Total linear rise (2.9 mm OFF gap + 9.0 mm trigger + 0.6 mm reserve)
    cam_deadband_deg: float = 25.0    # Dwell angle while clearing Push-to-Turn lock notch
    cam_max_deg: float = 180.0        # Total CW rotation from OFF to MAX

    # Z-Stack thicknesses (from left clamshell outer face outward in +Z)
    chassis_thickness: float = 12.0   # Total Chassis Plate thickness (8 mm pocket + 4 mm web)
    chassis_pocket_depth: float = 8.0 # Depth of cam & plunger cavity (milled from back face)
    bezel_gap_z: float = 4.0          # Clearance gap behind locking ring for pushed-in lug
    bezel_ring_z: float = 3.5         # Locking ring wall thickness

    # Plunger geometry (extruded in Y so filament wraps L-bend; 1-setup 2.5D CNC)
    plunger_height_y: float = 14.0    # Slider height in Y (Y = -7..+7; top 3 mm captured behind Clamp Left!)
    plunger_arm_height_y: float = 11.0  # Inward trigger arm height (Y = -7..+4, flat on print bed!)
    plunger_clear: float = 0.20       # Running clearance per side in guide channel
    plunger_thickness_z: float = 7.5  # Slider block thickness inside 8.0 mm pocket (0.25 mm/side)
    plunger_slider_len_x: float = 30.0  # Fits existing 03_chassis_plate (+25 mm at MAX) & always captured!
    plunger_arm_x_offset: float = 1.5 # Arm starts 1.5 mm behind slider nose (front also captured!)
    plunger_arm_x_width: float = 9.9  # Trigger arm X width (5.5 mm Nyloc slot + 2.2 mm solid walls; fits M4×10 pan head)
    plunger_arm_z_end: float = -6.0   # Inward reach of trigger arm (straddles trigger Z=0)
    plunger_nose_r: float = 6.0       # Crowned follower radius touching cam
    bumper_screw_d: float = 4.6       # Smooth M4 clearance bore through arm into captive M4 Nyloc nut
    bumper_protrusion: float = 3.1    # Nominal M4×10 pan-head height protruding toward trigger

    # Coaxial Fixed-Bolt Clutch & Drive Hub (100% M4 hardware; fits 7–13 mm OD springs!)
    center_bolt_d: float = 4.6        # Smooth clearance hole for fixed M4×45 hex bolt (ASA-friendly)
    hub_journal_d: float = 22.0       # Bearing journal diameter through chassis front web
    hub_journal_clear: float = 0.25   # Radial running clearance in chassis bore
    hub_flat_across: float = 18.6     # Double-D across-flats for sliding knob drive
    hub_counterbore_d: float = 15.2   # Internal clutch pocket (fits M4 nyloc + 7 mm socket + 7–13 mm OD spring!)
    hub_flange_z: float = 4.0         # Internal flange thickness under Belleville washer
    hub_sleeve_len_z: float = 13.0    # Double-D drive sleeve extension past chassis front face
    fric_washer_z: float = 1.0        # Back friction washer thickness (Z=clamp_outer..cam_back)

    # Push-to-Turn Lock & Wing Knob (Balanced 3-Point Tripod: 0°, 100°, 220° CW -> ZERO tilt!)
    knob_barrel_od: float = 25.4      # Fits inside bezel bore (26.2 mm)
    bezel_bore_d: float = 26.2        # Inner bore of locking ring
    lock_lug_w: float = 4.6           # Width of primary 0° locking/stop lug (12 o'clock)
    lock_lug_r_outer: float = 18.6    # Outer radius of primary 0° lug (hits 0°/180° hard stops!)
    balance_lug_w: float = 4.0        # Width of 2x balance lugs at 100° & 220° CW (zero tilt!)
    balance_lug_r_outer: float = 16.0 # Outer radius of balance lugs (glides in 360° inner track)
    lock_lug_z: float = 3.0           # Axial thickness of all 3 lugs
    lock_notch_w: float = 5.2         # Width of 0° lock notch in bezel (0.3 mm/side)
    balance_notch_w: float = 4.6      # Width of 100° & 220° balance notches in bezel (0.3 mm/side)
    balance_pocket_r_outer: float = 16.8  # Outer radius of 360° inner clearance track for balance lugs
    lock_pocket_r_outer: float = 19.6 # Outer radius of 0°..180° outer clearance track for primary lug
    knob_dd_clear_r: float = 0.18     # Tighter Double-D radial sliding clearance (reduces knob play)
    knob_push_travel: float = 4.0     # Axial push-in travel to unlock
    knob_od: float = 44.0             # Main cylindrical grip diameter
    knob_wing_len: float = 30.0       # Pointer wing reach from center (12 o'clock = OFF)
    knob_wing_w: float = 11.0         # Pointer wing thickness

    # Fastener clearances & nut/head traps (100% M4, tuned for ASA/PETG!)
    mount_bolt_d: float = 4.6         # Smooth sliding clearance for M4 screws (prevents binding in ASA)
    m4_nut_af: float = 7.2            # M4 hex nut / hex bolt head trap across flats (press-fit)
    plunger_nyloc_af: float = 7.5     # Easy-slide M4 Nyloc across-flats slot in plunger (fits 6.92 mm nut w/o cracking!)
    plunger_nyloc_thick: float = 5.5  # Easy-slide M4 Nyloc thickness slot in plunger (fits 4.9 mm nut cleanly!)

    # Derived Z coordinates (computed properties)
    @property
    def grip_half_z(self) -> float:
        return self.grip_width_z / 2.0

    @property
    def clamp_left_outer_z(self) -> float:
        return self.grip_half_z + self.grip_liner_gap + self.clamp_wall_z

    @property
    def clamp_right_outer_z(self) -> float:
        return -(self.grip_half_z + self.grip_liner_gap + self.clamp_wall_z)

    @property
    def chassis_z0(self) -> float:
        return self.clamp_left_outer_z

    @property
    def chassis_web_z0(self) -> float:
        return self.chassis_z0 + self.chassis_pocket_depth

    @property
    def chassis_z1(self) -> float:
        return self.chassis_z0 + self.chassis_thickness

    @property
    def bezel_z0(self) -> float:
        return self.chassis_z1

    @property
    def bezel_ring_z0(self) -> float:
        return self.bezel_z0 + self.bezel_gap_z

    @property
    def bezel_z1(self) -> float:
        return self.bezel_ring_z0 + self.bezel_ring_z

    @property
    def cam_r_max(self) -> float:
        return self.cam_r_min + self.cam_stroke

    @property
    def grip_rear_x(self) -> float:
        return self.grip_front_x + self.grip_depth_x

    @property
    def hinge_x(self) -> float:
        """Auto-derived rear hinge pin center X, always clear of clamshell rear wall."""
        return self.grip_rear_x + self.clamp_rear_wall_x + self.hinge_knuckle_r + 0.3


DEFAULT_PARAMS = Params()
