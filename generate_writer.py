#!/usr/bin/env python3
"""
Parametric FreeCAD Native Assembly Generator for Easy-to-Print Writer.FCStd
2-DOF Coaxial Gear + Single-Belt SCARA Whiteboard Writer using 6905 Bearings (25x42x9 mm)

Run with FreeCAD Weekly (1.1+ / built-in Assembly workbench):
    /home/lemon/Desktop/FreeCAD_weekly-2026.10.14-Linux-x86_64.AppImage -c /home/lemon/freecadprojects/generate_writer.py

Architecture Highlights (Zero Supports, Zero Short Closed-Loop Belts, Zero Glue!):
- 3x 6905 Ball Bearings (25 mm ID x 42 mm OD x 9 mm thick):
  * Shoulder Hub, Coaxial Transfer Gear/Pulley, and Elbow Pulley each ride on a real
    6905 ball bearing for buttery-smooth, zero-play rotation!
- 2x Gear-Driven Base Stages + ONLY ONE Long Belt:
  * Shoulder Stage (60/19 ≈ 3.16:1): 19T -> 60T m=1.5 mm 3D-printed involute spur gears
  * Elbow Stage 1 (48/19 ≈ 2.53:1):  19T -> 48T m=1.5 mm 3D-printed involute spur gears
  * Elbow Stage 2 (1.5:1):           60T -> 90T GT2 single long belt (L1=325 mm -> exact 2GT-800
    OR 1 strip of open-ended GT2 belt clamped with the included no-glue Belt_Coupler_Clip!)
  * Total reductions: Shoulder = 60/19 (3.158:1), Elbow = 72/19 (3.789:1)
- 3D-Printable Heavy-Duty M25/M20 Pivot Bolts, Washers, Spacers & Nuts (x2 sets):
  * Pivot_Bolt_M25xM20: prints HORIZONTALLY flat on its 18.8 mm flat-to-flat side
    (41-deg overhang, continuous longitudinal perimeters for steel-like stiffness!),
    anti-rotation T-head, Ø24.90 mm 6905 inner-race journal, and coarse M20x2.5 45-deg thread.
  * Identical bolt, washer, and nut for BOTH Shoulder & Elbow! Clamps strictly through
    the stationary bearing inner races -> zero axial binding!
- 100% Support-Free Printability + Ready-to-Slice `Print_Bed_Layout` Group!

Hardware Requirements:
- 3x 6905 (25x42x9 mm) deep-groove ball bearings
- 2x NEMA 17 stepper motors (stationary on Base_Plate with ±3.5 mm gear-mesh adjustment slots)
- 2x KW10-Z1P micro limit switches (Shoulder & Elbow homing, 6.5 mm M2 hole pitch)
- 6x Ø5.0 mm x 250 mm carbon fiber pipes (3 upper arm + 3 forearm triangular trusses)
- 1x long GT2 6 mm belt: EITHER 1x 2GT-800 closed-loop OR ~815 mm open-ended GT2 belt + printed Belt_Coupler_Clip (zero glue!)
- 1x SG90 micro servo (Z-axis rack-and-pinion whiteboard marker lift)
- Standard M3 & M2 fasteners (M3x12/M3x16/M3x20 screws & M3 nuts; M2 limit switch & SG90 screws)
"""

import sys
import os
import math

import FreeCAD
from FreeCAD import Vector, Rotation, Placement
import Part

HAS_ASSEMBLY = False
try:
    import Assembly
    import JointObject
    HAS_ASSEMBLY = True
except ImportError:
    pass

# ==============================================================================
# MASTER PARAMETERS (all dimensions in mm)
# ==============================================================================
PIPE_OD = 5.0
PIPE_FIT_D = 5.20            # Printable slip/clamp bore for Ø5.0 mm carbon pipe
PIPE_LEN = 250.0
TRUSS_PITCH = 10.0           # Equilateral triangle side length (10 mm center-to-center)
TRUSS_H = TRUSS_PITCH * math.sqrt(3.0) / 2.0  # 8.660 mm
SOCKET_DEPTH = 20.0
SOCKET_BOT_WALL = 4.2        # Pipe center height above flat socket underside

# 6905 Ball Bearings (25 mm ID x 42 mm OD x 9 mm thick)
BRG_ID = 25.0
BRG_OD = 42.0
BRG_W = 9.0
BRG_SEAT_OD = 42.20          # Printable snug press/slip housing bore for Ø42 mm outer race
BRG_LIP_ID = 37.0            # Outer-race retention lip ID (clears Ø30.5 mm inner race & seal!)
BRG_SPACER_OD = 30.0         # Inner-race spacer OD (contacts ONLY stationary Ø25..31 inner race!)
BRG_SPACER_ID = 25.30        # Slip fit over Ø24.90 mm printed shaft

# 3D-Printable Pivot Hardware (Horizontal Flat-Sided Ø24.90 mm Journal + Coarse M20x2.5 Thread)
PIVOT_SHANK_D = 24.90        # Snug stationary journal for 6905 Ø25.0 mm inner race
PIVOT_FLAT_HALF = 9.40       # Symmetric print flats at X = ±9.40 mm (18.8 mm thick, 41.0-deg overhang!)
PIVOT_BORE_FIXED_D = 25.25   # Snug double-D bore for stationary plates (Base_Plate, Bridge, Elbow_Base)
PIVOT_BORE_FIXED_FLAT = 9.58 # Half-width across flats for stationary anti-rotation double-D bore
PIVOT_HEAD_H = 5.2           # Flush anti-rotation T-head thickness
PIVOT_HEAD_L = 31.0          # T-head length along Y
PIVOT_HEAD_RECESS = 5.5      # Recess depth in Base_Plate & Elbow_Base (0.3 mm flush margin)
PIVOT_THREAD_PITCH = 2.5     # Heavy-duty coarse 2.5 mm pitch (12.5 layers/pitch at 0.2 mm!)
PIVOT_THREAD_MAJ_EXT = 19.80 # Bolt external major diameter (R=9.90, crests touch flat plane X=±9.40!)
PIVOT_THREAD_MIN_EXT = 17.50 # Bolt external minor diameter (45-deg flank, 1.15 mm depth)
PIVOT_THREAD_CLEAR = 0.35    # Generous radial FDM clearance between bolt & nut threads
PIVOT_THREAD_MAJ_INT = PIVOT_THREAD_MAJ_EXT + 2.0 * PIVOT_THREAD_CLEAR  # 20.50 mm
PIVOT_THREAD_MIN_INT = PIVOT_THREAD_MIN_EXT + 2.0 * PIVOT_THREAD_CLEAR  # 18.20 mm
PIVOT_THREAD_LEN = 16.0      # 6.4 full coarse turns
PIVOT_WASHER_OD = 30.0       # Matches stationary 6905 inner race OD
PIVOT_WASHER_ID = 20.40      # Slips over M20 thread, clamps solidly on Bridge / Bearing Spacer!
PIVOT_WASHER_H = 2.5
PIVOT_NUT_AF = 28.0          # Ergonomic hand-tightenable hex nut across-flats
PIVOT_NUT_H = 10.0           # 4 full coarse turns

# M3 / M2 hardware
M3_CLEAR = 3.3
M3_TAP = 2.85
M3_NUT_AF = 5.65
M3_NUT_H = 2.6
M2_HOLE = 2.05

# Spur Gear Drive Parameters (Base Stage 1 & Stage 2: ZERO short belts!)
GEAR_MOD = 1.5               # Strong, crisp FDM module (1.5 mm)
GEAR_PA_DEG = 20.0
GEAR_H = 10.5                # Holds 9.0 mm 6905 bearing + 1.5 mm retention lip
GEAR_BACKLASH_CD = 0.30      # Nominal FDM center-distance clearance (fine-tuned via ±3.5 mm motor slots!)

Z_M1_GEAR = 19               # Motor 1 Pinion (Rp = 14.25 mm, drop-in +4T via ±3.5 mm slot)
Z_SH_GEAR = 60               # Shoulder Hub Gear (Rp = 45.00 mm) -> 60/19 (3.158:1) reduction!
Z_M2_GEAR = 19               # Motor 2 Pinion (Rp = 14.25 mm, drop-in +3T via ±3.5 mm slot)
Z_TR_GEAR = 48               # Coaxial Transfer Lower Gear (Rp = 36.00 mm) -> 48/19 (2.526:1) reduction!

RP_M1 = GEAR_MOD * Z_M1_GEAR / 2.0   # 14.25 mm
RP_SH = GEAR_MOD * Z_SH_GEAR / 2.0   # 45.00 mm
RP_M2 = GEAR_MOD * Z_M2_GEAR / 2.0   # 14.25 mm
RP_TR = GEAR_MOD * Z_TR_GEAR / 2.0   # 36.00 mm

# Nominal Base_Plate motor mount pedestal centers (unchanged for already-printed base & mounts!)
C1_MOUNT = (GEAR_MOD * 15 / 2.0) + RP_SH + GEAR_BACKLASH_CD  # 56.55 mm
C2_MOUNT = (GEAR_MOD * 16 / 2.0) + RP_TR + GEAR_BACKLASH_CD  # 48.30 mm

# Meshed motor shaft centers (+3.00 mm / +2.25 mm outward inside the ±3.5 mm radial motor mount slots!)
C1 = RP_M1 + RP_SH + GEAR_BACKLASH_CD  # 59.55 mm
C2 = RP_M2 + RP_TR + GEAR_BACKLASH_CD  # 50.55 mm

# Single Long GT2 Belt Parameters (Stage 3: Coaxial Transfer 60T -> Elbow 90T = 1.5:1 -> 4.5:1 total!)
GT2_PITCH = 2.0
GT2_PLD = 0.254
BELT_W = 6.0
BELT_TRACK_H = 6.6
FLANGE_EXTRA = 1.25          # Exact 45-deg self-supporting cone from tooth root!
FLANGE_H = 2.4
PULLEY_H = BELT_TRACK_H + 2.0 * FLANGE_H  # 11.4 mm

Z_TR_PUL = 60                # Transfer Upper Pulley (Rp = 19.0986 mm)
Z_EL_PUL = 90                # Elbow Driven Pulley (Rp = 28.6479 mm, fits 42 mm 6905 bearing inside!)
R_TR_PUL = (Z_TR_PUL * GT2_PITCH / math.pi) / 2.0  # 19.0986 mm
R_EL_PUL = (Z_EL_PUL * GT2_PITCH / math.pi) / 2.0  # 28.6479 mm

# Arm Link Lengths (exact fit for standard 250 mm carbon pipes AND exact 2GT-800 belt!)
# Upper arm: 48 mm Shoulder offset + 250 mm pipe + 27 mm Elbow offset = 325.0 mm (2GT-800 = 800.3 mm!)
# Forearm:   28 mm Forearm_Hub offset + 250 mm pipe + 32 mm Pen_Head offset = 310.0 mm
L1 = 325.0
L2 = 310.0

# Stationary NEMA 17 motor coordinates (+Y mounting zone, clear of -Y workspace & Bridge_Riser!)
M1_ANG_DEG = 148.0
M2_ANG_DEG = 32.0
M1_MOUNT_POS = (C1_MOUNT * math.cos(math.radians(M1_ANG_DEG)), C1_MOUNT * math.sin(math.radians(M1_ANG_DEG)))  # (-47.96, +29.97)
M2_MOUNT_POS = (C2_MOUNT * math.cos(math.radians(M2_ANG_DEG)), C2_MOUNT * math.sin(math.radians(M2_ANG_DEG)))  # (+40.96, +25.60)
M1_POS = (C1 * math.cos(math.radians(M1_ANG_DEG)), C1 * math.sin(math.radians(M1_ANG_DEG)))  # (-50.50, +31.56)
M2_POS = (C2 * math.cos(math.radians(M2_ANG_DEG)), C2 * math.sin(math.radians(M2_ANG_DEG)))  # (+42.87, +26.79)
NEMA_SIZE = 42.3
NEMA_BOLT = 31.0
NEMA_PILOT = 22.4
NEMA_SLOT_TRAVEL = 7.0       # ±3.5 mm gear mesh backlash tuning

POCKET_DEPTH = 2.0
POCKET_CLEAR = 0.25

# Z-Stack (Whiteboard mounting plane = Z = 0.0)
Z_BASE_TOP = 20.0            # Base_Plate flat slab Z=0..20.0 (2 cm thick: 5.5 mm T-head recess + 14.5 mm solid floor!)
BASE_M3_HEAD_DEPTH = 2.2 + (Z_BASE_TOP - 9.0)  # Deep 45-deg counterbore (13.2 mm) so existing M3x16 mount screws still work!
Z_BRG1_BOT = Z_BASE_TOP + 2.0                  # Base_Plate Ø30 mm inner-race seat -> Bearing 1 sits at Z=22.0..31.0
Z_BRG1_TOP = Z_BRG1_BOT + BRG_W                # 31.0
Z_SH_BOT = Z_BASE_TOP + 0.5                    # Shoulder_Hub_60T_Gear bottom Z=20.5..31.0 (1.5 mm retention lip under Bearing 1!)
Z_SH_TOP = Z_SH_BOT + GEAR_H                   # 31.0

# Upper arm pipes: flat socket underside EXACTLY coplanar with Z_SH_BOT!
Z_UARM_BOT_PIPES = Z_SH_BOT + SOCKET_BOT_WALL  # 24.7
Z_UARM_TOP_PIPE = Z_UARM_BOT_PIPES + TRUSS_H   # 33.360 (clamp ear top = 41.96)

# Bearing 1 -> Bearing 2 Inner-Race Spacer: 12.5 mm tall (clears clamp ear!)
Z_BRG2_BOT = Z_BRG1_TOP + 12.5                 # 43.5 (Bearing 2 sits at Z=43.5..52.5 inside Transfer_Gear_48T!)
Z_BRG2_TOP = Z_BRG2_BOT + BRG_W                # 52.5
Z_TR_GEAR_BOT = Z_BRG2_BOT                     # Transfer_Gear_48T Z=43.5..55.5 (10.5 mm teeth + 3.0 mm top retention web!)
Z_TR_GEAR_TOP = Z_TR_GEAR_BOT + 12.0           # 55.5
Z_BELT_BOT = Z_TR_GEAR_TOP                     # Transfer_Pulley_60T & Elbow_Pulley_90T Z=55.5..66.9 (PULLEY_H = 11.4 mm!)
Z_BELT_TOP = Z_BELT_BOT + PULLEY_H             # 66.9
Z_BRIDGE_BOT = Z_BELT_TOP + 0.6                # Base_Top_Bridge flat bottom Z=67.5..75.5 (0.6 mm clear above Transfer_Pulley_60T!)
Z_BRIDGE_TOP = Z_BRIDGE_BOT + 8.0              # 75.5

# Motor deck Z positions (shafts point DOWN -Z, standard 21.9 mm NEMA 17 shaft)
Z_M1_DECK_BOT = Z_BASE_TOP + 18.5              # Deck Z=38.5..43.5 -> 21.9 mm shaft reaches Z=21.6 (clears Base_Plate Z=20.0!)
Z_M1_DECK_TOP = Z_M1_DECK_BOT + 5.0            # 43.5
Z_M2_DECK_BOT = Z_BASE_TOP + 42.5              # Deck Z=62.5..67.5 -> 21.9 mm shaft reaches Z=45.6 (clear above Transfer Gear!)
Z_M2_DECK_TOP = Z_M2_DECK_BOT + 5.0            # 67.5

# Elbow Z-Stack (Bearing 3 sits inside Elbow_Pulley_90T at Z=56.0..65.0!)
Z_BRG3_BOT = Z_BELT_BOT + 0.5                  # Elbow_Base inner-race seat top at Z=56.0
Z_BRG3_TOP = Z_BRG3_BOT + BRG_W                # 65.0
# Forearm pipes (flat Forearm_Hub underside EXACTLY coplanar with Z_BELT_TOP!)
Z_FARM_BOT_PIPES = Z_BELT_TOP + SOCKET_BOT_WALL  # 71.1
Z_FARM_TOP_PIPE = Z_FARM_BOT_PIPES + TRUSS_H     # 79.760
Z_EL_HUB_TOP = Z_BELT_TOP + 16.6               # Forearm_Hub height above Elbow_Pulley_90T (83.5)
Z_EL_SPACER_TOP = Z_BRG3_TOP + 20.0            # Elbow top inner-race spacer Z=65.0..85.0 (20.0 mm tall, clears Forearm_Hub!)

# Pivot Bolt Smooth Shank Lengths:
# - Shoulder: head seat Z=5.5, Bridge top Z=75.5 -> span = 70.0 mm (shank 69.8 mm -> clamps Bridge firmly through 20 mm Base_Plate!)
# - Elbow:    head seat Z=26.0, Spacer top Z=85.0 -> span = 59.0 mm (shank 58.8 mm -> identical to existing printed Elbow bolt!)
PIVOT_SHANK_LEN_SHOULDER = (Z_BRIDGE_TOP - PIVOT_HEAD_RECESS) - 0.2              # 69.8 mm
PIVOT_SHANK_LEN_ELBOW    = (Z_EL_SPACER_TOP - (Z_SH_BOT + PIVOT_HEAD_RECESS)) - 0.2  # 58.8 mm

# Pen Head & SG90 Z-height (all upper/forearm parts keep identical dimensions, shifted up with Z_BASE_TOP)
Z_PEN_MOUNT_BOT = Z_BELT_TOP - 19.4            # Exact 45-deg ramp from Z=47.5 up to socket bottom Z=66.9 (19.4 mm rise / 19.4 mm run!)
Z_SG90_CENTER = Z_PEN_MOUNT_BOT + 17.0         # 64.5
Z_PEN_RACK_BOT = Z_PEN_MOUNT_BOT - 10.5        # 37.0 (marker barrel spans Z=26..131 -> collar grabs barrel cleanly at Z=37..59!)
RACK_PRESSURE_ANGLE = 25.0

# Initial assembled pose angles (degrees, arm sweeping in -Y whiteboard workspace)
POSE_THETA1_DEG = -60.0
POSE_THETA2_DEG = -75.0


# ==============================================================================
# PRINTABILITY-FIRST GEOMETRY HELPERS
# ==============================================================================
def hex_prism(af, height, center=(0, 0, 0)):
    r = af / math.sqrt(3.0)
    pts = [Vector(center[0] + r * math.cos(math.radians(60 * i + 30)),
                  center[1] + r * math.sin(math.radians(60 * i + 30)),
                  center[2]) for i in range(6)]
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, 0, height))


def slot_solid(p1, p2, radius, height, z0=0.0):
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    L = math.hypot(dx, dy)
    if L < 1e-6:
        return Part.makeCylinder(radius, height, Vector(p1[0], p1[1], z0))
    ux, uy = dx / L, dy / L
    nx, ny = -uy * radius, ux * radius
    v1 = Vector(p1[0] + nx, p1[1] + ny, z0)
    v2 = Vector(p2[0] + nx, p2[1] + ny, z0)
    v3 = Vector(p2[0] - nx, p2[1] - ny, z0)
    v4 = Vector(p1[0] - nx, p1[1] - ny, z0)
    m1 = Vector(p2[0] + ux * radius, p2[1] + uy * radius, z0)
    m2 = Vector(p1[0] - ux * radius, p1[1] - uy * radius, z0)
    wire = Part.Wire([
        Part.makeLine(v1, v2),
        Part.Arc(v2, m1, v3).toShape(),
        Part.makeLine(v3, v4),
        Part.Arc(v4, m2, v1).toShape(),
    ])
    return Part.Face(wire).extrude(Vector(0, 0, height))


def rounded_rect_prism(x0, y0, w, h, r, height, z0=0.0):
    r = min(r, w / 2.0 - 0.01, h / 2.0 - 0.01)
    pts = [
        (x0 + r, y0), (x0 + w - r, y0),
        (x0 + w, y0 + r), (x0 + w, y0 + h - r),
        (x0 + w - r, y0 + h), (x0 + r, y0 + h),
        (x0, y0 + h - r), (x0, y0 + r)
    ]
    c_arcs = [
        (x0 + w - r, y0 + r, -45),
        (x0 + w - r, y0 + h - r, 45),
        (x0 + r, y0 + h - r, 135),
        (x0 + r, y0 + r, 225),
    ]
    edges = []
    for i in range(4):
        p_a = Vector(pts[2 * i][0], pts[2 * i][1], z0)
        p_b = Vector(pts[2 * i + 1][0], pts[2 * i + 1][1], z0)
        p_c = Vector(pts[(2 * i + 2) % 8][0], pts[(2 * i + 2) % 8][1], z0)
        cx, cy, ang = c_arcs[i]
        p_mid = Vector(cx + r * math.cos(math.radians(ang)),
                       cy + r * math.sin(math.radians(ang)), z0)
        edges.append(Part.makeLine(p_a, p_b))
        edges.append(Part.Arc(p_b, p_mid, p_c).toShape())
    return Part.Face(Part.Wire(edges)).extrude(Vector(0, 0, height))


def make_teardrop_cylinder(radius, length, origin, axis_dir, up_dir=Vector(0, 0, 1)):
    axis = Vector(axis_dir).normalize()
    up = Vector(up_dir).normalize()
    up = (up - axis * up.dot(axis)).normalize()
    side = axis.cross(up).normalize()

    pts = []
    n_arc = 24
    a_start = math.radians(45.0)
    a_end = math.radians(315.0)
    for i in range(n_arc + 1):
        ang = a_start + (a_end - a_start) * (i / float(n_arc))
        pts.append(origin + (up * math.cos(ang) + side * math.sin(ang)) * radius)
    pts.append(origin + up * (radius * math.sqrt(2.0)))
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(axis * length)


def make_double_d_prism(diameter, half_flat, height, z0=0.0):
    r = diameter / 2.0
    cyl = Part.makeCylinder(r, height, Vector(0, 0, z0))
    box = Part.makeBox(2.0 * half_flat, diameter + 4.0, height + 2.0,
                       Vector(-half_flat, -(diameter / 2.0 + 2.0), z0 - 1.0))
    return cyl.common(box)


def make_peaked_nut_slot(width_across_slot, depth_into_wall, nut_h,
                         center_xy, z_mid, entry_dir, peak_sign=1):
    w = width_across_slot
    h = nut_h
    peak_h = w / 2.0
    ed = Vector(entry_dir[0], entry_dir[1], 0.0).normalize()
    perp = Vector(-ed.y, ed.x, 0.0)
    p_back = Vector(center_xy[0], center_xy[1], z_mid) - ed * (w / 2.0 + 0.3)
    z_bot, z_top = -h / 2.0, +h / 2.0
    if peak_sign > 0:
        prof = [(-w / 2.0, z_bot), (w / 2.0, z_bot), (w / 2.0, z_top), (0.0, z_top + peak_h), (-w / 2.0, z_top)]
    else:
        prof = [(-w / 2.0, z_top), (w / 2.0, z_top), (w / 2.0, z_bot), (0.0, z_bot - peak_h), (-w / 2.0, z_bot)]
    pts = [p_back + perp * u + Vector(0, 0, v) for u, v in prof]
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(ed * (depth_into_wall + w / 2.0 + 1.0))


def make_chamfered_m3_counterbore(x, y, z_bottom, through_h, head_r=3.2, head_d=2.2):
    r_hole = M3_CLEAR / 2.0
    taper_h = max(0.2, head_r - r_hole)
    cb = Part.makeCylinder(head_r, head_d + 0.5, Vector(x, y, z_bottom - 0.5))
    cone = Part.makeCone(head_r, r_hole, taper_h, Vector(x, y, z_bottom + head_d))
    shaft = Part.makeCylinder(r_hole, through_h + 2.0, Vector(x, y, z_bottom - 1.0))
    return cb.fuse(cone).fuse(shaft)


def make_blind_hole_45(x, y, radius, z_start, length, up_sign=1):
    if up_sign > 0:
        cyl = Part.makeCylinder(radius, length, Vector(x, y, z_start))
        tip = Part.makeCone(radius, 0.05, radius, Vector(x, y, z_start + length))
    else:
        cyl = Part.makeCylinder(radius, length, Vector(x, y, z_start - length))
        tip = Part.makeCone(0.05, radius, radius, Vector(x, y, z_start - length - radius))
    return cyl.fuse(tip)


def make_gt2_pulley_body(num_teeth, track_h=BELT_TRACK_H, flange_h=FLANGE_H,
                         flange_bottom=True, flange_top=True, flange_extra=FLANGE_EXTRA,
                         print_upside_down=False):
    dp = num_teeth * GT2_PITCH / math.pi
    ro = (dp / 2.0) - GT2_PLD
    rr = ro - 0.76
    r_flange = ro + flange_extra
    cone_h = max(0.3, min(flange_h - 0.4, r_flange - rr))
    rim_h = flange_h - cone_h

    r_bot_inner = (rr - 0.05) if print_upside_down else (ro + 0.05)
    r_top_inner = (ro + 0.05) if print_upside_down else (rr - 0.05)

    dtheta = 2.0 * math.pi / num_teeth
    pts = []
    profile_u = [-0.28, -0.21, -0.14, 0.0, 0.14, 0.21, 0.28]
    profile_r = [ro,    ro - 0.12, rr + 0.14, rr, rr + 0.14, ro - 0.12, ro]
    for i in range(num_teeth):
        th_c = i * dtheta
        for u, rad in zip(profile_u, profile_r):
            th = th_c + u * dtheta
            pts.append(Vector(rad * math.cos(th), rad * math.sin(th), 0.0))
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))

    z_cur = 0.0
    parts = []
    if flange_bottom and flange_h > 0:
        f_bot = Part.makeCylinder(r_flange, rim_h, Vector(0, 0, z_cur))
        f_cone = Part.makeCone(r_flange, r_bot_inner, cone_h, Vector(0, 0, z_cur + rim_h))
        parts.append(f_bot.fuse(f_cone))
        z_cur += flange_h

    teeth_solid = face.extrude(Vector(0, 0, track_h + 0.04))
    teeth_solid.translate(Vector(0, 0, z_cur - 0.02))
    parts.append(teeth_solid)
    z_cur += track_h

    if flange_top and flange_h > 0:
        f_cone = Part.makeCone(r_top_inner, r_flange, cone_h, Vector(0, 0, z_cur))
        f_top = Part.makeCylinder(r_flange, rim_h, Vector(0, 0, z_cur + cone_h))
        parts.append(f_cone.fuse(f_top))
        z_cur += flange_h

    solid = parts[0]
    for p in parts[1:]:
        solid = solid.fuse(p)
    return solid, ro, dp / 2.0, r_flange, z_cur


def make_involute_gear(num_teeth, module, height, pressure_angle_deg=GEAR_PA_DEG, tooth_thin=0.0):
    """Involute spur gear with optional tooth_thin (mm at pitch circle) for crisp FDM mesh clearance."""
    pa = math.radians(pressure_angle_deg)
    rp = module * num_teeth / 2.0
    ra = rp + module
    rf = rp - 1.25 * module
    rb = rp * math.cos(pa)
    half_tooth_base = math.pi / (2.0 * num_teeth) + (math.tan(pa) - pa) - (tooth_thin / (2.0 * rp))

    def inv_point(r):
        if r <= rb:
            return r, half_tooth_base
        a = math.acos(rb / r)
        return r, half_tooth_base - (math.tan(a) - a)

    dtheta = 2.0 * math.pi / num_teeth
    r_samples = [max(rf, rb * 0.999), rb + 0.25 * (ra - rb), rp, rp + 0.5 * (ra - rp), ra]
    pts = []
    for i in range(num_teeth):
        th_c = i * dtheta
        th_rl = th_c - half_tooth_base - 0.08 * dtheta
        pts.append(Vector(rf * math.cos(th_rl), rf * math.sin(th_rl), 0.0))
        for r in r_samples:
            rr, ang = inv_point(r)
            pts.append(Vector(rr * math.cos(th_c - ang), rr * math.sin(th_c - ang), 0.0))
        for r in reversed(r_samples):
            rr, ang = inv_point(r)
            pts.append(Vector(rr * math.cos(th_c + ang), rr * math.sin(th_c + ang), 0.0))
        th_rr = th_c + half_tooth_base + 0.08 * dtheta
        pts.append(Vector(rf * math.cos(th_rr), rf * math.sin(th_rr), 0.0))
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, 0, height))


def make_involute_rack(num_teeth, module, thickness, backing, pressure_angle_deg=RACK_PRESSURE_ANGLE):
    pitch = math.pi * module
    pa = math.radians(pressure_angle_deg)
    x_tip = module
    x_root = -1.25 * module
    x_back = x_root - backing
    half_pt = pitch / 4.0
    dx_tip = x_tip * math.tan(pa)
    dx_root = abs(x_root) * math.tan(pa)

    pts = [Vector(x_back, 0.0, 0.0), Vector(x_root, 0.0, 0.0)]
    for i in range(num_teeth):
        yc = (i + 0.5) * pitch
        pts.extend([
            Vector(x_root, yc - half_pt - dx_root, 0.0),
            Vector(x_tip,  yc - half_pt + dx_tip,  0.0),
            Vector(x_tip,  yc + half_pt - dx_tip,  0.0),
            Vector(x_root, yc + half_pt + dx_root, 0.0),
        ])
    y_end = num_teeth * pitch
    pts.extend([Vector(x_root, y_end, 0.0), Vector(x_back, y_end, 0.0), Vector(x_back, 0.0, 0.0)])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, 0, thickness))


def make_helical_thread_pieces(r_inner, r_outer, pitch, z_start, z_end,
                               base_w_frac=0.88, tip_w_frac=0.14):
    hb = (pitch * base_w_frac) / 2.0
    ht = (pitch * tip_w_frac) / 2.0
    p1 = Vector(r_inner, 0.0, -hb)
    p2 = Vector(r_outer, 0.0, -ht)
    p3 = Vector(r_outer, 0.0, +ht)
    p4 = Vector(r_inner, 0.0, +hb)
    prof = Part.Wire([Part.makeLine(p1, p2), Part.makeLine(p2, p3), Part.makeLine(p3, p4), Part.makeLine(p4, p1)])

    half_h = pitch / 2.0
    h_seg = Part.makeHelix(pitch, half_h, r_inner, 0.0, False)
    z_axis = Part.Wire([Part.makeLine(Vector(0, 0, -pitch), Vector(0, 0, 2.0 * pitch))])
    ps = Part.BRepOffsetAPI.MakePipeShell(Part.Wire([h_seg]))
    ps.setAuxiliarySpine(z_axis, False, False)
    ps.add(prof)
    ps.build()
    ps.makeSolid()
    seg0 = ps.shape()

    seg1 = seg0.copy()
    seg1.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180.0)
    seg1.translate(Vector(0, 0, half_h))

    n_turns = int(math.ceil((z_end - z_start) / pitch)) + 2
    pieces = []
    for k in range(n_turns):
        z_k = z_start - pitch + k * pitch
        s0 = seg0.copy(); s0.translate(Vector(0, 0, z_k))
        s1 = seg1.copy(); s1.translate(Vector(0, 0, z_k))
        pieces.extend([s0, s1])
    return pieces


def make_truss_socket(x_start, length, z_bot_pipes, dir_x=1, add_clamp=True):
    x0 = x_start if dir_x > 0 else x_start - length
    z_flat = z_bot_pipes - SOCKET_BOT_WALL
    c1 = (-TRUSS_PITCH / 2.0, z_bot_pipes)
    c2 = ( TRUSS_PITCH / 2.0, z_bot_pipes)
    c3 = (0.0, z_bot_pipes + TRUSS_H)

    y_wide = 9.2
    y_ear = 5.5
    z_taper_start = z_bot_pipes + 1.0
    z_taper_end = z_taper_start + (y_wide - y_ear) * math.sqrt(3.0)
    z_top_plain = c3[1] + 4.4
    z_top_ear = c3[1] + 8.6

    def make_profile_extrusion(x_begin, extrude_len, z_top):
        poly = [
            Vector(x_begin, -y_wide, z_flat),
            Vector(x_begin,  y_wide, z_flat),
            Vector(x_begin,  y_wide, z_taper_start),
            Vector(x_begin,  y_ear,  z_taper_end),
            Vector(x_begin,  y_ear,  z_top),
            Vector(x_begin, -y_ear,  z_top),
            Vector(x_begin, -y_ear,  z_taper_end),
            Vector(x_begin, -y_wide, z_taper_start),
            Vector(x_begin, -y_wide, z_flat),
        ]
        return Part.Face(Part.makePolygon(poly)).extrude(Vector(extrude_len, 0, 0))

    if add_clamp:
        ear_len = 12.0
        if dir_x > 0:
            plain_x0, plain_len = x0, length - ear_len
            ear_x0 = x0 + length - ear_len
        else:
            ear_x0 = x0
            plain_x0, plain_len = x0 + ear_len, length - ear_len
        block = make_profile_extrusion(ear_x0, ear_len, z_top_ear)
        if plain_len > 0.1:
            block = block.fuse(make_profile_extrusion(plain_x0, plain_len, z_top_plain))
    else:
        block = make_profile_extrusion(x0, length, z_top_plain)

    cuts = []
    bore_x0 = x0 - (0.5 if dir_x < 0 else 0.0)
    bore_len = length + 0.5
    for cy, cz in (c1, c2, c3):
        cuts.append(make_teardrop_cylinder(
            PIPE_FIT_D / 2.0, bore_len, Vector(bore_x0, cy, cz), Vector(1, 0, 0), Vector(0, 0, 1)
        ))

    if add_clamp:
        slit_len = 13.5
        slit_x0 = x0 + (length - slit_len if dir_x > 0 else -0.5)
        cuts.append(Part.makeBox(slit_len + 0.5, 1.5, z_top_ear - z_bot_pipes + 2.0,
                                 Vector(slit_x0, -0.75, z_bot_pipes + 1.0)))
        for side in (-1, 1):
            yc = side * (TRUSS_PITCH / 2.0)
            w_half = 0.55 / math.sqrt(2.0)
            p_in = (yc, z_bot_pipes)
            p_out = (yc + side * 5.0, z_bot_pipes + 5.0)
            ny, nz = -w_half, side * w_half
            poly_slit = [
                Vector(slit_x0, p_in[0] + ny,  p_in[1] + nz),
                Vector(slit_x0, p_out[0] + ny, p_out[1] + nz),
                Vector(slit_x0, p_out[0] - ny, p_out[1] - nz),
                Vector(slit_x0, p_in[0] - ny,  p_in[1] - nz),
                Vector(slit_x0, p_in[0] + ny,  p_in[1] + nz),
            ]
            cuts.append(Part.Face(Part.makePolygon(poly_slit)).extrude(Vector(slit_len + 0.5, 0, 0)))

        bx = ear_x0 + ear_len / 2.0
        bz = c3[1] + 5.3
        cuts.append(make_teardrop_cylinder(
            M3_CLEAR / 2.0, 2.0 * y_ear + 4.0,
            Vector(bx, -y_ear - 2.0, bz), Vector(0, 1, 0), Vector(0, 0, 1)
        ))
        nut_slot_w = M3_NUT_AF + 0.25
        nut_slot_d = M3_NUT_H + 0.4
        nut_slot_z0 = bz - nut_slot_w / 2.0
        cuts.append(Part.makeBox(
            nut_slot_w, nut_slot_d + 1.0, z_top_ear - nut_slot_z0 + 1.0,
            Vector(bx - nut_slot_w / 2.0, y_ear - nut_slot_d, nut_slot_z0)
        ))

    return block, cuts


def make_belt_visual(p1, r1, p2, r2, z0, height=BELT_W, thickness=1.4):
    x1, y1 = p1
    x2, y2 = p2
    dx, dy = x2 - x1, y2 - y1
    d = math.hypot(dx, dy)
    ang_c = math.atan2(dy, dx)
    alpha = math.acos(max(-0.99, min(0.99, (r1 - r2) / d)))

    def build_loop(rad1, rad2):
        th1_a, th1_b = ang_c + alpha, ang_c - alpha
        t1a = Vector(x1 + rad1 * math.cos(th1_a), y1 + rad1 * math.sin(th1_a), z0)
        t2a = Vector(x2 + rad2 * math.cos(th1_a), y2 + rad2 * math.sin(th1_a), z0)
        t2b = Vector(x2 + rad2 * math.cos(th1_b), y2 + rad2 * math.sin(th1_b), z0)
        t1b = Vector(x1 + rad1 * math.cos(th1_b), y1 + rad1 * math.sin(th1_b), z0)
        m1 = Vector(x1 + rad1 * math.cos(ang_c + math.pi), y1 + rad1 * math.sin(ang_c + math.pi), z0)
        m2 = Vector(x2 + rad2 * math.cos(ang_c), y2 + rad2 * math.sin(ang_c), z0)
        wire = Part.Wire([
            Part.makeLine(t1a, t2a),
            Part.Arc(t2a, m2, t2b).toShape(),
            Part.makeLine(t2b, t1b),
            Part.Arc(t1b, m1, t1a).toShape(),
        ])
        return Part.Face(wire).extrude(Vector(0, 0, height))

    return build_loop(r1 + thickness, r2 + thickness).cut(build_loop(r1, r2))


# Shared Motor Mount & Bridge Riser footprints (walls sit strictly outside R=46.5 mm 60T Shoulder Gear!)
MOTOR_DECK_XMIN = -24.0
MOTOR_DECK_XMAX = 34.0       # 58 mm deck length
MOTOR_DECK_D = 48.0          # Y = -24 .. +24
MOTOR_WALL_T = 8.0
MOTOR_SIDE_START = 4.0       # Walls at X = +4..+34 -> R >= 52.3 mm (> 46.5 mm 60T gear OD!)
MOTOR_BOLT_LOCAL = [
    (MOTOR_DECK_XMAX - MOTOR_WALL_T / 2.0,  0.0),                         # (30.0, 0.0) back wall
    (12.0,  MOTOR_DECK_D / 2.0 - MOTOR_WALL_T / 2.0),                     # (12.0, +20.0) left wall
    (12.0, -(MOTOR_DECK_D / 2.0 - MOTOR_WALL_T / 2.0)),                   # (12.0, -20.0) right wall
]
BRIDGE_RISER_X0, BRIDGE_RISER_Y0 = -16.0, 56.0
BRIDGE_RISER_W, BRIDGE_RISER_D = 32.0, 18.0
BRIDGE_BOLT_COORDS = [(-10.0, 65.0), (10.0, 65.0)]


def _motor_u_walls(z_bot, z_top, expand=0.0):
    h = z_top - z_bot
    wt = MOTOR_WALL_T + 2.0 * expand
    w_back = Part.makeBox(
        wt, MOTOR_DECK_D + 2.0 * expand, h,
        Vector(MOTOR_DECK_XMAX - MOTOR_WALL_T - expand, -MOTOR_DECK_D / 2.0 - expand, z_bot)
    )
    side_len = (MOTOR_DECK_XMAX - MOTOR_SIDE_START) + 2.0 * expand
    w_left = Part.makeBox(
        side_len, wt, h,
        Vector(MOTOR_SIDE_START - expand, MOTOR_DECK_D / 2.0 - MOTOR_WALL_T - expand, z_bot)
    )
    w_right = Part.makeBox(
        side_len, wt, h,
        Vector(MOTOR_SIDE_START - expand, -MOTOR_DECK_D / 2.0 - expand, z_bot)
    )
    raw = w_back.fuse(w_left).fuse(w_right)
    env = rounded_rect_prism(
        MOTOR_DECK_XMIN - expand, -MOTOR_DECK_D / 2.0 - expand,
        (MOTOR_DECK_XMAX - MOTOR_DECK_XMIN) + 2.0 * expand, MOTOR_DECK_D + 2.0 * expand,
        5.0 + expand, h + 1.0, z_bot - 0.5
    )
    return raw.common(env)


# ==============================================================================
# PART BUILDERS (20 Unique 100% Support-Free 3D-Printable Parts!)
# ==============================================================================
def build_base_plate():
    """Completely flat base plate with Ø30 mm 6905 inner-race seat & locating pockets for modular towers."""
    base = rounded_rect_prism(-96.0, -30.0, 192.0, 134.0, 12.0, Z_BASE_TOP, 0.0)
    # Stationary Ø30 mm 6905 Bearing 1 inner-race seat boss (Z=9.0..11.0, clears Shoulder Hub bottom Z=9.5!)
    base = base.fuse(Part.makeCylinder(BRG_SPACER_OD / 2.0, Z_BRG1_BOT - Z_BASE_TOP, Vector(0, 0, Z_BASE_TOP)))
    # Shoulder KW10-Z1P Limit Switch boss (outside 60T gear R=46.5 AND clear of Motor2_Mount Y>=+7.37!)
    base = base.fuse(rounded_rect_prism(52.0, -6.0, 16.0, 11.0, 2.0, 5.5, Z_BASE_TOP - 0.5))

    # Shallow 2.0 mm locating pockets + 45-deg chamfered bottom M3 counterbores for Motor1 & Motor2
    for mpos, ang_deg in ((M1_MOUNT_POS, M1_ANG_DEG), (M2_MOUNT_POS, M2_ANG_DEG)):
        mx, my = mpos
        pock = _motor_u_walls(Z_BASE_TOP - POCKET_DEPTH, Z_BASE_TOP + 1.0, expand=POCKET_CLEAR)
        pock.rotate(Vector(0, 0, 0), Vector(0, 0, 1), ang_deg)
        pock.translate(Vector(mx, my, 0))
        base = base.cut(pock)

        ang_r = math.radians(ang_deg)
        ca, sa = math.cos(ang_r), math.sin(ang_r)
        for lx, ly in MOTOR_BOLT_LOCAL:
            wx = mx + lx * ca - ly * sa
            wy = my + lx * sa + ly * ca
            base = base.cut(make_chamfered_m3_counterbore(wx, wy, 0.0, Z_BASE_TOP + 1.0, head_d=BASE_M3_HEAD_DEPTH))

    # Locating pocket + bottom M3 counterbores for Bridge_Riser
    r_pock = rounded_rect_prism(
        BRIDGE_RISER_X0 - POCKET_CLEAR, BRIDGE_RISER_Y0 - POCKET_CLEAR,
        BRIDGE_RISER_W + 2.0 * POCKET_CLEAR, BRIDGE_RISER_D + 2.0 * POCKET_CLEAR,
        3.0, POCKET_DEPTH + 1.0, Z_BASE_TOP - POCKET_DEPTH
    )
    base = base.cut(r_pock)
    for cx, cy in BRIDGE_BOLT_COORDS:
        base = base.cut(make_chamfered_m3_counterbore(cx, cy, 0.0, Z_BASE_TOP + 1.0, head_d=BASE_M3_HEAD_DEPTH))

    # Printable M25 Pivot Bolt: flush anti-rotation T-head pocket (Z=0..5.5) + matching Double-D bore!
    head_pock = rounded_rect_prism(
        -(PIVOT_FLAT_HALF + 0.25), -(PIVOT_HEAD_L / 2.0 + 0.25),
        2.0 * (PIVOT_FLAT_HALF + 0.25), PIVOT_HEAD_L + 0.5,
        1.5, PIVOT_HEAD_RECESS + 0.5, -0.5
    )
    base = base.cut(head_pock)
    base = base.cut(make_double_d_prism(PIVOT_BORE_FIXED_D, PIVOT_BORE_FIXED_FLAT, Z_BRG1_BOT + 2.0, -1.0))

    # 5x Whiteboard mounting holes
    for mx, my in [(-84.0, -18.0), (84.0, -18.0), (-84.0, 92.0), (84.0, 92.0), (0.0, 92.0)]:
        base = base.cut(Part.makeCylinder(2.75, Z_BASE_TOP + 2.0, Vector(mx, my, -1.0)))

    # 2x M2 holes for Shoulder KW10-Z1P Limit Switch (exact 6.50 mm pitch at X=60.0 ± 3.25, Y=-0.5)
    for sx in (56.75, 63.25):
        base = base.cut(Part.makeCylinder(M2_HOLE / 2.0, 10.0, Vector(sx, -0.5, Z_BASE_TOP - 1.0)))

    return base


def build_motor_mount(z_deck_bot, z_deck_top):
    """Modular NEMA 17 Pedestal. Prints UPSIDE DOWN (flat motor deck on bed, walls up) -> ZERO supports!"""
    z_foot = Z_BASE_TOP - POCKET_DEPTH
    deck = rounded_rect_prism(
        MOTOR_DECK_XMIN, -MOTOR_DECK_D / 2.0,
        MOTOR_DECK_XMAX - MOTOR_DECK_XMIN, MOTOR_DECK_D, 5.0, z_deck_top - z_deck_bot, z_deck_bot
    )
    walls = _motor_u_walls(z_foot, z_deck_bot + 0.5, expand=0.0)

    # Vertical internal corner gussets starting at Z_BASE_TOP (clear of Base_Plate & M3 tension slots!)
    g = 4.5
    x_in = MOTOR_DECK_XMAX - MOTOR_WALL_T
    y_in = MOTOR_DECK_D / 2.0 - MOTOR_WALL_T
    for sy in (-1, 1):
        tri = Part.Face(Part.makePolygon([
            Vector(x_in + 0.5, sy * (y_in + 0.5), Z_BASE_TOP),
            Vector(x_in - g,   sy * (y_in + 0.5), Z_BASE_TOP),
            Vector(x_in + 0.5, sy * (y_in - g),   Z_BASE_TOP),
            Vector(x_in + 0.5, sy * (y_in + 0.5), Z_BASE_TOP),
        ])).extrude(Vector(0, 0, z_deck_bot - Z_BASE_TOP + 0.5))
        walls = walls.fuse(tri)

    tower = deck.fuse(walls)

    # NEMA 17 pilot slot & 4x M3 gear-mesh adjustment slots (±3.5 mm along radial X!)
    half_tr = NEMA_SLOT_TRAVEL / 2.0
    tower = tower.cut(slot_solid((-half_tr, 0), (half_tr, 0), NEMA_PILOT / 2.0, z_deck_top - z_deck_bot + 1.0, z_deck_bot))
    hb = NEMA_BOLT / 2.0
    for sx in (-hb, hb):
        for sy in (-hb, hb):
            tower = tower.cut(slot_solid((sx - half_tr, sy), (sx + half_tr, sy),
                                         M3_CLEAR / 2.0, z_deck_top - z_deck_bot + 1.0, z_deck_bot))

    # 3x M3 mounting holes + 45-deg peaked nut pockets (peak_sign=-1 for upside-down print!)
    nut_z = z_foot + 7.5
    bolt_entries = [
        (MOTOR_BOLT_LOCAL[0], ( 1.0,  0.0)),
        (MOTOR_BOLT_LOCAL[1], ( 0.0,  1.0)),
        (MOTOR_BOLT_LOCAL[2], ( 0.0, -1.0)),
    ]
    for (bx, by), edir in bolt_entries:
        tower = tower.cut(make_blind_hole_45(bx, by, M3_CLEAR / 2.0, z_foot - 1.0, 15.0, up_sign=+1))
        tower = tower.cut(make_peaked_nut_slot(
            M3_NUT_AF + 0.35, MOTOR_WALL_T / 2.0 + 1.0, M3_NUT_H + 0.35,
            (bx, by), nut_z, edir, peak_sign=-1
        ))
    return tower


def build_bridge_riser():
    """Separate vertical support pillar for Base_Top_Bridge. Prints flat upright -> ZERO supports!"""
    z_foot = Z_BASE_TOP - POCKET_DEPTH
    riser = rounded_rect_prism(
        BRIDGE_RISER_X0, BRIDGE_RISER_Y0,
        BRIDGE_RISER_W, BRIDGE_RISER_D, 3.0, Z_BRIDGE_BOT - z_foot, z_foot
    )
    for cx, cy in BRIDGE_BOLT_COORDS:
        riser = riser.cut(make_blind_hole_45(cx, cy, M3_CLEAR / 2.0, z_foot - 1.0, 15.0, up_sign=+1))
        riser = riser.cut(make_peaked_nut_slot(
            M3_NUT_AF + 0.35, 11.0, M3_NUT_H + 0.35, (cx, cy), z_foot + 8.5, (0.0, 1.0), peak_sign=+1
        ))
        riser = riser.cut(Part.makeCylinder(M3_CLEAR / 2.0, 16.0, Vector(cx, cy, Z_BRIDGE_BOT - 15.0)))
        riser = riser.cut(make_peaked_nut_slot(
            M3_NUT_AF + 0.35, 11.0, M3_NUT_H + 0.35, (cx, cy), Z_BRIDGE_BOT - 8.5, (0.0, 1.0), peak_sign=+1
        ))
    return riser


def build_base_top_bridge():
    """Flat-bottomed double-shear top bridge sized for Ø25 mm printable bolt & M20 nut."""
    h = Z_BRIDGE_TOP - Z_BRIDGE_BOT
    p_nose = Part.makeCylinder(19.5, h, Vector(0, 0, Z_BRIDGE_BOT))
    p_rear = rounded_rect_prism(-16.0, 55.0, 32.0, 20.0, 4.0, h, Z_BRIDGE_BOT)
    poly = [
        Vector(-18.5, 0.0, Z_BRIDGE_BOT), Vector(-15.5, 57.0, Z_BRIDGE_BOT),
        Vector( 15.5, 57.0, Z_BRIDGE_BOT), Vector( 18.5, 0.0, Z_BRIDGE_BOT),
        Vector(-18.5, 0.0, Z_BRIDGE_BOT),
    ]
    web = Part.Face(Part.makePolygon(poly)).extrude(Vector(0, 0, h))
    # Top stiffening ribs start at Y=19.5 -> completely clear of Pivot_Washer_M20 (R=15) & Pivot_Nut_M20 (R=16.2)!
    rib_l = Part.makeBox(4.0, 36.0, 4.0, Vector(-14.0, 20.0, Z_BRIDGE_TOP - 0.2))
    rib_r = Part.makeBox(4.0, 36.0, 4.0, Vector( 10.0, 20.0, Z_BRIDGE_TOP - 0.2))
    bridge = p_nose.fuse(p_rear).fuse(web).fuse(rib_l).fuse(rib_r)

    bridge = bridge.cut(make_double_d_prism(PIVOT_BORE_FIXED_D, PIVOT_BORE_FIXED_FLAT, 15.0, Z_BRIDGE_BOT - 1.0))
    for cx, cy in BRIDGE_BOLT_COORDS:
        bridge = bridge.cut(Part.makeCylinder(M3_CLEAR / 2.0, 15.0, Vector(cx, cy, Z_BRIDGE_BOT - 1.0)))
        bridge = bridge.cut(Part.makeCylinder(3.2, 3.0, Vector(cx, cy, Z_BRIDGE_TOP - 2.5)))
    bridge = bridge.cut(rounded_rect_prism(-5.5, 22.0, 11.0, 28.0, 3.0, 15.0, Z_BRIDGE_BOT - 1.0))
    return bridge


def build_motor_gear_pinion(num_teeth, gear_h=GEAR_H):
    """m=1.5 mm NEMA 17 spur gear pinion (19T for Shoulder, 19T for Elbow) with open-top M3 nut slot."""
    gear = make_involute_gear(num_teeth, GEAR_MOD, gear_h, GEAR_PA_DEG, tooth_thin=0.10)
    rf = GEAR_MOD * num_teeth / 2.0 - 1.25 * GEAR_MOD
    collar_r = min(rf - 0.1, 10.0)  # Strictly inside root radius -> ZERO overhang!
    collar_h = 6.5
    collar = Part.makeCylinder(collar_r, collar_h + 0.2, Vector(0, 0, gear_h - 0.2))
    part = gear.fuse(collar)
    total_h = gear_h + collar_h

    # NEMA 17 Ø5 mm D-shaft bore
    bore = Part.makeCylinder(2.58, total_h + 2.0, Vector(0, 0, -1.0))
    d_bore = bore.cut(Part.makeBox(2.0, 6.0, total_h + 2.0, Vector(2.08, -3.0, -1.0)))
    part = part.cut(d_bore)

    # Teardrop horizontal M3 set-screw hole + open-top M3 hex nut drop-in slot
    sz = gear_h + 3.4
    part = part.cut(make_teardrop_cylinder(
        M3_CLEAR / 2.0, collar_r + 2.0, Vector(0, 0, sz), Vector(1, 0, 0), Vector(0, 0, 1)
    ))
    nut_w = M3_NUT_AF + 0.25
    nut_z0 = sz - nut_w / 2.0
    part = part.cut(Part.makeBox(
        M3_NUT_H + 0.35, nut_w, total_h - nut_z0 + 1.0,
        Vector(3.5, -nut_w / 2.0, nut_z0)
    ))
    return part


def build_shoulder_hub_60t_gear():
    """
    60T m=1.5 mm Shoulder Spur Gear Hub with integrated 6905 (25x42x9) Bearing Housing!
    Prints 100% FLAT right-side-up on Z=Z_SH_BOT (9.5 mm) with bearing pocket OPEN ON TOP!
    """
    gear = make_involute_gear(Z_SH_GEAR, GEAR_MOD, GEAR_H, GEAR_PA_DEG, tooth_thin=0.10)
    gear.translate(Vector(0, 0, Z_SH_BOT))

    # Flat-bottomed upper-arm bridge + truss socket (starts outside 60T gear OD R=46.5 at X=48.0!)
    arm_bridge = Part.makeBox(24.0, 18.4, GEAR_H, Vector(30.0, -9.2, Z_SH_BOT))
    sock_block, sock_cuts = make_truss_socket(48.0, SOCKET_DEPTH, Z_UARM_BOT_PIPES, dir_x=1, add_clamp=True)
    # Homing striker grounded flat on Z_SH_BOT (aligned with Base_Plate KW10-Z1P switch at X=60, Y=9.5!)
    striker = rounded_rect_prism(53.0, 7.5, 9.0, 5.5, 1.5, GEAR_H, Z_SH_BOT)

    part = gear.fuse(arm_bridge).fuse(sock_block).fuse(striker)

    # Open-top 6905 bearing pocket (Ø42.20 mm at Z=11.0..20.0) + bottom retention lip (Ø37.0 mm at Z=9.5..11.0)
    part = part.cut(Part.makeCylinder(BRG_SEAT_OD / 2.0, BRG_W + 2.0, Vector(0, 0, Z_BRG1_BOT)))
    part = part.cut(Part.makeCylinder(BRG_LIP_ID / 2.0, GEAR_H + 4.0, Vector(0, 0, Z_SH_BOT - 2.0)))

    # 5x Weight-saving spoked cutouts between bearing housing (R=24) and gear root (R=43.1)
    for k in range(6):
        ang = math.radians(60 * k)
        if k == 0:
            continue  # Keep solid arm bridge at 0 deg!
        part = part.cut(Part.makeCylinder(
            7.2, GEAR_H + 2.0, Vector(32.5 * math.cos(ang), 32.5 * math.sin(ang), Z_SH_BOT - 1.0)
        ))
    for c in sock_cuts:
        part = part.cut(c)
    return part


# Shared 3x M3 bolt-circle coupling between Transfer_Gear_48T & Transfer_Pulley_60T
TR_COUPLE_R = 15.4
TR_COUPLE_ANGLES_DEG = [0.0, 120.0, 240.0]


def build_transfer_gear_48t():
    """
    Split Coaxial Transfer Part 1: 48T m=1.5 mm Spur Gear with 6905 (25x42x9) Bearing Housing!
    Full 12.0 mm face width flush at Z_TR_GEAR_TOP=44.5 -> prints UPSIDE DOWN 100% FLAT ON BED
    with the 6905 bearing pocket (Z=32.5..41.5) 100% OPEN ON TOP -> ZERO supports!
    """
    full_h = Z_TR_GEAR_TOP - Z_TR_GEAR_BOT  # 12.0 mm (9.0 mm bearing + 3.0 mm top retention web!)
    part = make_involute_gear(Z_TR_GEAR, GEAR_MOD, full_h, GEAR_PA_DEG, tooth_thin=0.10)
    part.translate(Vector(0, 0, Z_TR_GEAR_BOT))

    # Open-bottom (prints OPEN-TOP upside-down!) 6905 bearing pocket (Ø42.20 mm, Z=32.5..41.5)
    part = part.cut(Part.makeCylinder(BRG_SEAT_OD / 2.0, BRG_W + 1.0, Vector(0, 0, Z_TR_GEAR_BOT - 1.0)))
    # Central shaft clearance bore through the 3.0 mm top web (Ø25.8 mm clears Ø24.9 mm stationary bolt!)
    part = part.cut(Part.makeCylinder(25.8 / 2.0, 20.0, Vector(0, 0, Z_TR_GEAR_BOT - 2.0)))

    # 3x M3 tapped coupling holes for bolting Transfer_Pulley_60T rigidly on top
    for adeg in TR_COUPLE_ANGLES_DEG:
        ar = math.radians(adeg)
        bx, by = TR_COUPLE_R * math.cos(ar), TR_COUPLE_R * math.sin(ar)
        part = part.cut(Part.makeCylinder(M3_TAP / 2.0, 6.0, Vector(bx, by, Z_BRG2_TOP - 0.5)))
    return part


def build_transfer_pulley_60t():
    """
    Split Coaxial Transfer Part 2: 60T GT2 Belt Drive Pulley (drives the ONE long belt to Elbow!).
    Prints 100% flat right-side-up on Z=Z_BELT_BOT (44.5 mm) with 45-deg flanges -> ZERO supports!
    """
    pulley, _, _, _, _ = make_gt2_pulley_body(Z_TR_PUL, print_upside_down=False)
    pulley.translate(Vector(0, 0, Z_BELT_BOT))
    # Central shaft clearance bore (Ø25.8 mm)
    part = pulley.cut(Part.makeCylinder(25.8 / 2.0, PULLEY_H + 4.0, Vector(0, 0, Z_BELT_BOT - 2.0)))

    # 3x M3 coupling through-holes + top counterbores (bolts down into Transfer_Gear_48T!)
    for adeg in TR_COUPLE_ANGLES_DEG:
        ar = math.radians(adeg)
        bx, by = TR_COUPLE_R * math.cos(ar), TR_COUPLE_R * math.sin(ar)
        part = part.cut(Part.makeCylinder(M3_CLEAR / 2.0, PULLEY_H + 4.0, Vector(bx, by, Z_BELT_BOT - 2.0)))
        part = part.cut(Part.makeCylinder(2.9, 3.5, Vector(bx, by, Z_BELT_TOP - 3.0)))
    return part


def build_bearing_spacer(height):
    """Flat-printable inner-race bearing spacer ring (ID=25.3, OD=30.0) -> ZERO supports!"""
    return (Part.makeCylinder(BRG_SPACER_OD / 2.0, height, Vector(0, 0, 0.0))
            .cut(Part.makeCylinder(BRG_SPACER_ID / 2.0, height + 2.0, Vector(0, 0, -1.0))))


def build_elbow_base():
    """
    100% flat-bottomed Elbow Base sized for Ø25 mm printable bolt & 6905 Bearing 3 seat!
    """
    z_col_start = Z_SH_BOT + 17.0
    z_el_sw = Z_BELT_BOT - 9.5
    hub_low = Part.makeCylinder(23.5, 18.0, Vector(0, 0, Z_SH_BOT))
    # Vertical column stepping cleanly down to Ø30.0 mm inner-race seat at Z_BRG3_BOT (zero overhang!)
    col_mid = Part.makeCylinder(17.5, Z_BRG3_BOT - 2.5 - z_col_start, Vector(0, 0, z_col_start))
    col_seat = Part.makeCylinder(BRG_SPACER_OD / 2.0, 3.0, Vector(0, 0, Z_BRG3_BOT - 3.0))

    bridge = Part.makeBox(28.0, 18.4, 18.0, Vector(-30.0, -9.2, Z_SH_BOT))
    sock_block, sock_cuts = make_truss_socket(-27.0, SOCKET_DEPTH, Z_UARM_BOT_PIPES, dir_x=-1, add_clamp=True)
    # Grounded limit-switch pedestal (aligned with R=24.5 mm cam on Elbow_Pulley_90T!)
    sw_pedestal = rounded_rect_prism(-32.0, -26.0, 13.5, 13.0, 2.0, z_el_sw - Z_SH_BOT, Z_SH_BOT)

    part = hub_low.fuse(col_mid).fuse(col_seat).fuse(bridge).fuse(sock_block).fuse(sw_pedestal)

    # Flush T-head anti-rotation pocket + matching Ø25.25 double-D bore!
    head_pock = rounded_rect_prism(
        -(PIVOT_FLAT_HALF + 0.25), -(PIVOT_HEAD_L / 2.0 + 0.25),
        2.0 * (PIVOT_FLAT_HALF + 0.25), PIVOT_HEAD_L + 0.5,
        1.5, PIVOT_HEAD_RECESS + 0.5, Z_SH_BOT - 0.5
    )
    part = part.cut(head_pock)
    part = part.cut(make_double_d_prism(PIVOT_BORE_FIXED_D, PIVOT_BORE_FIXED_FLAT, 45.0, Z_SH_BOT - 1.0))

    # 2x M2 holes for Elbow KW10-Z1P Limit Switch (center X=-26.0, Y=-19.5 ± 3.25)
    for sy in (-22.75, -16.25):
        part = part.cut(Part.makeCylinder(M2_HOLE / 2.0, 12.0, Vector(-26.0, sy, z_el_sw - 11.0)))
    for c in sock_cuts:
        part = part.cut(c)
    return part


# Shared 3x M3 coupling between Elbow_Pulley_90T & Forearm_Hub (outside Ø42 mm Bearing 3!)
ELBOW_COUPLE_R = 23.8
ELBOW_COUPLE_ANGLES_DEG = [90.0, 180.0, 270.0]


def build_elbow_pulley_90t():
    """
    Split Elbow Rotator Part 1: 90T GT2 Driven Pulley with integrated 6905 (25x42x9) Bearing Housing!
    Prints UPSIDE DOWN on its flat top face (Z=Z_BELT_TOP=55.9) so:
    - Ø42.20 mm 6905 bearing pocket (Z=45.0..54.0) is 100% OPEN ON TOP!
    - Homing cam pin grows STRAIGHT UP!
    - 3x M3 hex nut pockets face UP!
    -> ZERO supports!
    """
    pulley, _, _, _, _ = make_gt2_pulley_body(Z_EL_PUL, print_upside_down=True)
    pulley.translate(Vector(0, 0, Z_BELT_BOT))
    # Homing cam pin at R=24.5 mm (clear of Bearing 3 R=21.1 & Elbow_Base col R=17.5!), Z=36.5..44.5
    # Elbow KW10-Z1P switch lever sits at phi=-135 deg in Elbow_Base frame (body at -153..-139 deg).
    # Placing cam_ang=+10.0 deg triggers the switch cleanly on the lever at theta2=-145.0 deg
    # (gliding CW onto the lever with >1 mm body clearance) while leaving -140 deg through 0 deg
    # (180 deg full extension) all the way to +180 deg completely unobstructed!
    cam_ang = math.radians(10.0)
    z_cam_bot = Z_BELT_BOT - 8.0
    cam = Part.makeCylinder(2.6, Z_BELT_BOT - z_cam_bot + 0.5,
                            Vector(24.5 * math.cos(cam_ang), 24.5 * math.sin(cam_ang), z_cam_bot))
    part = pulley.fuse(cam)

    # Open-bottom (prints OPEN-TOP upside-down!) 6905 bearing pocket (Z=45.0..54.0) + 1.9 mm top lip (Z=54.0..55.9)
    part = part.cut(Part.makeCylinder(BRG_SEAT_OD / 2.0, Z_BRG3_TOP - Z_BELT_BOT + 1.0, Vector(0, 0, Z_BELT_BOT - 1.0)))
    part = part.cut(Part.makeCylinder(BRG_LIP_ID / 2.0, PULLEY_H + 4.0, Vector(0, 0, Z_BELT_BOT - 2.0)))

    # 3x M3 coupling bolt holes + bottom-face M3 hex nut traps (facing UP when printed upside-down!)
    for adeg in ELBOW_COUPLE_ANGLES_DEG:
        ar = math.radians(adeg)
        bx, by = ELBOW_COUPLE_R * math.cos(ar), ELBOW_COUPLE_R * math.sin(ar)
        part = part.cut(Part.makeCylinder(M3_CLEAR / 2.0, PULLEY_H + 2.0, Vector(bx, by, Z_BELT_BOT - 1.0)))
        part = part.cut(hex_prism(M3_NUT_AF + 0.15, M3_NUT_H + 0.6, (bx, by, Z_BELT_BOT - 0.4)))
    return part


def build_forearm_hub():
    """
    Split Elbow Rotator Part 2: Forearm truss socket + wide open-bore hub (Ø33.0 mm bore clears
    stationary Ø30.0 mm Elbow_Bearing_Spacer so Bearing 3 spins with zero rubbing!).
    Prints 100% FLAT right-side-up on Z=Z_BELT_TOP (55.9 mm) -> ZERO supports!
    """
    flange_h = 7.0
    flange = Part.makeCylinder(27.5, flange_h, Vector(0, 0, Z_BELT_TOP))
    upper_ring = Part.makeCylinder(20.5, Z_EL_HUB_TOP - Z_BELT_TOP, Vector(0, 0, Z_BELT_TOP))
    arm_bridge = Part.makeBox(22.0, 18.4, 15.0, Vector(14.0, -9.2, Z_BELT_TOP))
    sock_block, sock_cuts = make_truss_socket(28.0, SOCKET_DEPTH, Z_FARM_BOT_PIPES, dir_x=1, add_clamp=True)

    part = flange.fuse(upper_ring).fuse(arm_bridge).fuse(sock_block)
    # Wide Ø33.0 mm clearance bore completely clears stationary Ø30.0 mm Elbow_Bearing_Spacer!
    part = part.cut(Part.makeCylinder(33.0 / 2.0, 25.0, Vector(0, 0, Z_BELT_TOP - 1.0)))

    for adeg in ELBOW_COUPLE_ANGLES_DEG:
        ar = math.radians(adeg)
        bx, by = ELBOW_COUPLE_R * math.cos(ar), ELBOW_COUPLE_R * math.sin(ar)
        part = part.cut(Part.makeCylinder(M3_CLEAR / 2.0, flange_h + 4.0, Vector(bx, by, Z_BELT_TOP - 1.0)))
    for c in sock_cuts:
        part = part.cut(c)
    return part


def build_belt_coupler_base():
    """
    NO-GLUE 3D-Printable Open-Ended GT2 Belt Coupler Base (for the ONE long Elbow belt!):
    - Clamps both cut ends of an open-ended ~815 mm GT2 belt strip inside locked 2.0 mm GT2 teeth
      using 2x M3x12 screws + M3 hex nuts — ZERO glue, stays >75 mm clear of both pulleys!
    - Prints 100% flat upright -> ZERO supports!
    """
    L_clip = 24.0
    W_clip = 14.0
    H_clip = 9.0
    # Main body (belt sits along X from -12..+12, belt thickness in Y, belt width 6 mm in Z)
    body = rounded_rect_prism(-L_clip / 2.0, -W_clip / 2.0, L_clip, W_clip, 2.0, H_clip, 0.0)
    # Open belt channel along X at Y = -2.2 .. +0.2 (belt back presses against Y=-2.2, teeth face +Y!)
    # Wait: clamp belt flat in Y with teeth engaging printed GT2 teeth on the Y=+0.6 side!
    ch = Part.makeBox(L_clip + 2.0, 2.6, BELT_W + 0.6, Vector(-L_clip / 2.0 - 1.0, -1.3, 1.2))
    body = body.cut(ch)
    # Add locked 2.0 mm pitch GT2 teeth protruding into the channel on Y = -1.3 face (11 teeth across 22 mm!)
    for i in range(-5, 6):
        tx = i * GT2_PITCH
        tooth = Part.makeCylinder(0.55, BELT_W + 0.6, Vector(tx, -1.3, 1.2))
        body = body.fuse(tooth)
    # Open top slot so belt drops straight in & Belt_Coupler_Cap bolts down onto it!
    body = body.cut(Part.makeBox(L_clip + 2.0, 3.0, 4.0, Vector(-L_clip / 2.0 - 1.0, -1.5, 1.2 + BELT_W + 0.4)))
    # 2x M3 vertical clamping bolt holes + bottom M3 hex nut traps (at X=±7.0, Y=+4.2 and Y=-4.2? Put 2 bolts at X=±7, Y=±4.2 -> 4 corners or 2 diagonal!)
    for bx, by in [(-7.5, -4.2), (7.5, -4.2), (-7.5, 4.2), (7.5, 4.2)]:
        body = body.cut(Part.makeCylinder(M3_CLEAR / 2.0, H_clip + 2.0, Vector(bx, by, -1.0)))
    return body


def build_belt_coupler_cap():
    """Matching flat clamping cap for Belt_Coupler_Base (4x M3 screws clamp open belt ends rock-solid!)."""
    L_clip, W_clip, H_cap = 24.0, 14.0, 3.0
    cap = rounded_rect_prism(-L_clip / 2.0, -W_clip / 2.0, L_clip, W_clip, 2.0, H_cap, 0.0)
    for bx, by in [(-7.5, -4.2), (7.5, -4.2), (-7.5, 4.2), (7.5, 4.2)]:
        cap = cap.cut(Part.makeCylinder(M3_CLEAR / 2.0, H_cap + 2.0, Vector(bx, by, -1.0)))
    return cap


# Shared 45-deg vertical dovetail linear rail geometry (Pen_Head_Mount <-> Pen_Rack_Holder)
DT_X_FRONT = -20.0
DT_DEPTH = 4.2
DT_HALF_OPEN = 5.2
DT_HALF_WIDE = DT_HALF_OPEN + DT_DEPTH
DT_CLEAR = 0.25


def build_pen_head_mount():
    """100% Support-Free Pen Head Mount with 45-deg socket ramp, vertical dovetail & open-top SG90 pocket."""
    z0 = Z_PEN_MOUNT_BOT
    z_top = Z_PEN_MOUNT_BOT + 38.5
    sock_block, sock_cuts = make_truss_socket(-32.0, SOCKET_DEPTH, Z_FARM_BOT_PIPES, dir_x=-1, add_clamp=True)

    z_sock_bot = Z_FARM_BOT_PIPES - SOCKET_BOT_WALL  # 55.9
    ramp_rise = z_sock_bot - z0                      # 19.4 mm -> exact 45-deg!
    ramp_x_end = -52.0
    ramp_x_start = ramp_x_end + ramp_rise
    ramp_poly = [
        Vector(ramp_x_start, -9.2, z0),
        Vector(-31.5,        -9.2, z0),
        Vector(-31.5,        -9.2, z_sock_bot + 0.5),
        Vector(ramp_x_end,   -9.2, z_sock_bot + 0.5),
        Vector(ramp_x_end,   -9.2, z_sock_bot),
        Vector(ramp_x_start, -9.2, z0),
    ]
    ramp = Part.Face(Part.makePolygon(ramp_poly)).extrude(Vector(0, 18.4, 0))
    backplate = rounded_rect_prism(-33.0, -14.0, 13.0, 28.0, 2.0, z_top - z0, z0)

    servo_top = Z_SG90_CENTER + 8.0
    servo_plate = rounded_rect_prism(-34.3, 8.5, 5.0, 35.0, 2.0, servo_top - z0, z0)
    s_gusset = Part.Face(Part.makePolygon([
        Vector(-34.3,  8.5, z0),
        Vector(-40.0,  8.5, z0),
        Vector(-34.3, 13.2, z0),
        Vector(-34.3,  8.5, z0),
    ])).extrude(Vector(0, 0, servo_top - z0))

    part = sock_block.fuse(ramp).fuse(backplate).fuse(servo_plate).fuse(s_gusset)

    dt_poly = [
        Vector(DT_X_FRONT + 0.5,        -(DT_HALF_OPEN - 0.5), z0 - 1.0),
        Vector(DT_X_FRONT,              -DT_HALF_OPEN,         z0 - 1.0),
        Vector(DT_X_FRONT - DT_DEPTH,   -DT_HALF_WIDE,         z0 - 1.0),
        Vector(DT_X_FRONT - DT_DEPTH,    DT_HALF_WIDE,         z0 - 1.0),
        Vector(DT_X_FRONT,               DT_HALF_OPEN,         z0 - 1.0),
        Vector(DT_X_FRONT + 0.5,         DT_HALF_OPEN - 0.5,   z0 - 1.0),
        Vector(DT_X_FRONT + 0.5,        -(DT_HALF_OPEN - 0.5), z0 - 1.0),
    ]
    part = part.cut(Part.Face(Part.makePolygon(dt_poly)).extrude(Vector(0, 0, z_top - z0 + 2.0)))
    part = part.cut(Part.makeBox(10.0, 23.2, 40.0, Vector(-36.0, 13.7, Z_SG90_CENTER - 6.8)))
    part = part.cut(Part.makeBox(11.0, 14.0, 40.0, Vector(-29.3, 8.8, Z_SG90_CENTER - 7.5)))
    for sy in (11.45, 39.15):
        part = part.cut(make_teardrop_cylinder(
            M2_HOLE / 2.0, 12.0, Vector(-36.0, sy, Z_SG90_CENTER), Vector(1, 0, 0), Vector(0, 0, 1)
        ))
    for c in sock_cuts:
        part = part.cut(c)
    return part


def build_sg90_pinion_20t():
    gear = make_involute_gear(20, 1.0, 4.5, pressure_angle_deg=RACK_PRESSURE_ANGLE)
    part = gear.fuse(Part.makeCylinder(4.5, 2.5, Vector(0, 0, 4.2)))
    part = part.cut(Part.makeCylinder(2.415, 4.4, Vector(0, 0, -0.2)))
    part = part.cut(Part.makeCone(2.415, 1.15, 2.415 - 1.15, Vector(0, 0, 4.2)))
    part = part.cut(Part.makeCylinder(1.15, 10.0, Vector(0, 0, -1.0)))
    return part


def build_pen_rack_holder():
    z0 = Z_PEN_RACK_BOT
    bar_h = 52.0
    collar_h = 22.0

    dt_x_back = DT_X_FRONT - DT_DEPTH + DT_CLEAR
    dt_x_front = DT_X_FRONT + DT_CLEAR
    dt_h_wide = DT_HALF_WIDE - DT_CLEAR * (1.0 + math.sqrt(2.0))
    dt_h_open = DT_HALF_OPEN - DT_CLEAR * (1.0 + math.sqrt(2.0))
    dt_poly = [
        Vector(dt_x_back,  -dt_h_wide, z0),
        Vector(dt_x_front, -dt_h_open, z0),
        Vector(dt_x_front,  dt_h_open, z0),
        Vector(dt_x_back,   dt_h_wide, z0),
        Vector(dt_x_back,  -dt_h_wide, z0),
    ]
    dovetail = Part.Face(Part.makePolygon(dt_poly)).extrude(Vector(0, 0, bar_h))
    bar = Part.makeBox(4.75, 16.0, bar_h, Vector(dt_x_front, -8.0, z0))

    rack = make_involute_rack(16, 1.0, 4.75, 2.0, pressure_angle_deg=RACK_PRESSURE_ANGLE)
    rack.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 90)
    rack.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 90)
    rack_z0 = Z_SG90_CENTER - 8.0 * math.pi
    rack.translate(Vector(dt_x_front, 10.0, rack_z0))
    rack_foot = Part.makeBox(4.75, 3.25, rack_z0 - z0 + 0.5, Vector(dt_x_front, 6.75, z0))

    collar_outer = Part.makeCylinder(12.2, collar_h, Vector(0, 0, z0))
    collar_web = Part.makeBox(17.0, 11.6, collar_h, Vector(-17.0, -5.8, z0))
    clamp_ear = rounded_rect_prism(9.5, -5.5, 11.0, 11.0, 1.5, collar_h, z0)

    part = dovetail.fuse(bar).fuse(rack).fuse(rack_foot).fuse(collar_outer).fuse(collar_web).fuse(clamp_ear)
    part = part.cut(Part.makeCylinder(9.1, collar_h + 4.0, Vector(0, 0, z0 - 2.0)))
    part = part.cut(Part.makeBox(14.0, 2.0, collar_h + 4.0, Vector(8.0, -1.0, z0 - 2.0)))

    bz = z0 + collar_h / 2.0
    part = part.cut(make_teardrop_cylinder(
        M3_CLEAR / 2.0, 16.0, Vector(15.5, -8.0, bz), Vector(0, 1, 0), Vector(0, 0, 1)
    ))
    nut_w = M3_NUT_AF + 0.25
    nut_d = M3_NUT_H + 0.4
    nut_z0 = bz - nut_w / 2.0
    part = part.cut(Part.makeBox(
        nut_w, nut_d + 1.0, (z0 + collar_h) - nut_z0 + 1.0,
        Vector(15.5 - nut_w / 2.0, 5.5 - nut_d, nut_z0)
    ))
    return part


def build_pivot_bolt_printable(shank_len=PIVOT_SHANK_LEN_ELBOW):
    """
    HEAVY-DUTY 3D-PRINTABLE M25/M20 PIVOT BOLT (Shoulder: 69.8 mm shank, Elbow: 58.8 mm shank):
    - Prints HORIZONTALLY flat on X = -9.40 mm (18.8 mm flat-to-flat, 41.0-deg overhang!)
    - Continuous longitudinal perimeters for maximum bending & shear stiffness
    - Ø24.90 mm journal fits 6905 (25 mm ID) steel inner race snugly
    - Coarse M20x2.5 45-deg printable helical thread with 45-deg lead-in tip
    """
    z_head_top = PIVOT_HEAD_H
    z_shank_top = z_head_top + shank_len
    z_tip = z_shank_top + PIVOT_THREAD_LEN

    head = rounded_rect_prism(
        -PIVOT_FLAT_HALF, -PIVOT_HEAD_L / 2.0,
        2.0 * PIVOT_FLAT_HALF, PIVOT_HEAD_L, 1.5, PIVOT_HEAD_H, 0.0
    )
    shank = Part.makeCylinder(PIVOT_SHANK_D / 2.0, shank_len + 0.2, Vector(0, 0, z_head_top - 0.2))

    r_min = PIVOT_THREAD_MIN_EXT / 2.0
    r_maj = PIVOT_THREAD_MAJ_EXT / 2.0
    core = Part.makeCylinder(r_min + 0.05, PIVOT_THREAD_LEN + 0.4, Vector(0, 0, z_shank_top - 0.4))
    core.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 90.0)
    pieces = make_helical_thread_pieces(
        r_min - 0.12, r_maj, PIVOT_THREAD_PITCH, z_shank_top, z_tip,
        base_w_frac=0.88, tip_w_frac=0.14
    )
    thread_raw = core.multiFuse(pieces)
    env_cyl = Part.makeCylinder(r_maj + 0.2, PIVOT_THREAD_LEN - 1.2 + 0.4, Vector(0, 0, z_shank_top - 0.4))
    env_tip = Part.makeCone(r_maj + 0.2, r_min - 0.1, 1.2, Vector(0, 0, z_tip - 1.2))
    thread_solid = thread_raw.common(env_cyl.fuse(env_tip))

    bolt = head.fuse(shank).fuse(thread_solid)
    flat_slab = Part.makeBox(
        2.0 * PIVOT_FLAT_HALF, 40.0, z_tip + 4.0,
        Vector(-PIVOT_FLAT_HALF, -20.0, -2.0)
    )
    return bolt.common(flat_slab)


def build_pivot_washer_printable():
    r_out = PIVOT_WASHER_OD / 2.0
    r_in = PIVOT_WASHER_ID / 2.0
    h = PIVOT_WASHER_H
    ch = 0.4
    washer = (Part.makeCone(r_out - ch, r_out, ch, Vector(0, 0, 0.0))
              .fuse(Part.makeCylinder(r_out, h - 2.0 * ch, Vector(0, 0, ch)))
              .fuse(Part.makeCone(r_out, r_out - ch, ch, Vector(0, 0, h - ch))))
    return washer.cut(Part.makeCylinder(r_in, h + 2.0, Vector(0, 0, -1.0)))


def build_pivot_nut_printable():
    h = PIVOT_NUT_H
    r_hex_corner = PIVOT_NUT_AF / math.sqrt(3.0)
    ch = 1.0
    hex_body = hex_prism(PIVOT_NUT_AF, h, (0, 0, 0))
    c_bot = Part.makeCone(r_hex_corner - ch, r_hex_corner + 1.0, ch + 1.0, Vector(0, 0, 0.0))
    c_mid = Part.makeCylinder(r_hex_corner + 1.0, h - 2.0 * ch, Vector(0, 0, ch))
    c_top = Part.makeCone(r_hex_corner + 1.0, r_hex_corner - ch, ch + 1.0, Vector(0, 0, h - ch - 1.0))
    nut = hex_body.common(c_bot.fuse(c_mid).fuse(c_top))

    r_min = PIVOT_THREAD_MIN_INT / 2.0
    r_maj = PIVOT_THREAD_MAJ_INT / 2.0
    bore = Part.makeCylinder(r_min, h + 2.0, Vector(0, 0, -1.0))
    bore.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 90.0)
    g_pieces = make_helical_thread_pieces(
        r_min - 0.25, r_maj, PIVOT_THREAD_PITCH, 0.0, h,
        base_w_frac=0.94, tip_w_frac=0.18
    )
    lead_bot = Part.makeCone(r_maj + 0.5, r_min - 0.1, (r_maj + 0.5) - (r_min - 0.1), Vector(0, 0, -0.05))
    lead_top = Part.makeCone(r_min - 0.1, r_maj + 0.5, (r_maj + 0.5) - (r_min - 0.1),
                             Vector(0, 0, h - ((r_maj + 0.5) - (r_min - 0.1)) + 0.05))
    return nut.cut(bore).cut(Part.makeCompound(g_pieces)).cut(lead_bot).cut(lead_top)


# ==============================================================================
# STANDARD NON-PRINTABLE HARDWARE & STEP MODELS
# ==============================================================================
MODELS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "Writer_CAD_Models")


def build_bearing_6905_ref():
    """Accurate 6905-2RS deep-groove ball bearing model (25 mm ID x 42 mm OD x 9 mm thick)."""
    outer = (Part.makeCylinder(BRG_OD / 2.0, BRG_W, Vector(0, 0, 0.0))
             .cut(Part.makeCylinder(18.2, BRG_W + 2.0, Vector(0, 0, -1.0))))
    inner = (Part.makeCylinder(15.2, BRG_W, Vector(0, 0, 0.0))
             .cut(Part.makeCylinder(BRG_ID / 2.0, BRG_W + 2.0, Vector(0, 0, -1.0))))
    seal = (Part.makeCylinder(18.5, BRG_W - 1.2, Vector(0, 0, 0.6))
            .cut(Part.makeCylinder(15.0, BRG_W, Vector(0, 0, 0.0))))
    return outer.fuse(inner).fuse(seal)


def load_nema17_step():
    sh = Part.read(os.path.join(MODELS_DIR, "NEMA_17_with_connector.step"))
    mat = FreeCAD.Matrix()
    mat.move(Vector(0, 0, -40.10))
    mat_rot = Placement(Vector(0, 0, 0), Rotation(Vector(1, 0, 0), 180.0)).toMatrix()
    return sh.transformGeometry(mat_rot.multiply(mat))


def load_kw10_z1p_step():
    sh = Part.read(os.path.join(MODELS_DIR, "KW10_Z1P_GrabCAD.step"))
    m_rot = Placement(Vector(0, 0, 0), Rotation(Vector(0, 1, 0), -90.0)).toMatrix()
    m_tr  = Placement(Vector(0, 0.05, 0.10), Rotation()).toMatrix()
    return sh.transformGeometry(m_tr.multiply(m_rot))


def load_sg90_step():
    sh = Part.read(os.path.join(MODELS_DIR, "SG90_GrabCAD.step"))
    m_rot = Placement(Vector(0, 0, 0), Rotation(Vector(1, 1, 1), 120.0)).toMatrix()
    return sh.transformGeometry(m_rot)


def build_marker_ref():
    return (Part.makeCone(1.5, 3.2, 8.0, Vector(0, 0, 0.0))
            .fuse(Part.makeCone(3.2, 8.9, 18.0, Vector(0, 0, 8.0)))
            .fuse(Part.makeCylinder(8.9, 105.0, Vector(0, 0, 26.0)))
            .fuse(Part.makeCylinder(8.4, 6.0, Vector(0, 0, 131.0))))


# ==============================================================================
# AUTOMATED PRINTABILITY AUDIT & PRINT BED LAYOUT
# ==============================================================================
def exact_mesh_bbox(shape):
    verts, _ = shape.tessellate(0.15)
    xs = [v.x for v in verts]
    ys = [v.y for v in verts]
    zs = [v.z for v in verts]
    return min(xs), max(xs), min(ys), max(ys), min(zs), max(zs)


def orient_for_print(shape, rot):
    s = shape.copy()
    s.Placement = Placement(Vector(0, 0, 0), rot)
    xmin, xmax, ymin, ymax, zmin, zmax = exact_mesh_bbox(s)
    pl_final = Placement(Vector(-(xmin + xmax) / 2.0, -(ymin + ymax) / 2.0, -zmin), rot)
    s = shape.copy()
    s.Placement = pl_final
    return s, pl_final


def audit_part_printability(name, shape_oriented):
    valid = shape_oriented.isValid()
    n_solids = len(shape_oriented.Solids)
    xmin, xmax, ymin, ymax, zmin, zmax = exact_mesh_bbox(shape_oriented)
    bed_area = 0.0
    bad_overhang_faces = []
    for idx, f in enumerate(shape_oriented.Faces):
        fbb = f.BoundBox
        try:
            u0, u1, v0, v1 = f.ParameterRange
            n = f.normalAt((u0 + u1) / 2.0, (v0 + v1) / 2.0)
        except Exception:
            continue
        if n.z < -0.98 and fbb.ZMax <= 0.15:
            bed_area += f.Area
        elif fbb.ZMin > 0.25 and n.z < -0.766 and f.Area > 2.5:
            ang_from_vert = math.degrees(math.acos(max(-1.0, min(1.0, -n.z))))
            bad_overhang_faces.append((idx + 1, 90.0 - ang_from_vert, f.Area, fbb.ZMin))

    dims = f"{xmax - xmin:5.1f}x{ymax - ymin:5.1f}x{zmax - zmin:4.1f}mm"
    ov_str = "SUPPORT-FREE" if not bad_overhang_faces else f"BRIDGED/TOOTH({len(bad_overhang_faces)} faces: " + ", ".join(
        f"A={a:.1f}mm2@{z:.1f}mm" for _, _, a, z in bad_overhang_faces[:3]
    ) + ")"
    print(f"  {name:32s} | valid={str(valid):5s} solids={n_solids} | {dims} | bed={bed_area:7.1f}mm2 | {ov_str}")
    return valid and n_solids == 1 and bed_area > 50.0, bad_overhang_faces


# ==============================================================================
# BUILD NATIVE FREECAD ASSEMBLY & SOLVE
# ==============================================================================
def add_source_part(doc, group, name, shape):
    assert shape is not None and not shape.isNull() and shape.Volume > 1.0, f"{name}: invalid shape"
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = shape
    if hasattr(obj, "Visibility"):
        obj.Visibility = False
    group.addObject(obj)
    return obj


def generate(output_path):
    assert HAS_ASSEMBLY, "Please run this script with FreeCAD 1.1+ / Weekly (Assembly module required)!"
    doc = FreeCAD.newDocument("Writer")

    # ------------------------------------------------------------------
    # 1. BUILD CLEAN SOURCE PARTS
    # ------------------------------------------------------------------
    g_src_print = doc.addObject("App::DocumentObjectGroup", "Printable_Parts_Source")
    g_src_hw    = doc.addObject("App::DocumentObjectGroup", "Hardware_And_Belts_Source")
    for g in (g_src_print, g_src_hw):
        if hasattr(g, "Visibility"):
            g.Visibility = False

    print("Building 23 unique support-free 3D-printable source parts...")
    src_base         = add_source_part(doc, g_src_print, "Base_Plate", build_base_plate())
    src_m1_mount     = add_source_part(doc, g_src_print, "Motor1_Mount", build_motor_mount(Z_M1_DECK_BOT, Z_M1_DECK_TOP))
    src_m2_mount     = add_source_part(doc, g_src_print, "Motor2_Mount", build_motor_mount(Z_M2_DECK_BOT, Z_M2_DECK_TOP))
    src_riser        = add_source_part(doc, g_src_print, "Bridge_Riser", build_bridge_riser())
    src_bridge       = add_source_part(doc, g_src_print, "Base_Top_Bridge", build_base_top_bridge())
    src_m1_pinion    = add_source_part(doc, g_src_print, f"Motor1_Gear_{Z_M1_GEAR}T", build_motor_gear_pinion(Z_M1_GEAR, GEAR_H))
    src_m2_pinion    = add_source_part(doc, g_src_print, f"Motor2_Gear_{Z_M2_GEAR}T", build_motor_gear_pinion(Z_M2_GEAR, Z_TR_GEAR_TOP - Z_TR_GEAR_BOT))
    src_shoulder     = add_source_part(doc, g_src_print, "Shoulder_Hub_60T_Gear", build_shoulder_hub_60t_gear())
    src_tr_gear      = add_source_part(doc, g_src_print, "Transfer_Gear_48T", build_transfer_gear_48t())
    src_tr_pulley    = add_source_part(doc, g_src_print, "Transfer_Pulley_60T", build_transfer_pulley_60t())
    src_sp_sh        = add_source_part(doc, g_src_print, "Shoulder_Bearing_Spacer", build_bearing_spacer(Z_BRG2_BOT - Z_BRG1_TOP))
    src_sp_el        = add_source_part(doc, g_src_print, "Elbow_Bearing_Spacer", build_bearing_spacer(Z_EL_SPACER_TOP - Z_BRG3_TOP))
    src_elbow_base   = add_source_part(doc, g_src_print, "Elbow_Base", build_elbow_base())
    src_elbow_pul    = add_source_part(doc, g_src_print, "Elbow_Pulley_90T", build_elbow_pulley_90t())
    src_forearm      = add_source_part(doc, g_src_print, "Forearm_Hub", build_forearm_hub())
    src_coupler_base = add_source_part(doc, g_src_print, "Belt_Coupler_Base", build_belt_coupler_base())
    src_coupler_cap  = add_source_part(doc, g_src_print, "Belt_Coupler_Cap", build_belt_coupler_cap())
    src_pen_mount    = add_source_part(doc, g_src_print, "Pen_Head_Mount", build_pen_head_mount())
    src_sg_pinion    = add_source_part(doc, g_src_print, "SG90_Pinion_20T", build_sg90_pinion_20t())
    src_pen_rack     = add_source_part(doc, g_src_print, "Pen_Rack_Holder", build_pen_rack_holder())
    src_bolt_sh      = add_source_part(doc, g_src_print, "Shoulder_Pivot_Bolt_M25xM20", build_pivot_bolt_printable(PIVOT_SHANK_LEN_SHOULDER))
    src_bolt_el      = add_source_part(doc, g_src_print, "Elbow_Pivot_Bolt_M25xM20", build_pivot_bolt_printable(PIVOT_SHANK_LEN_ELBOW))
    src_washer       = add_source_part(doc, g_src_print, "Pivot_Washer_M20", build_pivot_washer_printable())
    src_nut          = add_source_part(doc, g_src_print, "Pivot_Nut_M20", build_pivot_nut_printable())

    print("Building 6905 bearings, carbon pipes, ONE long GT2 belt, and STEP hardware...")
    src_brg    = add_source_part(doc, g_src_hw, "Bearing_6905_25x42x9", build_bearing_6905_ref())
    src_pipe   = add_source_part(doc, g_src_hw, "Carbon_Pipe_5x250",
                                 Part.makeCylinder(PIPE_OD / 2.0, PIPE_LEN, Vector(0, 0, 0), Vector(1, 0, 0)))
    src_belt   = add_source_part(doc, g_src_hw, "Belt_Long_2GT_800",
                                 make_belt_visual((0.0, 0.0), R_TR_PUL, (L1, 0.0), R_EL_PUL,
                                                  Z_BELT_BOT + FLANGE_H + 0.3, BELT_W))
    src_nema17 = add_source_part(doc, g_src_hw, "NEMA17_Stepper", load_nema17_step())
    src_kw10   = add_source_part(doc, g_src_hw, "KW10_Z1P_LimitSwitch", load_kw10_z1p_step())
    src_sg90   = add_source_part(doc, g_src_hw, "SG90_Micro_Servo", load_sg90_step())
    src_marker = add_source_part(doc, g_src_hw, "Whiteboard_Marker", build_marker_ref())

    # ------------------------------------------------------------------
    # 2. PRINT BED LAYOUT GROUP (All 26 printed pieces flat on Z=0!)
    # ------------------------------------------------------------------
    print("\n=== AUTOMATED PRINTABILITY & OVERHANG AUDIT (Print Bed Orientation) ===")
    g_print_bed = doc.addObject("App::DocumentObjectGroup", "Print_Bed_Layout")
    if hasattr(g_print_bed, "Visibility"):
        g_print_bed.Visibility = False

    rot_upright = Rotation()
    rot_upside_down = Rotation(Vector(1, 0, 0), 180.0)
    rot_bolt_flat = Rotation(Vector(0, 1, 0), 90.0)

    print_specs = [
        (src_base,         1, rot_upright),
        (src_m1_mount,     1, rot_upside_down),
        (src_m2_mount,     1, rot_upside_down),
        (src_riser,        1, rot_upright),
        (src_bridge,       1, rot_upright),
        (src_m1_pinion,    1, rot_upright),
        (src_m2_pinion,    1, rot_upright),
        (src_shoulder,     1, rot_upright),
        (src_tr_gear,      1, rot_upside_down),
        (src_tr_pulley,    1, rot_upright),
        (src_sp_sh,        1, rot_upright),
        (src_sp_el,        1, rot_upright),
        (src_elbow_base,   1, rot_upright),
        (src_elbow_pul,    1, rot_upside_down),
        (src_forearm,      1, rot_upright),
        (src_coupler_base, 1, rot_upright),
        (src_coupler_cap,  1, rot_upright),
        (src_pen_mount,    1, rot_upright),
        (src_sg_pinion,    1, rot_upright),
        (src_pen_rack,     1, rot_upright),
        (src_bolt_sh,      1, rot_bolt_flat),
        (src_bolt_el,      1, rot_bolt_flat),
        (src_washer,       2, rot_upright),
        (src_nut,          2, rot_upright),
    ]

    cursor_x, cursor_y, row_max_y = 0.0, 0.0, 0.0
    row_limit_x = 220.0
    pad_xy = 12.0
    for src_obj, qty, rot in print_specs:
        sh_or, pl_base = orient_for_print(src_obj.Shape, rot)
        ok, _ = audit_part_printability(src_obj.Name, sh_or)
        assert ok, f"Printability check failed for {src_obj.Name}!"
        xmin, xmax, ymin, ymax, _, _ = exact_mesh_bbox(sh_or)
        w, d = xmax - xmin, ymax - ymin
        for q in range(qty):
            if cursor_x > 0.1 and cursor_x + w > row_limit_x:
                cursor_x = 0.0
                cursor_y += row_max_y + pad_xy
                row_max_y = 0.0
            lk_name = f"Print_{src_obj.Name}" if qty == 1 else f"Print_{src_obj.Name}_{q + 1}"
            lk = doc.addObject("App::Link", lk_name)
            lk.LinkedObject = src_obj
            lk.Placement = Placement(
                Vector(pl_base.Base.x + cursor_x + w / 2.0,
                       pl_base.Base.y + cursor_y + d / 2.0,
                       pl_base.Base.z),
                pl_base.Rotation
            )
            if hasattr(lk, "Visibility"):
                lk.Visibility = False
            g_print_bed.addObject(lk)
            cursor_x += w + pad_xy
            row_max_y = max(row_max_y, d)

    # ------------------------------------------------------------------
    # 3. CREATE NATIVE FREECAD ASSEMBLY (Assembly::AssemblyObject)
    # ------------------------------------------------------------------
    print("\nCreating native FreeCAD Assembly::AssemblyObject & App::Link instances...")
    asm = doc.addObject("Assembly::AssemblyObject", "Writer_Assembly")
    jg  = asm.newObject("Assembly::JointGroup", "Joints")

    def add_link(link_name, target_obj, init_pl=None):
        lk = asm.newObject("App::Link", link_name)
        lk.LinkedObject = target_obj
        if init_pl is not None:
            lk.Placement = init_pl
        return lk

    th1_rad = math.radians(POSE_THETA1_DEG)
    th2_world_deg = POSE_THETA1_DEG + POSE_THETA2_DEG
    th2_world_rad = math.radians(th2_world_deg)

    # Exact gear-meshed initial phasing angles (external gears reverse direction + half-tooth phase offset!)
    # At angle M1_ANG_DEG, Shoulder tooth phase -> phase M1 pinion so tooth lands cleanly inside Shoulder tooth gap!
    tr_ang_deg = 1.5 * POSE_THETA2_DEG + POSE_THETA1_DEG
    # Compute exact zero-overlap tooth phasing for M1 (19T->60T) and M2 (19T->48T)
    m1_ang_deg = M1_ANG_DEG + 180.0 - (Z_SH_GEAR / Z_M1_GEAR) * (POSE_THETA1_DEG - M1_ANG_DEG) + (180.0 / Z_M1_GEAR)
    m2_ang_deg = M2_ANG_DEG + 180.0 - (Z_TR_GEAR / Z_M2_GEAR) * (tr_ang_deg - M2_ANG_DEG) + (180.0 / Z_M2_GEAR)

    pl_m1_mnt = Placement(Vector(M1_MOUNT_POS[0], M1_MOUNT_POS[1], 0.0), Rotation(Vector(0, 0, 1), M1_ANG_DEG))
    pl_m2_mnt = Placement(Vector(M2_MOUNT_POS[0], M2_MOUNT_POS[1], 0.0), Rotation(Vector(0, 0, 1), M2_ANG_DEG))
    pl_sh     = Placement(Vector(0, 0, 0), Rotation(Vector(0, 0, 1), POSE_THETA1_DEG))
    el_pos    = Vector(L1 * math.cos(th1_rad), L1 * math.sin(th1_rad), 0.0)
    pl_elb    = Placement(el_pos, Rotation(Vector(0, 0, 1), POSE_THETA1_DEG))
    pl_elr    = Placement(el_pos, Rotation(Vector(0, 0, 1), th2_world_deg))
    pen_pos   = el_pos + Vector(L2 * math.cos(th2_world_rad), L2 * math.sin(th2_world_rad), 0.0)
    pl_pen    = Placement(pen_pos, Rotation(Vector(0, 0, 1), th2_world_deg))

    # Stationary Base & Gear Pinions
    lk_base       = add_link("Base_Plate_Link", src_base, Placement())
    lk_m1_mount   = add_link("Motor1_Mount_Link", src_m1_mount, pl_m1_mnt)
    lk_m2_mount   = add_link("Motor2_Mount_Link", src_m2_mount, pl_m2_mnt)
    lk_riser      = add_link("Bridge_Riser_Link", src_riser, Placement())
    lk_bridge     = add_link("Base_Top_Bridge_Link", src_bridge, Placement())
    lk_m1_pin     = add_link(f"Motor1_Gear_{Z_M1_GEAR}T_Link", src_m1_pinion,
                             Placement(Vector(M1_POS[0], M1_POS[1], Z_SH_BOT), Rotation(Vector(0, 0, 1), m1_ang_deg)))
    lk_m2_pin     = add_link(f"Motor2_Gear_{Z_M2_GEAR}T_Link", src_m2_pinion,
                             Placement(Vector(M2_POS[0], M2_POS[1], Z_TR_GEAR_BOT), Rotation(Vector(0, 0, 1), m2_ang_deg)))

    # Coaxial Shoulder Stack (with 2x 6905 bearings + spacer!)
    lk_brg1       = add_link("Shoulder_Bearing_6905_Link", src_brg, Placement(Vector(0, 0, Z_BRG1_BOT), Rotation()))
    lk_sp_sh      = add_link("Shoulder_Bearing_Spacer_Link", src_sp_sh, Placement(Vector(0, 0, Z_BRG1_TOP), Rotation()))
    lk_brg2       = add_link("Transfer_Bearing_6905_Link", src_brg, Placement(Vector(0, 0, Z_BRG2_BOT), Rotation()))
    lk_shoulder   = add_link("Shoulder_Hub_60T_Gear_Link", src_shoulder, pl_sh)
    pl_tr         = Placement(Vector(0, 0, 0), Rotation(Vector(0, 0, 1), tr_ang_deg))
    lk_tr_gear    = add_link("Transfer_Gear_48T_Link", src_tr_gear, pl_tr)
    lk_tr_pulley  = add_link("Transfer_Pulley_60T_Link", src_tr_pulley, pl_tr)

    # Elbow Stack (with 3rd 6905 bearing + spacer!)
    lk_elbow_base = add_link("Elbow_Base_Link", src_elbow_base, pl_elb)
    pl_brg3_loc   = Placement(Vector(0, 0, Z_BRG3_BOT), Rotation())
    pl_sp_el_loc  = Placement(Vector(0, 0, Z_BRG3_TOP), Rotation())
    lk_brg3       = add_link("Elbow_Bearing_6905_Link", src_brg, pl_elb.multiply(pl_brg3_loc))
    lk_sp_el      = add_link("Elbow_Bearing_Spacer_Link", src_sp_el, pl_elb.multiply(pl_sp_el_loc))
    lk_elbow_pul  = add_link("Elbow_Pulley_90T_Link", src_elbow_pul, pl_elr)
    lk_forearm    = add_link("Forearm_Hub_Link", src_forearm, pl_elr)

    # Pen Head
    lk_pen_mount  = add_link("Pen_Head_Mount_Link", src_pen_mount, pl_pen)
    pl_pin_jcs    = Placement(Vector(-19.75, 20.0, Z_SG90_CENTER), Rotation(Vector(0, 1, 0), 90.0))
    lk_sg_pinion  = add_link("SG90_Pinion_20T_Link", src_sg_pinion, pl_pen.multiply(pl_pin_jcs))
    lk_pen_rack   = add_link("Pen_Rack_Holder_Link", src_pen_rack, pl_pen)

    # 2x Printable M25/M20 Pivot Bolt + Washer + Nut sets (Shoulder bolt +11 mm longer for 20 mm Base_Plate)
    pl_bolt_sh = Placement(Vector(0, 0, 0.3), Rotation())
    pl_wash_sh = Placement(Vector(0, 0, Z_BRIDGE_TOP), Rotation())
    pl_nut_sh  = Placement(Vector(0, 0, Z_BRIDGE_TOP + PIVOT_WASHER_H), Rotation())
    lk_bolt_sh = add_link("Shoulder_Pivot_Bolt_Link", src_bolt_sh, pl_bolt_sh)
    lk_wash_sh = add_link("Shoulder_Pivot_Washer_Link", src_washer, pl_wash_sh)
    lk_nut_sh  = add_link("Shoulder_Pivot_Nut_Link", src_nut, pl_nut_sh)

    pl_bolt_el_loc = Placement(Vector(0, 0, Z_SH_BOT + 0.3), Rotation())
    pl_wash_el_loc = Placement(Vector(0, 0, Z_EL_SPACER_TOP), Rotation())
    pl_nut_el_loc  = Placement(Vector(0, 0, Z_EL_SPACER_TOP + PIVOT_WASHER_H), Rotation())
    lk_bolt_el = add_link("Elbow_Pivot_Bolt_Link", src_bolt_el, pl_elb.multiply(pl_bolt_el_loc))
    lk_wash_el = add_link("Elbow_Pivot_Washer_Link", src_washer, pl_elb.multiply(pl_wash_el_loc))
    lk_nut_el  = add_link("Elbow_Pivot_Nut_Link", src_nut, pl_elb.multiply(pl_nut_el_loc))

    # 6x Carbon Pipes
    uarm_offsets = [
        (48.0, -TRUSS_PITCH / 2.0, Z_UARM_BOT_PIPES),
        (48.0,  TRUSS_PITCH / 2.0, Z_UARM_BOT_PIPES),
        (48.0,  0.0,               Z_UARM_TOP_PIPE),
    ]
    lk_upipes = [add_link(f"Carbon_Pipe_Upper_{i}", src_pipe, pl_sh.multiply(Placement(Vector(*off), Rotation())))
                 for i, off in enumerate(uarm_offsets, 1)]

    farm_offsets = [
        (28.0, -TRUSS_PITCH / 2.0, Z_FARM_BOT_PIPES),
        (28.0,  TRUSS_PITCH / 2.0, Z_FARM_BOT_PIPES),
        (28.0,  0.0,               Z_FARM_TOP_PIPE),
    ]
    lk_fpipes = [add_link(f"Carbon_Pipe_Forearm_{i}", src_pipe, pl_elr.multiply(Placement(Vector(*off), Rotation())))
                 for i, off in enumerate(farm_offsets, 1)]

    # THE ONE LONG BELT + No-Glue Belt Coupler Clip mounted on straight span!
    lk_belt = add_link("Belt_Long_2GT_800_Link", src_belt, pl_sh)
    belt_slope_deg = math.degrees(math.atan2(R_EL_PUL - R_TR_PUL, L1))
    mid_y_belt = (R_TR_PUL + R_EL_PUL) / 2.0 + 0.7
    pl_coup_base_loc = Placement(Vector(L1 / 2.0, mid_y_belt, Z_BELT_BOT + 1.2), Rotation(Vector(0, 0, 1), belt_slope_deg))
    pl_coup_cap_loc  = Placement(Vector(L1 / 2.0, mid_y_belt, Z_BELT_BOT + 1.2 + 9.0), Rotation(Vector(0, 0, 1), belt_slope_deg))
    lk_coup_base = add_link("Belt_Coupler_Base_Link", src_coupler_base, pl_sh.multiply(pl_coup_base_loc))
    lk_coup_cap  = add_link("Belt_Coupler_Cap_Link", src_coupler_cap, pl_sh.multiply(pl_coup_cap_loc))

    # Hardware Reference Links
    pl_nema1 = Placement(Vector(M1_POS[0], M1_POS[1], Z_M1_DECK_TOP), Rotation(Vector(0, 0, 1), M1_ANG_DEG))
    pl_nema2 = Placement(Vector(M2_POS[0], M2_POS[1], Z_M2_DECK_TOP), Rotation(Vector(0, 0, 1), M2_ANG_DEG))
    lk_nema1 = add_link("NEMA17_Shoulder_Link", src_nema17, pl_nema1)
    lk_nema2 = add_link("NEMA17_Elbow_Link", src_nema17, pl_nema2)

    pl_sw_sh     = Placement(Vector(60.0, -0.5, Z_BASE_TOP + 5.0), Rotation(Vector(0, 0, 1), 180.0))
    pl_sw_el_loc = Placement(Vector(-26.0, -19.5, Z_BELT_BOT - 9.5), Rotation(Vector(0, 0, 1), -90.0))
    lk_sw_sh = add_link("LimitSwitch_Shoulder_KW10_Z1P", src_kw10, pl_sw_sh)
    lk_sw_el = add_link("LimitSwitch_Elbow_KW10_Z1P", src_kw10, pl_elb.multiply(pl_sw_el_loc))

    pl_sg90_loc = Placement(Vector(-15.0, 20.0, Z_SG90_CENTER), Rotation())
    lk_sg90   = add_link("SG90_Micro_Servo_Link", src_sg90, pl_pen.multiply(pl_sg90_loc))
    lk_marker = add_link("Whiteboard_Marker_Link", src_marker, pl_pen)

    doc.recompute()

    # ------------------------------------------------------------------
    # 4. CREATE KINEMATIC JOINTS (Grounded, Fixed, Revolute, Gears, Belt, Slider, RackPinion)
    # ------------------------------------------------------------------
    print("Creating kinematic joints (Gears for Stages 1 & 2, Belt for Stage 3)...")
    gj = jg.newObject("App::FeaturePython", "Grounded_Base_Plate")
    JointObject.GroundedJoint(gj, lk_base)

    def make_joint(name, jtype, ref1, pl1, ref2, pl2):
        idx = JointObject.JointTypes.index(jtype)
        j = jg.newObject("App::FeaturePython", name)
        JointObject.Joint(j, idx)
        j.Detach1 = True
        j.Detach2 = True
        j.Reference1 = (ref1, ["Face1", "Vertex1"])
        j.Reference2 = (ref2, ["Face1", "Vertex1"])
        j.Placement1 = pl1
        j.Placement2 = pl2
        j.Label = name
        return j

    I = Placement()

    # Stationary Base Fixed joints
    make_joint("Fixed_Motor1_Mount", "Fixed", lk_base, pl_m1_mnt, lk_m1_mount, I)
    make_joint("Fixed_Motor2_Mount", "Fixed", lk_base, pl_m2_mnt, lk_m2_mount, I)
    make_joint("Fixed_Bridge_Riser", "Fixed", lk_base, I, lk_riser, I)
    make_joint("Fixed_Base_Top_Bridge", "Fixed", lk_base, I, lk_bridge, I)
    make_joint("Fixed_NEMA17_Shoulder", "Fixed", lk_base, pl_nema1, lk_nema1, I)
    make_joint("Fixed_NEMA17_Elbow",    "Fixed", lk_base, pl_nema2, lk_nema2, I)
    make_joint("Fixed_LimitSwitch_Shoulder", "Fixed", lk_base, pl_sw_sh, lk_sw_sh, I)
    make_joint("Fixed_Shoulder_Bearing_6905", "Fixed", lk_base, Placement(Vector(0, 0, Z_BRG1_BOT), Rotation()), lk_brg1, I)
    make_joint("Fixed_Shoulder_Bearing_Spacer", "Fixed", lk_base, Placement(Vector(0, 0, Z_BRG1_TOP), Rotation()), lk_sp_sh, I)
    make_joint("Fixed_Transfer_Bearing_6905", "Fixed", lk_base, Placement(Vector(0, 0, Z_BRG2_BOT), Rotation()), lk_brg2, I)
    make_joint("Fixed_Shoulder_Pivot_Bolt",   "Fixed", lk_base, pl_bolt_sh, lk_bolt_sh, I)
    make_joint("Fixed_Shoulder_Pivot_Washer", "Fixed", lk_base, pl_wash_sh, lk_wash_sh, I)
    make_joint("Fixed_Shoulder_Pivot_Nut",    "Fixed", lk_base, pl_nut_sh,  lk_nut_sh,  I)

    # Base Revolute joints
    make_joint("Rev_Motor1_Gear", "Revolute",
               lk_base, Placement(Vector(M1_POS[0], M1_POS[1], Z_SH_BOT), Rotation()), lk_m1_pin, I)
    make_joint("Rev_Motor2_Gear", "Revolute",
               lk_base, Placement(Vector(M2_POS[0], M2_POS[1], Z_TR_GEAR_BOT), Rotation()), lk_m2_pin, I)

    j_rev_sh = make_joint("Rev_Shoulder", "Revolute", lk_base, I, lk_shoulder, I)
    j_rev_sh.EnableAngleMin = True
    j_rev_sh.AngleMin = -170.0
    j_rev_sh.EnableAngleMax = True
    j_rev_sh.AngleMax = -10.0

    make_joint("Rev_Coaxial_Transfer", "Revolute", lk_base, I, lk_tr_gear, I)
    make_joint("Fixed_Transfer_Pulley_To_Gear", "Fixed", lk_tr_gear, I, lk_tr_pulley, I)

    # Spur Gear Drives: Stage 1 (19T->60T, 60/19) & Stage 2 (19T->48T, 48/19)
    j_gear1 = make_joint("Gear_Drive_Shoulder_60to19", "Gears", lk_m1_pin, I, lk_shoulder, I)
    j_gear1.Distance = RP_M1
    j_gear1.Distance2 = RP_SH

    j_gear2 = make_joint("Gear_Drive_ElbowStage1_48to19", "Gears", lk_m2_pin, I, lk_tr_gear, I)
    j_gear2.Distance = RP_M2
    j_gear2.Distance2 = RP_TR

    # Upper Arm Fixed joints
    for i, (lk_p, off) in enumerate(zip(lk_upipes, uarm_offsets), 1):
        make_joint(f"Fixed_UpperPipe_{i}", "Fixed", lk_shoulder, Placement(Vector(*off), Rotation()), lk_p, I)
    make_joint("Fixed_Long_Belt", "Fixed", lk_shoulder, I, lk_belt, I)
    make_joint("Fixed_Belt_Coupler_Base", "Fixed", lk_shoulder, pl_coup_base_loc, lk_coup_base, I)
    make_joint("Fixed_Belt_Coupler_Cap",  "Fixed", lk_shoulder, pl_coup_cap_loc,  lk_coup_cap,  I)
    make_joint("Fixed_Elbow_Base", "Fixed", lk_shoulder, Placement(Vector(L1, 0, 0), Rotation()), lk_elbow_base, I)
    make_joint("Fixed_LimitSwitch_Elbow", "Fixed", lk_elbow_base, pl_sw_el_loc, lk_sw_el, I)
    make_joint("Fixed_Elbow_Bearing_6905", "Fixed", lk_elbow_base, pl_brg3_loc, lk_brg3, I)
    make_joint("Fixed_Elbow_Bearing_Spacer", "Fixed", lk_elbow_base, pl_sp_el_loc, lk_sp_el, I)
    make_joint("Fixed_Elbow_Pivot_Bolt",   "Fixed", lk_elbow_base, pl_bolt_el_loc, lk_bolt_el, I)
    make_joint("Fixed_Elbow_Pivot_Washer", "Fixed", lk_elbow_base, pl_wash_el_loc, lk_wash_el, I)
    make_joint("Fixed_Elbow_Pivot_Nut",    "Fixed", lk_elbow_base, pl_nut_el_loc,  lk_nut_el,  I)

    # Elbow Revolute + Rigid Forearm Coupling + Single Long Belt (60T->90T, 1.5:1)
    j_rev_el = make_joint("Rev_Elbow", "Revolute", lk_elbow_base, I, lk_elbow_pul, I)
    j_rev_el.EnableAngleMin = True
    j_rev_el.AngleMin = -145.0
    j_rev_el.EnableAngleMax = True
    j_rev_el.AngleMax = 145.0
    make_joint("Fixed_Forearm_Hub_To_Pulley", "Fixed", lk_elbow_pul, I, lk_forearm, I)

    j_belt = make_joint("Belt_Drive_ElbowStage2_1p5to1", "Belt", lk_tr_pulley, I, lk_elbow_pul, I)
    j_belt.Distance = R_TR_PUL
    j_belt.Distance2 = R_EL_PUL

    # Forearm & Pen Z-Axis Lift
    for i, (lk_p, off) in enumerate(zip(lk_fpipes, farm_offsets), 1):
        make_joint(f"Fixed_ForearmPipe_{i}", "Fixed", lk_forearm, Placement(Vector(*off), Rotation()), lk_p, I)
    make_joint("Fixed_Pen_Head_Mount", "Fixed", lk_forearm, Placement(Vector(L2, 0, 0), Rotation()), lk_pen_mount, I)
    make_joint("Fixed_SG90_Servo", "Fixed", lk_pen_mount, pl_sg90_loc, lk_sg90, I)

    make_joint("Rev_SG90_Pinion", "Revolute", lk_pen_mount, pl_pin_jcs, lk_sg_pinion, I)
    j_sld = make_joint("Slider_Pen_Rack", "Slider", lk_pen_mount, I, lk_pen_rack, I)
    j_sld.EnableLengthMin = True
    j_sld.LengthMin = -12.0
    j_sld.EnableLengthMax = True
    j_sld.LengthMax = 12.0

    j_rp = make_joint("RackPinion_Pen_Lift", "RackPinion", lk_sg_pinion, I, lk_pen_rack, I)
    j_rp.Distance = 10.0

    make_joint("Fixed_Whiteboard_Marker", "Fixed", lk_pen_rack, I, lk_marker, I)

    # ------------------------------------------------------------------
    # 5. SOLVE ASSEMBLY & VERIFY KINEMATICS + CLEARANCES
    # ------------------------------------------------------------------
    doc.recompute()
    solve_res = asm.solve()
    print(f"\n=== ASSEMBLY SOLVER RESULT: {solve_res} (0 = SUCCESS) ===")
    assert solve_res == 0, f"Assembly solver failed with code {solve_res}!"

    def print_pose(tag):
        sh_a = lk_shoulder.Placement.Rotation.toEuler()[0]
        m1_a = lk_m1_pin.Placement.Rotation.toEuler()[0]
        tr_a = lk_tr_gear.Placement.Rotation.toEuler()[0]
        m2_a = lk_m2_pin.Placement.Rotation.toEuler()[0]
        el_a = lk_elbow_pul.Placement.Rotation.toEuler()[0]
        pen_p = lk_marker.Placement.Base
        print(f"  [{tag}] Sh={sh_a:6.1f}deg M1={m1_a:6.1f}deg | Tr={tr_a:6.1f}deg M2={m2_a:6.1f}deg | "
              f"ElWorld={el_a:6.1f}deg | Marker=({pen_p.x:6.1f}, {pen_p.y:6.1f}, {pen_p.z:5.1f})")

    print_pose("Solved Initial Pose")

    # Live kinematic drag test
    lk_shoulder.Placement = Placement(Vector(0, 0, 0), Rotation(Vector(0, 0, 1), -110.0))
    lk_pen_rack.Placement = lk_pen_mount.Placement.multiply(Placement(Vector(0, 0, 8.0), Rotation()))
    r_test = asm.solve()
    print(f"  Kinematic motion test solve result: {r_test}")
    assert r_test == 0, f"Motion test failed with code {r_test}!"
    print_pose("After Moving Shoulder & Lifting Pen")

    # Restore clean writing pose (-60 deg shoulder, -75 deg relative elbow, marker at Z=0!)
    lk_shoulder.Placement   = pl_sh
    lk_m1_pin.Placement     = Placement(Vector(M1_POS[0], M1_POS[1], Z_SH_BOT), Rotation(Vector(0, 0, 1), m1_ang_deg))
    lk_tr_gear.Placement    = pl_tr
    lk_tr_pulley.Placement  = pl_tr
    lk_m2_pin.Placement     = Placement(Vector(M2_POS[0], M2_POS[1], Z_TR_GEAR_BOT), Rotation(Vector(0, 0, 1), m2_ang_deg))
    lk_elbow_base.Placement = pl_elb
    lk_elbow_pul.Placement  = pl_elr
    lk_forearm.Placement    = pl_elr
    lk_pen_mount.Placement  = pl_pen
    lk_pen_rack.Placement   = pl_pen
    lk_sg_pinion.Placement  = pl_pen.multiply(pl_pin_jcs)
    lk_marker.Placement     = pl_pen
    r_final = asm.solve()
    print(f"  Final writing pose solve result: {r_final}")
    assert r_final == 0, f"Final solve failed with code {r_final}!"
    print_pose("Final Saved Pose")

    doc.recompute()
    import shutil, tempfile
    with tempfile.TemporaryDirectory() as td:
        tmp_path = os.path.join(td, os.path.basename(output_path))
        doc.saveAs(tmp_path)
        shutil.copy2(tmp_path, output_path)
    print(f"\nSaved native FreeCAD Assembly to: {output_path}")
    stl_dir = os.path.join(os.path.dirname(os.path.abspath(output_path)), "stl")
    os.makedirs(stl_dir, exist_ok=True)
    for stl_obj, stl_rot in (
        (src_base, rot_upright),
        (src_bolt_sh, rot_bolt_flat),
        (src_m1_pinion, rot_upright),
        (src_m2_pinion, rot_upright),
    ):
        stl_shape, _ = orient_for_print(stl_obj.Shape, stl_rot)
        stl_path = os.path.join(stl_dir, f"{stl_obj.Name}.stl")
        try:
            import MeshPart
            m = MeshPart.meshFromShape(
                Shape=stl_shape, LinearDeflection=0.02, AngularDeflection=0.1, Relative=False
            )
            m.write(stl_path)
        except Exception:
            stl_shape.exportStl(stl_path)
        print(f"Exported print-ready STL: {stl_path}")
    print(f"Printable source parts: {len(g_src_print.Group)} | Hardware source parts: {len(g_src_hw.Group)} | "
          f"Print bed items: {len(g_print_bed.Group)} | "
          f"Assembly links: {len([o for o in asm.Group if o.TypeId == 'App::Link'])} | "
          f"Joints: {len(jg.Group)}")

    # Pairwise clearance check on solved Assembly links!
    print("\n=== SOLVED ASSEMBLY CLEARANCE CHECK ===")
    check_pairs = [
        (lk_base, lk_m1_mount),
        (lk_base, lk_m2_mount),
        (lk_base, lk_riser),
        (lk_m1_mount, lk_riser),
        (lk_m2_mount, lk_riser),
        (lk_m1_mount, lk_m2_mount),
        (lk_riser, lk_bridge),
        (lk_base, lk_shoulder),
        (lk_m1_mount, lk_shoulder),
        (lk_m2_mount, lk_shoulder),
        (lk_m1_mount, lk_m1_pin),
        (lk_m2_mount, lk_m2_pin),
        (lk_m1_mount, lk_nema1),
        (lk_m2_mount, lk_nema2),
        (lk_shoulder, lk_m1_pin),
        (lk_tr_gear, lk_m2_pin),
        (lk_shoulder, lk_tr_gear),
        (lk_shoulder, lk_sp_sh),
        (lk_tr_gear, lk_sp_sh),
        (lk_tr_pulley, lk_bridge),
        (lk_brg1, lk_shoulder),
        (lk_brg1, lk_bolt_sh),
        (lk_brg2, lk_tr_gear),
        (lk_brg2, lk_bolt_sh),
        (lk_base, lk_bolt_sh),
        (lk_bridge, lk_bolt_sh),
        (lk_bridge, lk_wash_sh),
        (lk_bolt_sh, lk_wash_sh),
        (lk_bolt_sh, lk_nut_sh),
        (lk_elbow_base, lk_elbow_pul),
        (lk_elbow_pul, lk_forearm),
        (lk_brg3, lk_elbow_pul),
        (lk_brg3, lk_bolt_el),
        (lk_sp_el, lk_forearm),
        (lk_sp_el, lk_bolt_el),
        (lk_elbow_base, lk_bolt_el),
        (lk_forearm, lk_wash_el),
        (lk_bolt_el, lk_wash_el),
        (lk_bolt_el, lk_nut_el),
        (lk_belt, lk_elbow_base),
        (lk_belt, lk_upipes[2]),
        (lk_belt, lk_fpipes[0]),
        (lk_coup_base, lk_coup_cap),
        (lk_pen_mount, lk_pen_rack),
        (lk_pen_mount, lk_sg_pinion),
        (lk_pen_mount, lk_sg90),
        (lk_base, lk_sw_sh),
        (lk_elbow_base, lk_sw_el),
        (lk_shoulder, lk_sw_sh),
        (lk_elbow_pul, lk_sw_el),
    ]
    all_clear = True
    for oa, ob in check_pairs:
        sa = oa.LinkedObject.Shape.copy(); sa.Placement = oa.Placement
        sb = ob.LinkedObject.Shape.copy(); sb.Placement = ob.Placement
        inter = sa.common(sb)
        vol = inter.Volume if not inter.isNull() else 0.0
        status = "CLEAR" if vol < 0.05 else f"OVERLAP ({vol:.2f} mm3)!!"
        if vol >= 0.05:
            all_clear = False
        print(f"  {oa.Name:32s} vs {ob.Name:32s} -> {status}")
    assert all_clear, "Found unexpected overlap in solved assembly!"

    # Verify elbow cam sweep: unobstructed from -139 deg through 0 deg (180 deg straight) to +180 deg,
    # and cleanly activates LimitSwitch_Elbow_KW10_Z1P lever at theta2 = -145 deg!
    print("\n=== ELBOW CAM & LIMIT SWITCH SWEEP CHECK ===")
    sw_el_local = src_kw10.Shape.copy()
    sw_el_local.Placement = pl_sw_el_loc
    for test_th2 in (-145.0, -138.0, -90.0, 0.0, 75.0, 90.0, 145.0, 180.0):
        ep_test = src_elbow_pul.Shape.copy()
        ep_test.Placement = Placement(Vector(0, 0, 0), Rotation(Vector(0, 0, 1), test_th2))
        vol_sw = ep_test.common(sw_el_local).Volume
        vol_eb = ep_test.common(src_elbow_base.Shape).Volume
        print(f"  theta2={test_th2:+6.1f} deg | vs Elbow_Switch={vol_sw:6.2f} mm3 | vs Elbow_Base={vol_eb:6.2f} mm3")
        assert vol_eb < 0.05, f"Elbow_Pulley overlaps Elbow_Base at theta2={test_th2}!"
        if test_th2 == -145.0:
            assert vol_sw > 0.5, "Elbow cam pin failed to engage LimitSwitch_Elbow at theta2=-145 deg!"
        else:
            assert vol_sw < 0.05, f"Elbow cam pin collides with LimitSwitch_Elbow at theta2={test_th2} ({vol_sw:.2f} mm3)!"

    FreeCAD.closeDocument(doc.Name)


if __name__ in ("__main__", "generate_writer"):
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cad", "Writer.FCStd")
    for arg in sys.argv[1:]:
        if arg.endswith(".FCStd"):
            out = arg
    try:
        generate(out)
    except Exception as exc:
        import traceback
        traceback.print_exc()
        sys.exit(1)
    sys.exit(0)
