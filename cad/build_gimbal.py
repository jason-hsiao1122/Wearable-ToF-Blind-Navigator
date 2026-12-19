"""TF-Luna 2-axis scan gimbal: printable parts + assembly check (resin, Phrozen Sonic Mini 8K).

Run headless:   freecadcmd.exe cad/build_gimbal.py
In the FreeCAD Python console, use exec(compile(...)) with __file__ as described in docs/assembly.md.

Outputs
    cad/gimbal.FCStd        printable parts in assembled pose (θ 90°, φ 0°) + Ghost_* reference bodies + Params sheet
    stl/gimbal_<part>.stl   one STL per printable part, in assembled pose (orient them in ChiTuBox)

World frame: Z up, +Y = front (φ 0°), X to the right when looking from behind. Base bottom at z = 0.
Tilt axis is parallel to X. θ = 90° looks along +Y; θ > 90° tilts the sensor up.

Fasteners: every joint is sized for M2×10 and M3×8 (P["m2_len"], P["m3_len"]); the run prints a check.
Values marked UNMEASURED are datasheet / reference / estimated values. Replace them after measuring
(see scan-gimbal-mechanical-dimensions.md) and after reading the coupon results, then re-run.
A file saved by freecadcmd has no view data: FreeCAD opens its parts hidden (select all, press Space).
"""
import math
import os
from pathlib import Path
import FreeCAD as App
import Part
import MeshPart

PROJECT = Path(__file__).resolve().parents[1]
V = App.Vector

# FIT RULE (user, 2026-11-14, no coupon data yet): every cavity that takes a bought part
# = that part's largest datasheet / standard dimension + FIT (total, not per side).
# Loose fits are glued by the user. Resin may print holes slightly small: ream with a drill.
FIT = 0.01

P = {
    # ---- fits: max part dimension + FIT ----------------------------------------------
    "fit": FIT,
    "clr_press": FIT / 2,   # D-bore on the stepper shaft, per side -> Ø5.01 / 3.01 flats
    "clr_sg": FIT / 2,      # SG90 body window, per side -> 23.01 x 12.21
    "clr_slide": 0.15,      # tilt pivot: printed pin in printed bore, must ROTATE (not a bought part)
    "m2_hole": 2.0 + FIT,   # M2 major Ø max 2.00
    "m3_hole": 3.0 + FIT,   # M3 major Ø max 3.00
    "m2_nut_af": 4.0 + FIT, "m2_nut_t": None,   # ISO 4032 M2 s max 4.0
    "m3_nut_af": 5.5 + FIT, "m3_nut_t": None,   # ISO 4032 M3 s max 5.5
    "m3_head_d": 5.6 + FIT, "m3_head_h": 3.0 + FIT,   # M3 pan dk max 5.6 / socket k max 3.0
    "m2_head_d": 4.0 + FIT, "m2_head_h": 2.0 + FIT,   # M2 pan dk max 4.0 / socket k max 2.0
    # ---- screws on hand: every joint is sized for these two lengths -------------------
    "m2_len": 10.0,         # M2×10 (all M2 joints)
    "m3_len": 8.0,          # M3×8  (stepper + tray)
    "m2_nut_real_t": 1.6, "m3_nut_real_t": 2.0,   # measured by the user 2026-11-12
    "pin_hole": 2.0 + FIT,  # Ø2 home pin (steel pin or 2 mm drill shank)
    # ---- 28BYJ-48 ----------------------------------------------------------------------
    "st_body_d": 28.0,
    "st_body_h": 19.0,
    "st_ear_pitch": 35.0,
    "st_shaft_offset": 8.0,       # UNMEASURED reference: shaft to body centre (body sits behind the shaft)
    "st_slot_adjust": 1.5,        # ± slot travel on the motor screws to absorb the offset error
    "st_shaft_d": 5.0, "st_shaft_flats": 3.0,
    "st_boss_d": 9.0, "st_boss_h": 1.5,     # UNMEASURED boss height
    "st_shaft_len": 10.0,         # UNMEASURED flange face -> shaft end
    # ---- base ----------------------------------------------------------------------------
    "base_r": 35.0, "base_wall": 2.5, "deck_t": 5.0, "skirt_h": 24.0,
    "deck_shaft_hole": 12.0,
    "rear_open_w": 30.0, "rear_open_h": 20.0,
    "pan_tick_r_out": 34.5, "pan_tick_long": 5.0, "pan_tick_short": 3.0,
    "engrave": 0.4, "tick_w": 0.6,
    "home_pin_r": 22.0,           # pan home pin radius (front, φ 0°)
    "hall_r": 25.0,               # hall sensor radius (rear)
    "hall_pocket": (4.4, 3.4, 1.8),   # A3144 TO-92 lying flat, UNMEASURED part
    "magnet_d": 3.0 + FIT, "magnet_h": 1.8, # Ø3 × 1.5 magnet (pocket deeper than the magnet)
    # ---- turntable -------------------------------------------------------------------
    "tt_gap": 1.0, "tt_t": 4.0, "tt_r": 27.0,
    "tt_arm_w": 20.0, "tt_arm_x0": -33.0, "tt_arm_x1": 45.0,
    "hub_od": 10.0,
    "axis_h": 26.0,               # tilt axis above the turntable top
    "brk_t": 4.0, "brk_r": 17.0, "brk_gap": 0.5,
    "tilt_tick_r_out": 15.5, "tilt_tick_long": 4.0, "tilt_tick_short": 2.5,
    "tilt_home_r": 10.0,          # tilt home pin, straight below the axis
    # ---- carrier / TF-Luna -------------------------------------------------------------
    "lu_w": 35.0, "lu_h": 21.25, "lu_d": 13.5,
    "lu_pitch": 30.5,
    "lu_hole_z": 0.0,             # UNMEASURED hole row height relative to the housing centre
    "lu_behind": 4.0,             # UNMEASURED ear back face -> housing back
    "lu_core_w": 24.0,            # UNMEASURED width of the housing part behind the ears
    "lu_ear_t": 2.5,              # UNMEASURED ear thickness; a thicker ear deepens the rear nut trap
    # v2 carrier (2026-12-05): TF-Luna raised above the tilt axis so the beam clears the turntable and
    # the base front edge when looking down. Only the carrier changes; arms, pin, horn bar, home-pin
    # hole and every hole size stay as printed in v1 (lu_raise = lu_fwd = 0 rebuilds the v1 carrier).
    "lu_raise": 38.0,             # TF-Luna centre above the tilt axis (carrier frame, θ 90°)
    "lu_fwd": 15.0,               # TF-Luna centre in front of the tilt axis
    "car_wall_d": 10.0,           # side walls (on the arms) carrying the raised sensor plate, depth along Y
    "car_arm_x": 22.0, "car_arm_t": 3.0, "car_arm_r": 12.0,
    "car_plate_t": 3.0, "car_plate_h": 26.0,
    "car_window": (19.0, 16.0),   # connector / cable window in the back plate
    "car_boss_d": 5.0,
    "horn_bar_w": 9.0,            # right arm extended along Y to carry the straight (一字) horn
    "horn_bar_r": 18.0,           # half length of that bar
    "horn_slot_r0": 4.0,          # M2 slots for the horn screws, radius range (horn holes UNMEASURED)
    "horn_slot_r1": 16.5,
    "pin_d": 6.0, "pin_out": 0.5, # tilt pin protrudes this far past the bracket (short so M2×10 reaches the nut)
    "ptr_t": 2.0, "ptr_len": 16.0,
    # ---- SG90 -----------------------------------------------------------------------------
    "sg_len": 22.7, "sg_wid": 12.2, "sg_ears": 32.3,
    "sg_len_max": 23.0,           # TowerPro lists 22.7 and 23: the window uses the larger one
    "sg_shaft_from_end": 6.0,     # UNMEASURED shaft centre -> near short edge
    "sg_horn_stack": 5.5,         # UNMEASURED carrier arm face -> servo top face (horn + spline)
    "sg_ear_to_top": 5.0,         # UNMEASURED ear face -> servo top face
    "sg_below_ears": 16.0,        # UNMEASURED (ghost only)
    "sg_slot_ctr": 13.75, "sg_slot_len": 3.6,   # ear hole pitch UNMEASURED -> slots
    "sgb_t": 3.0,
    "sgb_bolt_dy": 6.0,           # bracket bolts at y = ±this (nuts clear the gussets)
    "sgb_nut_recess": 1.0,        # anti-rotation nut pocket on top of the bracket foot
    # ---- electronics tray ----------------------------------------------------------------
    "tray_w": 66.0, "tray_y0": -35.0, "tray_y1": -98.0, "tray_t": 2.5,
    "tray_grid": 5.0,
    "tab_x": 24.0, "tab_y": -39.0,
}
# base tab height: tray + tab = M3 length + 0.3, so the M3×8 ends just inside the base bottom
# nut-trap depth = real nut thickness + 0.1 (M2) / 0.2 (M3)
P["m2_nut_t"] = round(P["m2_nut_real_t"] + FIT, 3)
P["m3_nut_t"] = round(P["m3_nut_real_t"] + FIT, 3)
P["tray_z"] = round(P["m3_len"] - P["tray_t"] + 0.3, 2)

# derived heights
Z_DECK_BOT = P["skirt_h"]
Z_DECK_TOP = P["skirt_h"] + P["deck_t"]
Z_TT_BOT = Z_DECK_TOP + P["tt_gap"]
Z_TT_TOP = Z_TT_BOT + P["tt_t"]
Z_AX = Z_TT_TOP + P["axis_h"]
ARM_IN = P["car_arm_x"]
ARM_OUT = ARM_IN + P["car_arm_t"]
BRK_IN = -(ARM_OUT + P["brk_gap"])
BRK_OUT = BRK_IN - P["brk_t"]
PIN_END = BRK_OUT - P["pin_out"]
SGB_IN = ARM_OUT + P["sg_horn_stack"] + P["sg_ear_to_top"]      # SG90 bracket inner face (ears sit here)
SG_TOP = Z_AX + P["sg_shaft_from_end"]                           # upper end of the SG90 case
SG_ZC = SG_TOP - P["sg_len"] / 2


# ===================================================================== helpers
def bx(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), V(min(x0, x1), min(y0, y1), min(z0, z1)))


def cz(r, x, y, z0, z1):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0))


def cx(r, y, z, x0, x1):
    return Part.makeCylinder(r, x1 - x0, V(x0, y, z), V(1, 0, 0))


def cy(r, x, z, y0, y1):
    return Part.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0))


def prism(pts, plane, a0, a1):
    """pts: 2D polygon in `plane` ('xz', 'xy', 'yz'); extruded along the third axis from a0 to a1."""
    def p3(u, v, w):
        return {"xy": V(u, v, w), "xz": V(u, w, v), "yz": V(w, u, v)}[plane]
    poly = [p3(u, v, a0) for u, v in pts]
    face = Part.Face(Part.makePolygon(poly + [poly[0]]))
    d = {"xy": V(0, 0, 1), "xz": V(0, 1, 0), "yz": V(1, 0, 0)}[plane] * (a1 - a0)
    return face.extrude(d)


def hex_nut(af, h, centre, axis):
    """Hex prism (across flats `af`) starting at `centre`, extending `h` along `axis` (a Vector)."""
    r = af / math.sqrt(3)
    pts = [V(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i)), 0) for i in range(6)]
    face = Part.Face(Part.makePolygon(pts + [pts[0]]))
    s = face.extrude(V(0, 0, h))
    rot = App.Rotation(V(0, 0, 1), axis)
    s.Placement = App.Placement(centre, rot)
    return s


def slot_z(cx_, cy_, w, length, along, z0, z1):
    """Stadium slot extruded along Z; `along` is 'x' or 'y'."""
    r, s = w / 2, max(length - w, 0) / 2
    if along == "y":
        body = bx(cx_ - r, cx_ + r, cy_ - s, cy_ + s, z0, z1)
        ends = [cz(r, cx_, cy_ - s, z0, z1), cz(r, cx_, cy_ + s, z0, z1)]
    else:
        body = bx(cx_ - s, cx_ + s, cy_ - r, cy_ + r, z0, z1)
        ends = [cz(r, cx_ - s, cy_, z0, z1), cz(r, cx_ + s, cy_, z0, z1)]
    return body.fuse(ends)


def slot_x(cy_, cz_, w, length, along, x0, x1):
    """Stadium slot extruded along X; `along` is 'y' or 'z'."""
    r, s = w / 2, max(length - w, 0) / 2
    if along == "z":
        body = bx(x0, x1, cy_ - r, cy_ + r, cz_ - s, cz_ + s)
        ends = [cx(r, cy_, cz_ - s, x0, x1), cx(r, cy_, cz_ + s, x0, x1)]
    else:
        body = bx(x0, x1, cy_ - s, cy_ + s, cz_ - r, cz_ + r)
        ends = [cx(r, cy_ - s, cz_, x0, x1), cx(r, cy_ + s, cz_, x0, x1)]
    return body.fuse(ends)


def d_bore(dia, flats, z0, z1):
    c = cz(dia / 2, 0, 0, z0, z1)
    return c.common(bx(-flats / 2, flats / 2, -dia, dia, z0, z1))


def cut_all(shape, tools):
    if not tools:
        return shape
    return shape.cut(Part.makeCompound(tools) if len(tools) > 1 else tools[0])


# ===================================================================== parts
def build_base():
    R, E = P["base_r"], P["engrave"]
    skirt = cz(R, 0, 0, 0, Z_DECK_BOT).cut(cz(R - P["base_wall"], 0, 0, -1, Z_DECK_BOT + 1))
    deck = cz(R, 0, 0, Z_DECK_BOT, Z_DECK_TOP)
    tabs = [bx(s * (P["tab_x"] - 5), s * (P["tab_x"] + 5), -44, -24, 0, P["tray_z"]) for s in (-1, 1)]
    body = skirt.fuse([deck] + tabs)

    tools = []
    tools.append(bx(-P["rear_open_w"] / 2, P["rear_open_w"] / 2, -R - 1, -R + 15, -1, P["rear_open_h"]))
    tools.append(cz(P["deck_shaft_hole"] / 2, 0, 0, Z_DECK_BOT - 1, Z_DECK_TOP + 1))
    # stepper screws: M3 slots + counterbores, adjustable along Y
    ear_y = -P["st_shaft_offset"]
    for s in (-1, 1):
        x = s * P["st_ear_pitch"] / 2
        L = 2 * P["st_slot_adjust"]
        tools.append(slot_z(x, ear_y, P["m3_hole"], P["m3_hole"] + L, "y", Z_DECK_BOT - 1, Z_DECK_TOP + 1))
        tools.append(slot_z(x, ear_y, P["m3_head_d"], P["m3_head_d"] + L, "y", Z_DECK_TOP - P["m3_head_h"], Z_DECK_TOP + 1))
    # pan scale ring (φ −60…+60, long every 10°, short every 5°)
    for a in range(-60, 61, 5):
        L = P["pan_tick_long"] if a % 10 == 0 else P["pan_tick_short"]
        w = 1.0 if a == 0 else P["tick_w"]
        t = bx(-w / 2, w / 2, P["pan_tick_r_out"] - L, P["pan_tick_r_out"], Z_DECK_TOP - E, Z_DECK_TOP + 1)
        t.rotate(V(0, 0, 0), V(0, 0, 1), a)
        tools.append(t)
    # front alignment cross on the skirt
    tools.append(bx(-0.4, 0.4, R - 0.5, R + 1, 4, Z_DECK_BOT - 2))
    tools.append(bx(-5, 5, R - 0.5, R + 1, 12.6, 13.4))
    # pan home pin (blind) at the front, hall sensor pocket + lead slot at the rear
    tools.append(cz(P["pin_hole"] / 2, 0, P["home_pin_r"], Z_DECK_TOP - 4, Z_DECK_TOP + 1))
    hw, hl, hh = P["hall_pocket"]
    hy = -P["hall_r"]
    tools.append(bx(-hw / 2, hw / 2, hy - hl / 2, hy + hl / 2, Z_DECK_TOP - hh, Z_DECK_TOP + 1))
    tools.append(bx(-2.0, 2.0, hy - hl / 2 - 2.0, hy - hl / 2 + 0.2, Z_DECK_BOT - 1, Z_DECK_TOP + 1))
    # tray screws: M3 holes with nut traps from below
    for s in (-1, 1):
        tools.append(cz(P["m3_hole"] / 2, s * P["tab_x"], P["tab_y"], -1, P["tray_z"] + 1))
        tools.append(hex_nut(P["m3_nut_af"], P["m3_nut_t"], V(s * P["tab_x"], P["tab_y"], -0.01), V(0, 0, 1)))
    return cut_all(body, tools).removeSplitter()


def build_turntable():
    E = P["engrave"]
    disc = cz(P["tt_r"], 0, 0, Z_TT_BOT, Z_TT_TOP)
    arm = bx(P["tt_arm_x0"], P["tt_arm_x1"], -P["tt_arm_w"] / 2, P["tt_arm_w"] / 2, Z_TT_BOT, Z_TT_TOP)
    hub_bot = Z_DECK_BOT + P["st_boss_h"] + 0.5
    hub = cz(P["hub_od"] / 2, 0, 0, hub_bot, Z_TT_TOP + 1)
    pointer = prism([(-2, 24), (2, 24), (0, P["pan_tick_r_out"] - 1)], "xy", Z_TT_BOT, Z_TT_BOT + 1.5)
    # left bracket with tilt scale
    brk = bx(BRK_OUT, BRK_IN, -10, 10, Z_TT_TOP - 0.01, Z_AX).fuse(cx(P["brk_r"], 0, Z_AX, BRK_OUT, BRK_IN))
    g_out = [prism([(BRK_OUT - 3.5, Z_TT_TOP), (BRK_OUT + 0.01, Z_TT_TOP), (BRK_OUT + 0.01, Z_TT_TOP + 10)], "xz", s0, s0 + 1.5)
             for s0 in (-10, 8.5)]
    g_in = [prism([(BRK_IN - 0.01, Z_TT_TOP), (BRK_IN + 4, Z_TT_TOP), (BRK_IN - 0.01, Z_TT_TOP + 6)], "xz", s0, s0 + 1.5)
            for s0 in (-10, 8.5)]
    body = disc.fuse([arm, hub, pointer, brk] + g_out + g_in)

    tools = []
    b = d_bore(P["st_shaft_d"] + 2 * P["clr_press"], P["st_shaft_flats"] + 2 * P["clr_press"], hub_bot - 1, Z_TT_TOP + 2)
    lead = Part.makeCone(P["st_shaft_d"] / 2 + 0.6, P["st_shaft_d"] / 2 - 0.2, 1.0, V(0, 0, hub_bot - 0.001))
    tools += [b, lead]
    tools.append(cz(P["pin_hole"] / 2, 0, P["home_pin_r"], Z_TT_BOT - 1, Z_TT_TOP + 1))
    tools.append(cz(P["magnet_d"] / 2, 0, -P["hall_r"], Z_TT_BOT - 0.01, Z_TT_BOT + P["magnet_h"]))
    tools.append(cx(P["pin_d"] / 2 + P["clr_slide"], 0, Z_AX, BRK_OUT - 1, BRK_IN + 1))
    tools.append(cx(P["pin_hole"] / 2, 0, Z_AX - P["tilt_home_r"], BRK_OUT - 1, BRK_IN + 1))
    for t in range(30, 151, 5):
        L = P["tilt_tick_long"] if t % 10 == 0 else P["tilt_tick_short"]
        w = 0.9 if t == 90 else P["tick_w"]
        k = bx(BRK_OUT - 1, BRK_OUT + E, P["tilt_tick_r_out"] - L, P["tilt_tick_r_out"], Z_AX - w / 2, Z_AX + w / 2)
        k.rotate(V(0, 0, Z_AX), V(1, 0, 0), t - 90)
        tools.append(k)
    # SG90 bracket bolts: M2×10 inserted from below, head sunk into the turntable underside
    # (nothing protrudes into the 1 mm gap above the deck); nut sits on top of the bracket foot
    for x, y in sgb_bolts():
        tools.append(cz(P["m2_hole"] / 2, x, y, Z_TT_BOT - 1, Z_TT_TOP + 1))
        tools.append(cz(P["m2_head_d"] / 2, x, y, Z_TT_BOT - 1, Z_TT_BOT + P["m2_head_h"]))
    return cut_all(body, tools).removeSplitter()


def sgb_bolts():
    dy = P["sgb_bolt_dy"]
    return [(SGB_IN - 5.0, -dy), (SGB_IN - 5.0, dy), (SGB_IN + 6.0, -dy), (SGB_IN + 6.0, dy)]


def build_sg90_bracket():
    x0, x1 = SGB_IN, SGB_IN + P["sgb_t"]
    top = SG_TOP + (P["sg_ears"] - P["sg_len"]) / 2 + 3
    plate = bx(x0, x1, -10, 10, Z_TT_TOP, top)
    fx0, fx1 = SGB_IN - 8.5, x1 + 6.0
    foot = bx(fx0, fx1, -10, 10, Z_TT_TOP, Z_TT_TOP + 3)
    gus = []
    for s0 in (-10, 8.5):
        gus.append(prism([(x1 - 0.01, Z_TT_TOP + 3), (fx1, Z_TT_TOP + 3), (x1 - 0.01, Z_TT_TOP + 14)], "xz", s0, s0 + 1.5))
        gus.append(prism([(fx0 + 3, Z_TT_TOP + 3), (x0 + 0.01, Z_TT_TOP + 3), (x0 + 0.01, Z_TT_TOP + 9)], "xz", s0, s0 + 1.5))
    body = plate.fuse([foot] + gus)
    c = P["clr_sg"]
    tools = [bx(x0 - 1, x1 + 1, -P["sg_wid"] / 2 - c, P["sg_wid"] / 2 + c, SG_TOP - P["sg_len_max"] - c, SG_TOP + c)]
    for s in (-1, 1):
        tools.append(slot_x(0, SG_ZC + s * P["sg_slot_ctr"], P["m2_hole"], P["sg_slot_len"], "z", x0 - 1, x1 + 1))
    foot_top = Z_TT_TOP + 3
    for x, y in sgb_bolts():
        tools.append(cz(P["m2_hole"] / 2, x, y, Z_TT_TOP - 1, Z_TT_TOP + 4))
        # flats face ±Y (hex_nut puts corners on ±X) so the nut stays clear of the gussets
        tools.append(hex_nut(P["m2_nut_af"], P["sgb_nut_recess"] + 1, V(x, y, foot_top - P["sgb_nut_recess"]), V(0, 0, 1)))
    return cut_all(body, tools).removeSplitter()


def build_carrier():
    """Built in the carrier frame: origin on the tilt axis, θ = 90°."""
    E = P["engrave"]
    R, F = P["lu_raise"], P["lu_fwd"]
    pf = F - P["lu_d"] / 2 - 0.5                 # back plate front face
    pb = pf - P["car_plate_t"]                   # back plate rear face
    yeb = F - P["lu_d"] / 2 + P["lu_behind"]     # TF-Luna ear back face
    hh = P["car_plate_h"] / 2
    zh = R + P["lu_hole_z"]                      # TF-Luna hole row
    # one plate from the axis region (v1 plate, ties both arms together) up to the raised sensor
    plate = bx(-ARM_IN - 0.5, ARM_IN + 0.5, pb, pf, -hh, R + hh)
    parts = []
    for s in (-1, 1):
        x0, x1 = sorted((s * ARM_IN, s * ARM_OUT))
        parts.append(cx(P["car_arm_r"], 0, 0, x0, x1))
        parts.append(bx(x0, x1, pb, 0, -P["car_arm_r"], P["car_arm_r"]))
        if R or F:
            # side wall on each arm up to the plate top: plate + walls form a stiff U channel
            parts.append(bx(x0, x1, pb, pb + P["car_wall_d"], 0, R + hh))
        parts.append(cy(P["car_boss_d"] / 2, s * P["lu_pitch"] / 2, zh, pf - 0.01, yeb))
    parts.append(slot_x(0, 0, P["horn_bar_w"], 2 * P["horn_bar_r"], "y", ARM_IN, ARM_OUT))   # horn bar
    parts.append(cx(P["pin_d"] / 2, 0, 0, PIN_END, -ARM_OUT + 0.01))
    parts.append(bx(-6, 6, pb, F + 2, R + hh - 0.01, R + hh + 1.5))        # sight rib
    body = plate.fuse(parts)

    ww, wh = P["car_window"]
    # connector / cable window behind the TF-Luna only. The plate at axis height is left solid (v2): it ties
    # both arms together (stiffer frame, no window corners to crack in brittle resin) and pulls the CG toward the axis.
    tools = [bx(-ww / 2, ww / 2, pb - 1, pf + 1, R - wh / 2, R + wh / 2)]
    for s in (-1, 1):
        x = s * P["lu_pitch"] / 2
        tools.append(cy(P["m2_hole"] / 2, x, zh, pb - 1, yeb + 1))
        tools.append(hex_nut(P["m2_nut_af"], luna_nut_depth(), V(x, pb - 0.01, zh), V(0, 1, 0)))
    # tilt pin bore + nut trap on the inner face of the left arm
    tools.append(cx(P["m2_hole"] / 2, 0, 0, PIN_END - 1, -ARM_IN + 1))
    tools.append(hex_nut(P["m2_nut_af"], P["m2_nut_t"], V(-ARM_IN + 0.01, 0, 0), V(-1, 0, 0)))
    tools.append(cx(P["pin_hole"] / 2, 0, -P["tilt_home_r"], -ARM_OUT - 1, -ARM_IN + 1))
    # horn interface on the right arm: screwdriver access + two radial M2 slots
    tools.append(cx(2.75, 0, 0, ARM_IN - 1, ARM_OUT + 1))
    r0, r1 = P["horn_slot_r0"], P["horn_slot_r1"]
    for s in (-1, 1):
        tools.append(slot_x(s * (r0 + r1) / 2, 0, P["m2_hole"], r1 - r0 + P["m2_hole"], "y", ARM_IN - 1, ARM_OUT + 1))
    # boresight cross on the sight rib
    zt = R + hh + 1.5
    tools.append(bx(-0.3, 0.3, pb + 0.5, F + 1.5, zt - E, zt + 1))
    tools.append(bx(-4, 4, F - 4.3, F - 3.7, zt - E, zt + 1))
    return cut_all(body, tools).removeSplitter()


def luna_grip():
    """Ear front face -> carrier rear face (what the TF-Luna M2 screw has to pass)."""
    yeb = -P["lu_d"] / 2 + P["lu_behind"]
    pb = -P["lu_d"] / 2 - 0.5 - P["car_plate_t"]
    return P["lu_ear_t"] + (yeb - pb)


def luna_nut_depth():
    """Rear nut trap: deep enough that the M2 screw fully engages the nut, capped by the plate."""
    need = luna_grip() - P["m2_len"] + P["m2_nut_real_t"] + 0.1
    return min(max(P["m2_nut_t"], need), P["car_plate_t"])


def build_pointer():
    """Tilt pointer, carrier frame. Clamped on the pin end by an M2 screw; rotate to trim, then tighten."""
    x0, x1 = PIN_END - P["ptr_t"], PIN_END
    hub = cx(4.5, 0, 0, x0, x1)
    L = P["ptr_len"]
    bar = prism([(0, -1.2), (L - 2.5, -1.2), (L, 0), (L - 2.5, 1.2), (0, 1.2)], "yz", x0, x1)
    return hub.fuse(bar).cut(cx(P["m2_hole"] / 2, 0, 0, x0 - 1, x1 + 1)).removeSplitter()


def build_tray():
    W, z0 = P["tray_w"], P["tray_z"]
    z1 = z0 + P["tray_t"]
    y0, y1 = P["tray_y0"], P["tray_y1"]
    body = bx(-W / 2, W / 2, y1, y0, z0, z1)
    legs = [bx(-W / 2, -W / 2 + 5, y1, y1 + 6, 0, z0 + 0.01), bx(W / 2 - 5, W / 2, y1, y1 + 6, 0, z0 + 0.01),
            bx(-2.5, 2.5, y1, y1 + 6, 0, z0 + 0.01)]
    body = body.fuse(legs)
    tools = [cz(P["m3_hole"] / 2, s * P["tab_x"], P["tab_y"], -1, z1 + 1) for s in (-1, 1)]
    g = P["tray_grid"]
    nx = int((W - 6) // g)
    for i in range(nx + 1):
        x = -nx * g / 2 + i * g
        y = y0 - 15
        while y > y1 + 8:
            tools.append(cz(P["m2_hole"] / 2, x, y, z0 - 1, z1 + 1))
            y -= g
    return cut_all(body, tools).removeSplitter()


# ===================================================================== reference bodies (not printed)
def ghost_motor():
    yc = -P["st_shaft_offset"]
    body = cz(P["st_body_d"] / 2, 0, yc, Z_DECK_BOT - P["st_body_h"], Z_DECK_BOT)
    ears = bx(-P["st_ear_pitch"] / 2 - 3.5, P["st_ear_pitch"] / 2 + 3.5, yc - 3.5, yc + 3.5, Z_DECK_BOT - 1, Z_DECK_BOT)
    boss = cz(P["st_boss_d"] / 2, 0, 0, Z_DECK_BOT, Z_DECK_BOT + P["st_boss_h"])
    shaft = d_bore(P["st_shaft_d"], P["st_shaft_flats"], Z_DECK_BOT, Z_DECK_BOT + P["st_shaft_len"])
    return body.fuse([ears, boss, shaft])


def ghost_sg90():
    w = P["sg_wid"] / 2
    z0, z1 = SG_TOP - P["sg_len"], SG_TOP
    top_face = SGB_IN - P["sg_ear_to_top"]
    body = bx(SGB_IN, SGB_IN + P["sg_below_ears"], -w, w, z0, z1)
    upper = bx(top_face, SGB_IN, -w, w, z0, z1)
    ears = bx(SGB_IN - 2.5, SGB_IN, -w, w, SG_ZC - P["sg_ears"] / 2, SG_ZC + P["sg_ears"] / 2)
    spline = cx(2.4, 0, Z_AX, ARM_OUT + 0.01, top_face)
    return body.fuse([upper, ears, spline])


def ghost_luna():
    """Carrier frame. Front block (with ears) + narrower housing behind the ears."""
    yeb = -P["lu_d"] / 2 + P["lu_behind"]
    h = P["lu_h"] / 2
    front = bx(-P["lu_w"] / 2, P["lu_w"] / 2, yeb, P["lu_d"] / 2, -h, h)
    core = bx(-P["lu_core_w"] / 2, P["lu_core_w"] / 2, -P["lu_d"] / 2, yeb, -h, h)
    s = front.fuse(core)
    s.translate(V(0, P["lu_fwd"], P["lu_raise"]))
    return s


def luna_beam(kind, length=300.0):
    """Carrier frame. TF-Luna 2° FOV cone (±1°). kind 'centre' = thin beam from the face centre,
    'face' = conservative: the whole 35 x 21.25 front face emits (lens positions UNMEASURED)."""
    y0 = P["lu_fwd"] + P["lu_d"] / 2 + 0.01
    zc = P["lu_raise"]
    g = length * math.tan(math.radians(1.0))
    w, h = (0.5, 0.5) if kind == "centre" else (P["lu_w"] / 2, P["lu_h"] / 2)

    def rect(y, a, b):
        return Part.makePolygon([V(-a, y, zc - b), V(a, y, zc - b), V(a, y, zc + b), V(-a, y, zc + b), V(-a, y, zc - b)])
    return Part.makeLoft([rect(y0, w, h), rect(y0 + length, w + g, h + g)], True)


def rotz(shape, a):
    s = shape.copy()
    s.rotate(V(0, 0, 0), V(0, 0, 1), a)
    return s


def tilted(shape, theta):
    s = shape.copy()
    s.rotate(V(0, 0, 0), V(1, 0, 0), theta - 90)
    s.translate(V(0, 0, Z_AX))
    return s


# ===================================================================== main
def overlap(a, b):
    try:
        return a.common(b).Volume
    except Exception:
        return float("nan")


def main():
    stl = os.path.join(PROJECT, "stl")
    os.makedirs(stl, exist_ok=True)
    name = "gimbal"
    if name in App.listDocuments():
        App.closeDocument(name)
    doc = App.newDocument(name)
    sh = doc.addObject("Spreadsheet::Sheet", "Params")
    sh.set("A1", "name"); sh.set("B1", "value (mm)")
    for row, (k, v) in enumerate(P.items(), start=2):
        sh.set("A%d" % row, k)
        sh.set("B%d" % row, "'" + (", ".join("%g" % x for x in v) if isinstance(v, tuple) else "%g" % v))

    base = build_base()
    tt = build_turntable()
    sgb = build_sg90_bracket()
    car_local = build_carrier()
    ptr_local = build_pointer()
    tray = build_tray()
    car, ptr = tilted(car_local, 90), tilted(ptr_local, 90)

    printed = [("Base", "gimbal_base.stl", base),
               ("Turntable", "gimbal_turntable.stl", tt),
               ("SG90_Bracket", "gimbal_sg90_bracket.stl", sgb),
               ("Carrier", "gimbal_carrier.stl", car),
               ("Tilt_Pointer", "gimbal_tilt_pointer.stl", ptr),
               ("Electronics_Tray", "gimbal_electronics_tray.stl", tray)]
    print("== printable parts ==")
    for obj_name, fname, shape in printed:
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=0.01, AngularDeflection=0.1, Relative=False)
        mesh.write(os.path.join(stl, fname))
        doc.addObject("Part::Feature", obj_name).Shape = shape
        bb = shape.BoundBox
        print("%-17s valid=%s solids=%d  %5.1f x %5.1f x %5.1f  vol=%5.2f ml  -> stl/%s" % (
            obj_name, shape.isValid(), len(shape.Solids), bb.XLength, bb.YLength, bb.ZLength,
            shape.Volume / 1000, fname))

    gm, gs, gl_local = ghost_motor(), ghost_sg90(), ghost_luna()
    for n, s in (("Ghost_28BYJ48", gm), ("Ghost_SG90", gs), ("Ghost_TFLuna", tilted(gl_local, 90))):
        doc.addObject("Part::Feature", n).Shape = s

    print("== interference (mm^3, 0 = clear) ==")
    static = [("base/turntable", base, tt), ("base/motor", base, gm), ("turntable/motor", tt, gm),
              ("turntable/sg90 bracket", tt, sgb), ("sg90 bracket/SG90", sgb, gs), ("base/tray", base, tray),
              ("carrier/TF-Luna", car_local, gl_local), ("carrier/pointer", car_local, ptr_local)]
    for n, a, b in static:
        print("  %-26s %8.3f" % (n, overlap(a, b)))
    worst = 0.0
    moving_local = car_local.fuse([gl_local, ptr_local])
    for th in range(0, 181, 5):
        v = sum(overlap(tilted(moving_local, th), o) for o in (tt, sgb, gs, base))
        worst = max(worst, v)
    print("  tilt θ 0..180 (5° steps) carrier+sensor+pointer vs fixed, worst: %.3f" % worst)
    # beam self-occlusion (CAD θ; firmware θ = 180 − CAD θ). φ ±62.3 = follower overshoot.
    print("== TF-Luna beam vs gimbal (lu_raise %g, lu_fwd %g) ==" % (P["lu_raise"], P["lu_fwd"]))
    for kind in ("centre", "face"):
        beam = luna_beam(kind)
        lim = 0
        for phi in (0, 62.3, -62.3):
            for th in range(90, -1, -1):
                b = tilted(beam, th)
                hit = sum(overlap(b, o) for o in (tt, sgb, gs)) + sum(overlap(rotz(b, phi), o) for o in (base, gm))
                if hit >= 0.01:
                    lim = max(lim, th + 1)
                    break
        up = sum(overlap(tilted(beam, th), o) for th in (120, 150, 153, 160) for o in (tt, sgb, gs))
        print("  %-6s clear for θ >= %d (down %d°)   up θ 120-160 hits %.3f" % (kind, lim, 90 - lim, up))
    print("== fasteners (M2x%g / M3x%g) ==" % (P["m2_len"], P["m3_len"]))
    m2, m3, n2, n3 = P["m2_len"], P["m3_len"], P["m2_nut_real_t"], P["m3_nut_real_t"]
    st_ear_t = 1.0   # UNMEASURED 28BYJ-48 ear thickness
    rows = [
        # name, qty, screw, material clamped before the nut, nut thickness, hard limit past the nut (None = free)
        ("stepper -> base", 2, m3, P["deck_t"] - P["m3_head_h"] + st_ear_t, n3, None),
        ("SG90 bracket -> turntable", 4, m2, P["tt_t"] - P["m2_head_h"] + 3.0 - P["sgb_nut_recess"], n2, None),
        ("tilt pin + pointer", 1, m2, P["ptr_t"] + P["pin_out"] + P["brk_t"] + P["brk_gap"] + P["car_arm_t"] - P["m2_nut_t"], n2, None),
        ("TF-Luna -> carrier", 2, m2, luna_grip() - luna_nut_depth(), n2, None),
        ("SG90 ears -> bracket", 2, m2, P["sgb_t"] + 2.5, n2, None),   # 2.5 = UNMEASURED SG90 ear
    ]
    for n, q, L, grip, nt, _ in rows:
        engaged = min(L - grip, nt)
        print("  %-27s x%d  clamp %.1f  nut engaged %.1f/%.1f  tail past nut %.1f  %s" % (
            n, q, grip, max(engaged, 0), nt, L - grip - nt, "OK" if engaged >= nt - 0.05 else "SHORT"))
    tray_end = P["tray_z"] + P["tray_t"] - m3
    print("  %-27s x2  screw end %.1f mm above base bottom, nut engaged %.1f  %s" % (
        "tray -> base", tray_end, P["m3_nut_t"] - tray_end, "OK" if tray_end >= 0 else "PROTRUDES"))
    print("== key heights ==  deck top %.1f  turntable top %.1f  tilt axis %.1f  overall %.1f" % (
        Z_DECK_TOP, Z_TT_TOP, Z_AX, max(s.BoundBox.ZMax for _, _, s in printed)))

    doc.recompute()
    doc.saveAs(os.path.join(PROJECT, "cad", name + ".FCStd"))
    print("saved cad/%s.FCStd" % name)


if not globals().get("GIMBAL_NO_MAIN"):
    main()
