# Usage: freecadcmd.exe cad/check_carrier_v2.py
#   Sweeps the v2 carrier (TF-Luna raised by lu_raise, forward by lu_fwd) and reports, per variant:
#   beam self-occlusion limit (down), beam up to θ 160, tilt collision-free range, pan collisions,
#   how far the moving parts reach behind the pan axis, and the carrier mass / CG offset.
#   Variants: env CARRIER_VARIANTS="30,0;35,0;40,0" (raise,fwd). θ is CAD (θ > 90 = up).
import os
GIMBAL_NO_MAIN = True
exec(open(r"C:\D\agent\exp_project\cad\build_gimbal.py", encoding="utf-8").read())

RESIN_G_PER_ML = 1.15     # standard resin, approximate
LUNA_G = 5.0              # TF-Luna <5 g (datasheet)

base = build_base(); tt = build_turntable(); sgb = build_sg90_bracket()
gm, gs = ghost_motor(), ghost_sg90()
# static part of the motor for the pan check (the shaft turns with the turntable, so leave it out)
gm_static = cz(P["st_body_d"] / 2, 0, -P["st_shaft_offset"], Z_DECK_BOT - P["st_body_h"], Z_DECK_BOT).fuse(
    cz(P["st_boss_d"] / 2, 0, 0, Z_DECK_BOT, Z_DECK_BOT + P["st_boss_h"]))
ptr = build_pointer()
fixed_tilt = (tt, sgb, gs, base)


def com(shape):
    t = V(0, 0, 0)
    for so in shape.Solids:
        t = t + so.CenterOfMass * so.Volume
    return t * (1.0 / shape.Volume)


def hits(shape, others):
    bb = shape.BoundBox
    v = 0.0
    for o in others:
        if bb.intersect(o.BoundBox):
            v += overlap(shape, o)
    return v


def beam_hit(beam_local, th, phi):
    b = tilted(beam_local, th)
    return hits(b, (tt, sgb, gs)) + hits(rotz(b, phi), (base, gm))


def beam_down_limit(beam_local, phis):
    """Smallest θ (1° steps) such that every θ from there to 90 is clear, worst over phis."""
    worst = 0
    for phi in phis:
        lim = 90
        for th in range(90, -1, -1):
            if beam_hit(beam_local, th, phi) >= 0.01:
                break
            lim = th
        worst = max(worst, lim)
    return worst


def run(raise_, fwd):
    P["lu_raise"], P["lu_fwd"] = raise_, fwd
    car = build_carrier(); gl = ghost_luna()
    moving = car.fuse([gl, ptr])
    phis = (0, 62.3, -62.3)
    thin, face = luna_beam("centre"), luna_beam("face")
    d_thin, d_face = beam_down_limit(thin, phis), beam_down_limit(face, phis)
    up = max(beam_hit(face, th, phi) for th in range(95, 161, 5) for phi in phis)
    # tilt collision-free range around 90
    lo = hi = 90
    for th in range(89, -1, -1):
        if hits(tilted(moving, th), fixed_tilt) > 0.001:
            break
        lo = th
    for th in range(91, 181):
        if hits(tilted(moving, th), fixed_tilt) > 0.001:
            break
        hi = th
    # pan: whole rotating group vs base + motor
    pan = 0.0
    for th in (lo, 30, 90, 150, min(hi, 160)):
        upper = tt.fuse([sgb, gs, tilted(moving, th)])
        for a in (-90, -62.3, 0, 62.3, 90):
            pan += hits(rotz(upper, a), (base, gm_static))
    # rear reach of the moving tilt group (φ 0, θ 27..153): most negative y, and z there
    rear = min(tilted(moving, th).BoundBox.YMin for th in range(27, 154, 3))
    top = max(tilted(moving, th).BoundBox.ZMax for th in range(27, 154, 3))
    m_car = car.Volume / 1000 * RESIN_G_PER_ML
    cg = com(car) * (m_car) + com(gl) * LUNA_G
    cg = cg * (1.0 / (m_car + LUNA_G))
    r_cg = math.hypot(cg.y, cg.z)
    print("raise %2g fwd %2g | beam clear down to θ %2d (thin) / %2d (face) | beam up 95-160 hit %.3f | "
          "tilt free θ %d..%d | pan hit %.3f | rear reach y %.1f | top z %.1f | carrier %.1f g + Luna, CG %.1f mm off axis "
          "(gravity %.3f kg·cm)" % (raise_, fwd, d_thin, d_face, up, lo, hi, pan, rear, top, m_car, r_cg,
                                     (m_car + LUNA_G) / 1000 * r_cg / 10))


# reference: whole v1 rotating assembly behind the pan axis at φ ±62.3 (what already sweeps back today)
P["lu_raise"], P["lu_fwd"] = 0.0, 0.0
v1_up = tt.fuse([sgb, gs, tilted(build_carrier().fuse([ghost_luna(), ptr]), 90)])
print("v1 reference: rotating group min y over φ ±62.3 = %.1f (base rear edge y = %.1f)" % (
    min(rotz(v1_up, a).BoundBox.YMin for a in (-62.3, -30, 0, 30, 62.3)), -P["base_r"]))
for item in os.environ.get("CARRIER_VARIANTS", "0,0;30,0").split(";"):
    r, f = (float(x) for x in item.split(","))
    run(r, f)
