# Usage: freecadcmd.exe cad/check_travel_interference.py   (parts collision at theta 20-160, phi +/-90)
GIMBAL_NO_MAIN = True
exec(open(r"C:\D\agent\exp_project\cad\build_gimbal.py", encoding="utf-8").read())
base = build_base(); tt = build_turntable(); sgb = build_sg90_bracket()
car = build_carrier(); ptr = build_pointer(); gm, gs, gl = ghost_motor(), ghost_sg90(), ghost_luna()
# the D-shaft turns with the turntable: compare the rotating group with the motor body + boss only
gm_static = cz(P["st_body_d"] / 2, 0, -P["st_shaft_offset"], Z_DECK_BOT - P["st_body_h"], Z_DECK_BOT).fuse(
    cz(P["st_boss_d"] / 2, 0, 0, Z_DECK_BOT, Z_DECK_BOT + P["st_boss_h"]))
def rotz(s, a):
    s = s.copy(); s.rotate(V(0,0,0), V(0,0,1), a); return s
print("== tilt (carrier+sensor+pointer vs turntable/bracket/SG90/base), mm^3 ==")
for th in (20, 22, 24, 25, 26, 27, 28, 30, 150, 152, 153, 154, 156, 158, 160):
    mv = tilted(car, th).fuse([tilted(gl, th), tilted(ptr, th)])
    print("  theta %3d: %8.3f" % (th, sum(overlap(mv, o) for o in (tt, sgb, gs, base))))
print("== pan (rotating: turntable+bracket+SG90+carrier+sensor vs base and motor), mm^3 ==")
for th in (30, 90, 150):
    upper = tt.fuse([sgb, gs, tilted(car, th), tilted(gl, th), tilted(ptr, th)])
    for a in (-90, -62.3, -60, 0, 60, 62.3, 90):
        u = rotz(upper, a)
        print("  theta %3d phi %6.1f: base %7.3f motor %7.3f" % (th, a, overlap(u, base), overlap(u, gm_static)))
# tilt-axis vs scale: where does the pointer sit at 153
