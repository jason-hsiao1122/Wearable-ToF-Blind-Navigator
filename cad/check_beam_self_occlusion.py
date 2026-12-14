# Usage: freecadcmd.exe cad/check_beam_self_occlusion.py   (smallest theta where the TF-Luna beam clears the gimbal)
# Uses the carrier offsets in build_gimbal.py (lu_raise / lu_fwd). Set both to 0 to see the printed v1 carrier.
GIMBAL_NO_MAIN = True
exec(open(r"C:\D\agent\exp_project\cad\build_gimbal.py", encoding="utf-8").read())
base = build_base(); tt = build_turntable(); sgb = build_sg90_bracket(); gm, gs = ghost_motor(), ghost_sg90()
print("lu_raise %.1f lu_fwd %.1f  tt_r %.1f base_r %.1f Z_AX %.1f" % (P["lu_raise"], P["lu_fwd"], P["tt_r"], P["base_r"], Z_AX))
for name in ("centre", "face"):
    beam = luna_beam(name)
    for phi in (0, 62.3, -62.3):
        clear_from = None
        for th in range(0, 91):
            b = tilted(beam, th); br = rotz(b, phi)
            hit = overlap(b, tt) + overlap(b, sgb) + overlap(b, gs) + overlap(br, base) + overlap(br, gm)
            if hit < 0.01 and clear_from is None: clear_from = th
            if hit >= 0.01: clear_from = None
        print("%-6s phi %5.1f: beam clear of the gimbal for theta >= %s" % (name, phi, clear_from))
