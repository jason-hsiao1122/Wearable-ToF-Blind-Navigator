"""Lay the gimbal parts flat on Phrozen Sonic Mini 8K plates (165 x 72 mm) -> one STL per plate.

Run:  python cad/layout_gimbal_plate.py [plate ...]   (after freecadcmd cad/build_gimbal.py; no args = all plates)
Out:  stl/gimbal_plate1.stl, stl/gimbal_plate2.stl, stl/gimbal_plate3_carrier_v2.stl

v2 (2026-12-05): only the carrier changed (TF-Luna raised for beam clearance). Reprint it alone with
`python cad/layout_gimbal_plate.py gimbal_plate3_carrier_v2`. plate1/plate2 STLs in stl/ are still the
printed v1 plates; re-running them now would put the v2 carrier on plate1.

Every part lies on its lowest-height side (as flat as it goes). Base (79 x 70)
and turntable (78 x 60.5) cannot share the 165 mm plate with anything else
laid flat, so the parts go on two plates. Electronics tray is left out for now.
Each part sits at z = 0; ChiTuBox adds lift + supports. Rotations are proper
(det +1), so triangle winding and normals stay valid.
Base lies on its flat deck top (user, 2026-11-18), so the pan scale faces the plate. Tilt sector
(turntable bracket) and horn face (carrier arm) face sideways.
"""
import os
import numpy as np
from merge_coupons_plate import read, write, STL

PLATE_X, PLATE_Y, PLATE_Z = 165.0, 72.0, 180.0
MARGIN = 1.0     # keep from the plate edge (base is 70 wide on a 72 plate)
GAP = 5.0        # between parts, room for support bases

# new = R @ old ; rows give plate X, Y, Z in part axes
I3 = np.eye(3)
FLIP_Z90 = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])        # upside down (flat deck top on plate), part Y along plate X
SIDE_Y_DOWN_ROT = np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]])  # part -Y down, long Z along plate X
SIDE_X_DOWN = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]])       # part -X down (thin pointer flat)
FRONT_DOWN = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])       # part +Y (front) down, long Z along plate X

# plate -> columns along plate X; parts in one column are stacked along Y
PLATES = {
    "gimbal_plate1": [
        [("gimbal_base", FLIP_Z90)],                   # flat deck down (pan scale faces plate), h 29
        [("gimbal_carrier", I3),                       # as assembled, h 27.5
         ("gimbal_sg90_bracket", SIDE_Y_DOWN_ROT)],    # on its side, h 20
    ],
    "gimbal_plate2": [
        [("gimbal_turntable", I3)],                    # as assembled, tilt scale sideways, h 51
        [("gimbal_tilt_pointer", SIDE_X_DOWN)],        # flat, h 2
    ],
    "gimbal_plate3_carrier_v2": [
        [("gimbal_carrier", FRONT_DOWN)],              # laid flat (lowest, h 36): TF-Luna side toward the
                                                       # plate, rear nut traps open upward (no suction cups)
    ],
}


def layout(plate, columns):
    placed = []
    for col in columns:
        items = []
        for name, R in col:
            assert round(np.linalg.det(R)) == 1, name
            t = read(os.path.join(STL, name + ".stl")) @ R.T
            v = t.reshape(-1, 3)
            items.append((name, t - v.min(0), v.max(0) - v.min(0)))
        placed.append(items)

    widths = [max(s[0] for _, _, s in col) for col in placed]
    total_x = sum(widths) + GAP * (len(widths) - 1)
    if total_x > PLATE_X - 2 * MARGIN:
        raise SystemExit("%s too wide: %.1f mm" % (plate, total_x))

    out, boxes, x = [], [], -total_x / 2
    for col, w in zip(placed, widths):
        col_y = sum(s[1] for _, _, s in col) + GAP * (len(col) - 1)
        if col_y > PLATE_Y - 2 * MARGIN:
            raise SystemExit("%s column too deep: %.1f mm" % (plate, col_y))
        y = -col_y / 2
        for name, t, s in col:
            if s[2] > PLATE_Z:
                raise SystemExit(name + " too tall")
            off = np.array([x + (w - s[0]) / 2, y, 0.0])
            out.append(t + off)
            boxes.append((name, off, off + s))
            y += s[1] + GAP
        x += w + GAP

    tris = np.concatenate(out)
    path = os.path.join(STL, plate + ".stl")
    write(path, tris)
    print("%s  (usable %.0f x %.0f)" % (plate, PLATE_X - 2 * MARGIN, PLATE_Y - 2 * MARGIN))
    for name, lo, hi in boxes:
        print("  %-26s x %6.1f..%6.1f  y %5.1f..%5.1f  z 0..%5.1f" % (name, lo[0], hi[0], lo[1], hi[1], hi[2]))
    v = tris.reshape(-1, 3)
    print("  group %s  triangles %d  -> %s" % ((v.max(0) - v.min(0)).round(1), len(tris), os.path.normpath(path)))


def main():
    import sys
    names = sys.argv[1:] or list(PLATES)
    for plate in names:
        layout(plate, PLATES[plate])


if __name__ == "__main__":
    main()
