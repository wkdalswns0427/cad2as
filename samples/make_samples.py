"""Build the sample STEP files (and the shapes used by the tests).

    python samples/make_samples.py
"""
import math
import os
import sys

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_Transform
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool


def box(x, y, z, dx, dy, dz):
    return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape()


def prism(pts, vec):
    poly = BRepBuilderAPI_MakePolygon()
    for p in pts:
        poly.Add(gp_Pnt(*p))
    poly.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(*vec)).Shape()


def cut(a, b):
    return BRepAlgoAPI_Cut(a, b).Shape()


def fuse(a, b):
    return BRepAlgoAPI_Fuse(a, b).Shape()


def move(s, x=0, y=0, z=0):
    t = gp_Trsf()
    t.SetTranslation(gp_Vec(x, y, z))
    return BRepBuilderAPI_Transform(s, t, True).Shape()


def turn(s, p, d, deg):
    t = gp_Trsf()
    t.SetRotation(gp_Ax1(gp_Pnt(*p), gp_Dir(*d)), math.radians(deg))
    return BRepBuilderAPI_Transform(s, t, True).Shape()


def write_step(path, parts):
    doc = TDocStd_Document(TCollection_ExtendedString("sample"))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    for name, shape in parts:
        TDataStd_Name.Set_s(st.AddShape(shape, False), TCollection_ExtendedString(name))
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    w.Transfer(doc, STEPControl_AsIs)
    assert w.Write(path) == IFSelect_RetDone


def mitred_tube(length, size, wall):
    """Square tube along +X on the line y = 0..size, z = 0..size, mitred 45 deg at both ends (outside at y = 0)."""
    def trap(y0, y1, z0, z1):
        pts = [(y0, y0, z0), (length - y0, y0, z0), (length - y1, y1, z0), (y1, y1, z0)]
        return prism(pts, (0, 0, z1 - z0))
    return cut(trap(0, size, 0, size), trap(wall, size - wall, wall, size - wall))


def window_frame(w=1200.0, h=900.0, size=50.0, wall=3.0):
    """Mitred square-tube frame in the XY plane with a centre mullion and two hinge plates."""
    bottom = mitred_tube(w, size, wall)
    top = move(turn(mitred_tube(w, size, wall), (0, 0, 0), (0, 0, 1), 180), w, h, 0)
    right = move(turn(mitred_tube(h, size, wall), (0, 0, 0), (0, 0, 1), 90), w, 0, 0)
    left = move(turn(mitred_tube(h, size, wall), (0, 0, 0), (0, 0, 1), -90), 0, h, 0)
    mull = cut(box(w / 2 - size / 2, size, 0, size, h - 2 * size, size),
               box(w / 2 - size / 2 + wall, size, wall, size - 2 * wall, h - 2 * size, size - 2 * wall))
    hinge = lambda y: box(-5, y, 10, 5, 80, 30)
    return [("Bottom rail", bottom), ("Right stile", right), ("Top rail", top), ("Left stile", left),
            ("Mullion", mull), ("Hinge plate lower", hinge(150)), ("Hinge plate upper", hinge(h - 230))]


def t_joint():
    return [("Base plate", box(0, 0, 0, 300, 150, 10)), ("Web", box(30, 70, 10, 240, 10, 80))]


def lap_joint():
    return [("Lower plate", box(0, 0, 0, 200, 100, 5)), ("Upper plate", box(0, 60, 5, 200, 100, 5))]


def butt_joint():
    return [("Plate A", box(0, 0, 0, 200, 80, 5)), ("Plate B", box(0, 80, 0, 200, 80, 5))]


def outside_corner():
    return [("Plate A", box(0, 0, 0, 200, 80, 5)), ("Plate B", box(0, -5, 5, 200, 5, 60))]


def tube_on_plate():
    outer = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(100, 100, 8), gp_Dir(0, 0, 1)), 30, 90).Shape()
    inner = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(100, 100, 8), gp_Dir(0, 0, 1)), 26, 90).Shape()
    return [("Plate", box(0, 0, 0, 200, 200, 8)), ("Pipe", cut(outer, inner))]


def saddle(chord_r=40.0, branch_r=25.0, wall=4.0):
    """Round branch notched onto a round chord: a closed seam along a space curve."""
    cyl = lambda p, d, r, h: BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p), gp_Dir(*d)), r, h).Shape()
    chord = cut(cyl((0, 0, 0), (1, 0, 0), chord_r, 500), cyl((-1, 0, 0), (1, 0, 0), chord_r - wall, 502))
    branch = cut(cyl((250, 0, 0), (0, 0, 1), branch_r, 200), cyl((250, 0, 0), (0, 0, 1), branch_r - wall, 201))
    return [("Chord", chord), ("Branch", cut(branch, cyl((0, 0, 0), (1, 0, 0), chord_r, 500)))]


def one_body_bracket():
    """Single solid with a concave inside corner."""
    return [("Bracket", fuse(box(0, 0, 0, 200, 100, 8), box(0, 0, 8, 200, 8, 70)))]


def gapped_t(gap=0.3):
    return [("Base plate", box(0, 0, 0, 300, 150, 10)), ("Web", box(30, 70, 10 + gap, 240, 10, 80))]


SAMPLES = {
    "window_frame.step": window_frame,
    "t_joint.step": t_joint,
    "tube_on_plate.step": tube_on_plate,
}


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    for name, fn in SAMPLES.items():
        write_step(os.path.join(here, name), fn())
        print("wrote", name)


if __name__ == "__main__":
    sys.exit(main())
