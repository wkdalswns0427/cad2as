"""CAD import and geometry queries (STEP / IGES / BREP through OpenCASCADE)."""

from __future__ import annotations

import hashlib
import os
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial import cKDTree
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d
from OCP.GCPnts import GCPnts_AbscissaPoint, GCPnts_TangentialDeflection
from OCP.GeomAbs import (GeomAbs_Circle, GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Line,
                         GeomAbs_Plane, GeomAbs_Sphere, GeomAbs_Torus)
from OCP.gp import gp_Pnt, gp_Pnt2d, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.IGESControl import IGESControl_Reader
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.ShapeAnalysis import ShapeAnalysis_Surface
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_ON, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Shape
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.XCAFDoc import XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_DocumentTool

from .geom import unit

try:  # keep the kernel's progress chatter off the console
    from OCP.Message import Message, Message_Alarm
    for _pr in Message.DefaultMessenger_s().Printers():
        _pr.SetTraceLevel(Message_Alarm)
except Exception:  # pragma: no cover - cosmetic only
    pass

CAD_TYPES = (".step", ".stp", ".iges", ".igs", ".brep", ".brp")
INVENTOR_TYPES = (".ipt", ".iam", ".ipn", ".idw", ".ipx", ".ipj")


class CadError(Exception):
    """A problem with the drawing that the user can act on."""


def _xyz(p) -> np.ndarray:
    return np.array([p.X(), p.Y(), p.Z()])


@dataclass
class Face:
    id: int
    solid: int
    shape: object
    kind: str
    sign: float                     # +1/-1: turns the surface normal outward
    lo: np.ndarray
    hi: np.ndarray
    edges: list = field(default_factory=list)
    _adaptor: object = None
    _cls: object = None
    _sas: object = None
    _plane: tuple = None

    @property
    def adaptor(self):
        if self._adaptor is None:
            self._adaptor = BRepAdaptor_Surface(self.shape)
        return self._adaptor

    def plane(self):
        """(origin, x, y, outward normal) for planar faces."""
        if self._plane is None:
            pl = self.adaptor.Plane()
            x, y = _xyz(pl.XAxis().Direction()), _xyz(pl.YAxis().Direction())
            self._plane = (_xyz(pl.Location()), x, y, np.cross(x, y) * self.sign)
        return self._plane

    def project(self, P):
        """Closest point on the underlying surface: (distance, u, v, point)."""
        if self.kind == "plane":
            o, x, y, n = self.plane()
            d = P - o
            u, v, h = float(d @ x), float(d @ y), float(d @ n)
            return abs(h), u, v, P - h * n
        if self._sas is None:
            self._sas = ShapeAnalysis_Surface(BRep_Tool.Surface_s(self.shape))
        uv = self._sas.ValueOfUV(gp_Pnt(*map(float, P)), 1e-4)
        Q = _xyz(self._sas.Value(uv.X(), uv.Y()))
        return float(np.linalg.norm(P - Q)), uv.X(), uv.Y(), Q

    def contains_uv(self, u, v, tol=1e-3) -> str:
        if self._cls is None:
            self._cls = BRepTopAdaptor_FClass2d(self.shape, tol)
        s = self._cls.Perform(gp_Pnt2d(u, v))
        return "in" if s == TopAbs_IN else "on" if s == TopAbs_ON else "out"

    def normal(self, u, v) -> np.ndarray:
        """Outward unit normal."""
        if self.kind == "plane":
            return self.plane()[3]
        p, du, dv = gp_Pnt(), gp_Vec(), gp_Vec()
        self.adaptor.D1(u, v, p, du, dv)
        n = np.cross(_xyz(du), _xyz(dv))
        if np.linalg.norm(n) < 1e-12:
            raise CadError("degenerate surface normal")
        return unit(n) * self.sign


@dataclass
class Edge:
    id: int
    solid: int
    shape: object
    kind: str                       # line, circle or curve
    length: float
    u0: float
    u1: float
    faces: tuple                    # ids of the one or two faces of its own solid
    poly: np.ndarray
    closed: bool
    hidden: bool = False            # seam line on a closed surface, not a real edge
    _curve: object = None
    _table: tuple = None

    @property
    def curve(self):
        if self._curve is None:
            self._curve = BRepAdaptor_Curve(self.shape)
        return self._curve

    def u_at(self, s: float) -> float:
        """Curve parameter at arc length s from the start."""
        s = float(np.clip(s, 0.0, self.length))
        if self.kind in ("line", "circle"):
            return self.u0 + (self.u1 - self.u0) * (s / self.length)
        if self._table is None:         # arc length against curve parameter, once per edge
            us = np.linspace(self.u0, self.u1, 257)
            p, v = gp_Pnt(), gp_Vec()
            sp = []
            for u in us:
                self.curve.D1(float(u), p, v)
                sp.append(v.Magnitude())
            sp = np.array(sp)
            cum = np.concatenate([[0.0], np.cumsum((sp[1:] + sp[:-1]) / 2 * np.diff(us))])
            self._table = (cum * self.length / max(cum[-1], 1e-12), us)
        return float(np.interp(s, *self._table))

    def at(self, s: float):
        """(point, unit tangent) at arc length s."""
        p, v = gp_Pnt(), gp_Vec()
        self.curve.D1(self.u_at(s), p, v)
        t = _xyz(v)
        if np.linalg.norm(t) < 1e-12:  # rare: zero derivative at an end
            h = min(1e-3, self.length * 1e-3)
            s2 = s + h if s + h <= self.length else s - h
            q = gp_Pnt()
            self.curve.D0(self.u_at(s2), q)
            t = (_xyz(q) - _xyz(p)) * (1 if s2 > s else -1)
        return _xyz(p), unit(t)

    def circle(self):
        c = self.curve.Circle()
        return _xyz(c.Location()), _xyz(c.Axis().Direction()), c.Radius()


@dataclass
class Solid:
    id: int
    name: str
    shape: object
    color: tuple
    faces: list = field(default_factory=list)
    edges: list = field(default_factory=list)
    lo: np.ndarray = None
    hi: np.ndarray = None
    volume: float = 0.0
    surface: bool = False           # open shell: shown and avoided, but not searched for joints


class Model:
    """A loaded drawing: solids, faces, edges, a display mesh and geometry queries."""

    def __init__(self, path: str, shapes: list, scale_note: str = ""):
        self.path = path
        self.name = os.path.basename(path)
        self.sha = file_sha(path) if os.path.exists(path) else ""
        self.solids: list[Solid] = []
        self.faces: list[Face] = []
        self.edges: list[Edge] = []
        self.note = scale_note
        for name, shape, color in shapes:
            self._add(name, shape, color)
        if not self.solids:
            raise CadError("No 3D bodies found in this file. Export the 3D part or assembly, not the 2D drawing sheet.")
        self._finish()

    # ---- building ------------------------------------------------------
    def _add(self, name, shape, color):
        exp = TopExp_Explorer(shape, TopAbs_SOLID)
        parts = []
        while exp.More():
            parts.append((TopoDS.Solid_s(exp.Current()), False))
            exp.Next()
        exp = TopExp_Explorer(shape, TopAbs_SHELL, TopAbs_SOLID)  # shells that belong to no solid
        while exp.More():
            sh = TopoDS.Shell_s(exp.Current())
            if sh.Closed() or BRep_Tool.IsClosed_s(sh):
                parts.append((BRepBuilderAPI_MakeSolid(sh).Solid(), False))
            else:
                parts.append((sh, True))
            exp.Next()
        for k, (sh, is_surface) in enumerate(parts):
            label = name if len(parts) == 1 else f"{name} ({k + 1})"
            self._add_solid(label, sh, color, is_surface)

    def _add_solid(self, name, shape, color, is_surface=False):
        sid = len(self.solids)
        flip, vol = 1.0, 0.0
        if not is_surface:
            props = GProp_GProps()
            BRepGProp.VolumeProperties_s(shape, props)
            vol = abs(props.Mass())
            flip = -1.0 if props.Mass() < 0 else 1.0
        sol = Solid(sid, name, shape, color, volume=vol, surface=is_surface)
        fmap = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
        for i in range(1, fmap.Extent() + 1):
            f = TopoDS.Face_s(fmap.FindKey(i))
            ad = BRepAdaptor_Surface(f)
            kind = {GeomAbs_Plane: "plane", GeomAbs_Cylinder: "cylinder", GeomAbs_Cone: "cone",
                    GeomAbs_Sphere: "sphere", GeomAbs_Torus: "torus"}.get(ad.GetType(), "surface")
            sign = (-1.0 if f.Orientation() == TopAbs_REVERSED else 1.0) * flip
            face = Face(len(self.faces), sid, f, kind, sign, None, None, _adaptor=ad)
            self.faces.append(face)
            sol.faces.append(face.id)
        emap = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(shape, TopAbs_EDGE, emap)
        edge_faces, hidden_edges = {}, set()
        for fid in sol.faces:  # exploring faces is far quicker than OCP's ancestor lists
            f = self.faces[fid].shape
            x = TopExp_Explorer(f, TopAbs_EDGE)
            while x.More():
                e = TopoDS.Edge_s(x.Current())
                k = emap.FindIndex(e)
                lst = edge_faces.setdefault(k, [])
                if fid in lst:
                    hidden_edges.add(k)
                else:
                    lst.append(fid)
                x.Next()
        for i in range(1, emap.Extent() + 1):
            e = TopoDS.Edge_s(emap.FindKey(i))
            if BRep_Tool.Degenerated_s(e):
                continue
            fids, hidden = edge_faces.get(i, []), i in hidden_edges
            c = BRepAdaptor_Curve(e)
            u0, u1 = c.FirstParameter(), c.LastParameter()
            if not (np.isfinite(u0) and np.isfinite(u1)):
                continue
            try:
                length = GCPnts_AbscissaPoint.Length_s(c)
            except Exception:
                continue
            if length < 1e-4:
                continue
            kind = {GeomAbs_Line: "line", GeomAbs_Circle: "circle"}.get(c.GetType(), "curve")
            if kind == "line":
                poly = np.array([_xyz(c.Value(u0)), _xyz(c.Value(u1))])
            else:
                d = GCPnts_TangentialDeflection(c, 0.12, 0.05)
                poly = np.array([_xyz(d.Value(j)) for j in range(1, d.NbPoints() + 1)])
            closed = bool(np.linalg.norm(poly[0] - poly[-1]) < 1e-4 and length > 1e-2)
            edge = Edge(len(self.edges), sid, e, kind, float(length), u0, u1, tuple(fids), poly, closed,
                        hidden, _curve=c)
            self.edges.append(edge)
            sol.edges.append(edge.id)
            for fid in fids:
                self.faces[fid].edges.append(edge.id)
        sol.lo, sol.hi = _bbox(shape)
        self.solids.append(sol)

    def _finish(self):
        self._set_bounds()
        self._mesh()
        self._set_bounds()
        self.face_lo = np.array([f.lo for f in self.faces])
        self.face_hi = np.array([f.hi for f in self.faces])
        self.face_solid = np.array([f.solid for f in self.faces])
        a, b, eid = [], [], []
        for e in self.edges:
            if e.hidden:
                continue
            a.append(e.poly[:-1])
            b.append(e.poly[1:])
            eid.append(np.full(len(e.poly) - 1, e.id))
        self.seg_a = np.concatenate(a) if a else np.zeros((0, 3))
        self.seg_b = np.concatenate(b) if b else np.zeros((0, 3))
        self.seg_edge = np.concatenate(eid) if eid else np.zeros(0, int)
        self.seg_solid = np.array([self.edges[i].solid for i in self.seg_edge], int)
        self.seg_lo, self.seg_hi = np.minimum(self.seg_a, self.seg_b), np.maximum(self.seg_a, self.seg_b)
        half = np.linalg.norm(self.seg_b - self.seg_a, axis=1) / 2
        self._seg_long = np.nonzero(half > 30.0)[0]
        self._seg_short = np.nonzero(half <= 30.0)[0]
        mid = (self.seg_a + self.seg_b) / 2
        self._seg_tree = cKDTree(mid[self._seg_short]) if len(self._seg_short) else None

    def _set_bounds(self):
        self.lo = np.min([s.lo for s in self.solids], axis=0)
        self.hi = np.max([s.hi for s in self.solids], axis=0)
        self.diag = float(np.linalg.norm(self.hi - self.lo))

    def _mesh(self):
        defl = float(np.clip(self.diag / 4000.0, 0.02, 0.4))
        for s in self.solids:
            size = float(np.linalg.norm(s.hi - s.lo))
            BRepMesh_IncrementalMesh(s.shape, min(defl, max(size / 400.0, 0.01)), False, 0.25, True)
        self.meshes = []
        for s in self.solids:
            V, N, F, ranges = [], [], [], []
            base = ntri = 0
            for fid in s.faces:
                face = self.faces[fid]
                loc = TopLoc_Location()
                tri = BRep_Tool.Triangulation_s(face.shape, loc)
                if tri is None:
                    face.lo, face.hi = _bbox(face.shape)
                    continue
                tr = loc.Transformation()
                M = np.array([[tr.Value(r, c) for c in range(1, 5)] for r in range(1, 4)])
                raw = [tri.Node(i) for i in range(1, tri.NbNodes() + 1)]
                pts = np.array([(p.X(), p.Y(), p.Z()) for p in raw]) @ M[:, :3].T + M[:, 3]
                idx = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)], int).reshape(-1, 3) - 1
                pad = 0.0 if face.kind == "plane" else 2 * tri.Deflection() + 0.05
                face.lo, face.hi = pts.min(0) - pad, pts.max(0) + pad
                if face.sign < 0:
                    idx = idx[:, [0, 2, 1]]
                fn = np.cross(pts[idx[:, 1]] - pts[idx[:, 0]], pts[idx[:, 2]] - pts[idx[:, 0]])
                vn = np.zeros_like(pts)
                for k in range(3):
                    np.add.at(vn, idx[:, k], fn)
                ln = np.linalg.norm(vn, axis=1, keepdims=True)
                vn = np.divide(vn, ln, out=np.zeros_like(vn), where=ln > 0)
                ranges.append((fid, ntri * 3, len(idx) * 3))
                V.append(pts)
                N.append(vn)
                F.append(idx + base)
                base += len(pts)
                ntri += len(idx)
            if V:
                VV = np.concatenate(V)
                s.lo, s.hi = VV.min(0), VV.max(0)
                self.meshes.append((VV, np.concatenate(N), np.concatenate(F), ranges))
            else:
                self.meshes.append((np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3), int), []))

    # ---- queries -------------------------------------------------------
    def triangles(self, solids=None) -> np.ndarray:
        """(N, 3, 3) triangle corners of the chosen solids."""
        out = []
        for s in self.solids:
            if solids is not None and s.id not in solids:
                continue
            V, _, F, _ = self.meshes[s.id]
            if len(F):
                out.append(V[F])
        return np.concatenate(out) if out else np.zeros((0, 3, 3))

    def near_faces(self, P, tol, skip_solid=None, solids=None):
        """Faces passing within tol of P: list of (face, distance, u, v, where)."""
        m = np.all((P >= self.face_lo - tol) & (P <= self.face_hi + tol), axis=1)
        out = []
        for fid in np.nonzero(m)[0]:
            f = self.faces[fid]
            if f.solid == skip_solid or (solids is not None and f.solid not in solids):
                continue
            d, u, v, _ = f.project(P)
            if d > tol:
                continue
            w = f.contains_uv(u, v)
            if w != "out":
                out.append((f, d, u, v, w))
        return out

    def near_edges(self, P, tol, skip_solid=None, solids=None):
        """Edges passing within tol of P: list of (edge, distance, arc length)."""
        idx = self._seg_long
        if self._seg_tree is not None:
            idx = np.concatenate([idx, self._seg_short[self._seg_tree.query_ball_point(P, tol + 30.0)]]).astype(int)
        if not len(idx):
            return []
        a = self.seg_a[idx]
        d = self.seg_b[idx] - a
        l2 = np.einsum("ij,ij->i", d, d)
        t = np.clip(np.einsum("ij,ij->i", P - a, d) / np.where(l2 > 0, l2, 1), 0, 1)
        q = a + d * t[:, None]
        dist = np.linalg.norm(P - q, axis=1)
        hit = np.nonzero(dist <= tol)[0]
        best = {}
        for k in hit:
            s = self.seg_solid[idx[k]]
            if s == skip_solid or (solids is not None and s not in solids):
                continue
            e = int(self.seg_edge[idx[k]])
            if e not in best or dist[k] < best[e][0]:
                best[e] = (float(dist[k]), q[k])
        return [(self.edges[e], d0, self.arc_length_of(self.edges[e], q0)) for e, (d0, q0) in best.items()]

    def crossings(self, e: Edge, tol, solids) -> np.ndarray:
        """Arc lengths on e where edges of other bodies cross it (not those running along it)."""
        if not len(self.seg_a):
            return np.zeros(0)
        lo, hi = e.poly.min(0) - tol, e.poly.max(0) + tol
        m = np.all((self.seg_hi >= lo) & (self.seg_lo <= hi), axis=1) & (self.seg_solid != e.solid)
        idx = np.nonzero(m)[0]
        if solids is not None:
            idx = idx[np.isin(self.seg_solid[idx], list(solids))]
        if not len(idx):
            return np.zeros(0)
        p1, d1 = e.poly[:-1, None], np.diff(e.poly, axis=0)[:, None]          # (K, 1, 3)
        p2, d2 = self.seg_a[idx][None], (self.seg_b[idx] - self.seg_a[idx])[None]   # (1, M, 3)
        dot = lambda x, y: np.einsum("...i,...i->...", x, y)
        r = p1 - p2
        a, b, c, f = dot(d1, d1), dot(d1, d2), dot(d1, r), dot(d2, r)
        ee = dot(d2, d2)
        den = a * ee - b * b
        s = np.clip(np.where(den > 1e-9, (b * f - c * ee) / np.where(den > 1e-9, den, 1), 0.0), 0, 1)
        t = np.clip((b * s + f) / np.where(ee > 0, ee, 1), 0, 1)
        s = np.clip((b * t - c) / np.where(a > 0, a, 1), 0, 1)
        gap = np.linalg.norm(p1 + d1 * s[..., None] - p2 - d2 * t[..., None], axis=-1)
        cosang = np.abs(b) / np.sqrt(np.maximum(a * ee, 1e-18))
        hit = (gap <= 1.5 * tol + 0.05) & (cosang < 0.99)
        if not hit.any():
            return np.zeros(0)
        L = np.linalg.norm(d1[:, 0], axis=1)
        start = np.concatenate([[0.0], np.cumsum(L)])
        k, j = np.nonzero(hit)
        x = (start[k] + s[k, j] * L[k]) * e.length / max(start[-1], 1e-12)
        return np.unique(np.round(x, 2))

    @staticmethod
    def arc_length_of(edge: Edge, P) -> float:
        """Arc length along the edge of the point closest to P."""
        poly = edge.poly
        d = np.diff(poly, axis=0)
        L = np.linalg.norm(d, axis=1)
        l2 = np.where(L > 0, L * L, 1)
        t = np.clip(np.einsum("ij,ij->i", P - poly[:-1], d) / l2, 0, 1)
        q = poly[:-1] + d * t[:, None]
        k = int(np.argmin(np.linalg.norm(q - P, axis=1)))
        s = L[:k].sum() + t[k] * L[k]
        return float(s * edge.length / max(L.sum(), 1e-12))

    def edge_signature(self, e: Edge) -> dict:
        """Geometry that identifies an edge again after the drawing is re-exported."""
        return {"mid": e.at(e.length / 2)[0].round(4).tolist(), "len": round(e.length, 4),
                "solid": self.solids[e.solid].name}

    def find_edge(self, sig: dict, tol: float = 0.05):
        """Edge matching a stored signature, or None."""
        mid, ln = np.array(sig["mid"], float), float(sig["len"])
        best = None
        for e in self.edges:
            if e.hidden or abs(e.length - ln) > tol:
                continue
            d = float(np.linalg.norm(e.at(e.length / 2)[0] - mid))
            if d <= tol:
                rank = (self.solids[e.solid].name != sig.get("solid"), d)
                if best is None or rank < best[0]:
                    best = (rank, e)
        return None if best is None else best[1]


def _bbox(shape):
    b = Bnd_Box()
    BRepBndLib.Add_s(shape, b, False)
    if b.IsVoid():
        return np.zeros(3), np.zeros(3)
    x0, y0, z0, x1, y1, z1 = b.Get()
    return np.array([x0, y0, z0]), np.array([x1, y1, z1])


def file_sha(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


# ---- readers -----------------------------------------------------------

def _label_name(label) -> str:
    a = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), a):
        return a.Get().ToExtString()
    return ""


def _read_step(path: str) -> list:
    doc = TDocStd_Document(TCollection_ExtendedString("cad2as"))
    rd = STEPCAFControl_Reader()
    rd.SetNameMode(True)
    rd.SetColorMode(True)
    if rd.ReadFile(path) != IFSelect_RetDone:
        raise CadError("This STEP file could not be read. Try exporting it again as STEP AP214 or AP242.")
    if not rd.Transfer(doc):
        raise CadError("The STEP file was read but contains no usable geometry.")
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    out = []

    def color_of(*labels):
        for lab in labels:
            for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
                c = Quantity_Color()
                if lab is not None and ct.GetColor_s(lab, kind, c):
                    v = c.Values(Quantity_TOC_sRGB)
                    return tuple(round(float(x), 3) for x in v)
        return None

    def walk(label, loc, inherited):
        ref, name = label, _label_name(label)
        if st.IsReference_s(label):
            ref = TDF_Label()
            st.GetReferredShape_s(label, ref)
            loc = loc.Multiplied(st.GetLocation_s(label))
            inner = _label_name(ref)
            if not name or name.startswith("=>") or name.upper().startswith("NAUO"):
                name = inner
            elif inner and inner.upper() not in ("SOLID", "COMPOUND", "") and name.upper() == "SOLID":
                name = inner
        col = color_of(label, ref) or inherited
        if st.IsAssembly_s(ref):
            comps = TDF_LabelSequence()
            st.GetComponents_s(ref, comps)
            for i in range(1, comps.Length() + 1):
                walk(comps.Value(i), loc, col)
            return
        shape = st.GetShape_s(ref).Moved(loc)
        if col is None:
            subs = TDF_LabelSequence()
            st.GetSubShapes_s(ref, subs)
            for i in range(1, subs.Length() + 1):
                col = color_of(subs.Value(i))
                if col:
                    break
        out.append((name or "Body", shape, col))

    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location(), None)
    return out


def _read_iges(path: str) -> list:
    rd = IGESControl_Reader()
    if rd.ReadFile(path) != IFSelect_RetDone:
        raise CadError("This IGES file could not be read.")
    rd.TransferRoots()
    return [(os.path.splitext(os.path.basename(path))[0], rd.OneShape(), None)]


def _read_brep(path: str) -> list:
    from OCP.BRep import BRep_Builder
    sh = TopoDS_Shape()
    if not BRepTools.Read_s(sh, path, BRep_Builder()):
        raise CadError("This BREP file could not be read.")
    return [(os.path.splitext(os.path.basename(path))[0], sh, None)]


def load(path: str) -> Model:
    """Load a STEP/IGES/BREP file, or an Inventor file through a converter."""
    ext = os.path.splitext(path)[1].lower()
    if not os.path.exists(path):
        raise CadError(f"File not found: {path}")
    note = ""
    src = path
    if ext in INVENTOR_TYPES:
        from .inventor import to_step
        src, note = to_step(path)
        ext = os.path.splitext(src)[1].lower()
    if ext in (".step", ".stp"):
        shapes = _read_step(src)
    elif ext in (".iges", ".igs"):
        shapes = _read_iges(src)
    elif ext in (".brep", ".brp"):
        shapes = _read_brep(src)
    else:
        raise CadError(f"{ext or 'This file type'} is not supported. Open a STEP file, or an Inventor .ipt/.iam.")
    m = Model(src, shapes, note)
    m.source = path
    return m

