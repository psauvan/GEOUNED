"""
geo/ocp/topology.py

Analytic surface descriptors (GPlane/GCylinder/GCone/GSphere/GTorus),
curve descriptors (GLine/GCircle/GEllipse/GBSpline), and the neutral
topology classes (GEdge/GWire/GFace/GShell/GSolid) -- kept as ONE file
rather than split further: a real dependency analysis (2026-08-30, see
CLAUDE.md) found these are genuinely mutually recursive. `GShape` (the
type alias combining GSolid/GFace/GEdge/GShell) lives here too, even
though it sits physically elsewhere in the original file, since it
belongs with the classes it names.
"""

from __future__ import annotations

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import (
    BRepAdaptor_Curve,
    BRepAdaptor_Surface,
)
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_Copy,
    BRepBuilderAPI_Transform,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools

try:
    # OCP < 8.0: 2D point-in-face classification lives here.
    from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d as _FClass2d
except ImportError:
    # OCP >= 8.0: BRepTopAdaptor_FClass2d is no longer bound; its real
    # OCCT replacement, IntTools_FClass2d, has the identical (face, tol)
    # constructor + .Perform(gp_Pnt2d) API -- EXCEPT for one confirmed
    # real difference: for a point that sits right at a face's own
    # trimmed-domain boundary (within POINT_CLASSIFY_TOL), the two
    # classes can disagree (BRepTopAdaptor_FClass2d: TopAbs_OUT,
    # IntTools_FClass2d: TopAbs_ON) -- confirmed live, 2026-12-03,
    # Mixed/struct_plate2.stp: this flipped `find_overlapping_coplanar_
    # faces`'s own containment probe at exactly one boundary-adjacent
    # point, producing a FALSE POSITIVE "overlapping coplanar faces"
    # detection for a real, non-overlapping face pair -- the resulting,
    # unnecessary `Gtrim_overlapping_coplanar_faces` repair then left
    # the solid with 4 faces whose native Orientation flag disagreed
    # with `gen_plane`'s own standard convention, writing a boolean cell
    # definition that excluded virtually all real material (confirmed
    # via a direct Monte Carlo ground-truth check). Both classes are
    # tried here (BRepTopAdaptor_FClass2d first) rather than switching
    # outright, matching every other OCP>=8.0 compatibility shim in this
    # package -- `IntTools_FClass2d` is the one genuinely OCP>=8.0-only
    # name, not a universally equivalent replacement.
    from OCP.IntTools import IntTools_FClass2d as _FClass2d
from OCP.GeomAbs import (
    GeomAbs_BSplineCurve,
    GeomAbs_Circle,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Ellipse,
    GeomAbs_Line,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_SurfaceOfExtrusion,
    GeomAbs_Torus,
)
from OCP.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCP.GeomLProp import (
    GeomLProp_CLProps,
    GeomLProp_SLProps,
)
from OCP.GProp import GProp_GProps
from OCP.gp import (
    gp_Ax1,
    gp_Dir,
    gp_Pnt,
    gp_Pnt2d,
    gp_Trsf,
    gp_Vec,
)
from OCP.TopAbs import (
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_IN,
    TopAbs_SOLID,
    TopAbs_VERTEX,
)
from OCP.TopExp import (
    TopExp,
    TopExp_Explorer,
)
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import (
    TopoDS,
    TopoDS_Vertex,
)
from ..vector_geometry import (
    GBoundBox,
    GMatrix,
    GVector,
)
from ..surface_geometry import (
    cylinder_tangent_at,
    cylinder_value_at,
    is_inside_cone,
    is_inside_cylinder,
    is_inside_plane,
    is_inside_sphere,
    is_inside_torus,
    plane_tangent_at,
    plane_value_at,
    torus_sheet_sign,
)
from ._native_utils import (
    _bnd_box,
    _edge_curve_and_range,
    _linear_props,
    _native_fix,
    _orientation_str,
    _project_point_on_surface,
    _surface_props,
    _to_gmatrix_3x3,
    _to_gvector,
    _unify_same_domain_safe,
    _volume_props,
    to_native_vector,
)
from .. import STRICT_EXCEPTIONS, STRICT_LEVEL_REPAIR
from ..constants import (
    ANGLE_THRESHOLD,
    BOX_TOL,
    GEOM_PROP_TOL,
    LINE_COPLANAR_REL_TOL,
    MESH_DEFLECTION,
    NATIVE_VOL_RATIO_TOL,
    NUMERIC_DOUBLE_TOL,
    NUMERIC_TOL,
    POINT_CLASSIFY_TOL,
    SURFACE_INTERSECT_TOL,
    UNIFY_PREHEAL_TOLERANCE_FLOOR,
    VOLUME_MIN_E8,
)
from ..volume_utils import volume_within


class GPlane:
    """Field names match FreeCAD's own `Part.Plane` attribute names."""

    def __init__(self, gp_pln, geom_surface=None):
        ax3 = gp_pln.Position()
        self.Position = _to_gvector(gp_pln.Location())
        self.Axis = _to_gvector(ax3.Direction())
        self.XDir = _to_gvector(ax3.XDirection())
        self.__native__ = geom_surface

    @classmethod
    def from_values(cls, position: GVector, axis: GVector, xdir: GVector | None = None) -> "GPlane":
        plane = cls.__new__(cls)
        plane.Position = position
        plane.Axis = axis
        plane.XDir = xdir
        plane.__native__ = None
        return plane

    def parameter(self, point: GVector) -> tuple[float, float]:
        return _project_point_on_surface(point, self.__native__)

    def value_at(self, u: float, v: float) -> GVector:
        return plane_value_at(self, u, v)

    def tangent_at(self, u: float, v: float) -> tuple[GVector, GVector]:
        return plane_tangent_at(self, u, v)

    def is_inside(self, point: GVector) -> bool:
        return is_inside_plane(point, self)

    def transform(self, matrix: gp_Trsf) -> "GPlane":
        position = _to_gvector(to_native_vector(self.Position).Transformed(matrix))
        axis_pnt = gp_Pnt(self.Axis.x, self.Axis.y, self.Axis.z).Transformed(matrix)
        origin = gp_Pnt(0, 0, 0).Transformed(matrix)
        axis = GVector(axis_pnt.X() - origin.X(), axis_pnt.Y() - origin.Y(), axis_pnt.Z() - origin.Z()).normalized()
        return GPlane.from_values(position, axis)

    def intersect_plane(self, other: "GPlane") -> "GLine | None":
        """Pure GVector math for the well-conditioned case (see
        _freecad_impl.py's GPlane.intersect_plane docstring for the
        verified boundary this mirrors); below that this falls back to
        a transient native intersection via the two Geom_Plane surfaces
        when available, otherwise returns None (a native fallback
        requires both planes to carry a real `.__native__` Geom_Surface,
        which values-constructed planes don't)."""
        n1, n2 = self.Axis, other.Axis
        d = n1.cross(n2)
        dl = d.length
        if dl < NUMERIC_DOUBLE_TOL:
            return None

        if dl < ANGLE_THRESHOLD:
            if self.__native__ is None or other.__native__ is None:
                return None
            from OCP.GeomAPI import GeomAPI_IntSS

            intersector = GeomAPI_IntSS(self.__native__, other.__native__, SURFACE_INTERSECT_TOL)
            if not intersector.IsDone() or intersector.NbLines() == 0:
                return None
            line_curve = intersector.Line(1)
            pnt = gp_Pnt()
            tangent = gp_Vec()
            line_curve.D1(0.0, pnt, tangent)
            return GLine.from_values(_to_gvector(pnt), _to_gvector(tangent).normalized())

        direction = d.normalized()
        d1 = n1.dot(self.Position)
        d2 = n2.dot(other.Position)
        comps = (d.x, d.y, d.z)
        ax = max(range(3), key=lambda i: abs(comps[i]))
        i, j = [k for k in range(3) if k != ax]
        n1c, n2c = (n1.x, n1.y, n1.z), (n2.x, n2.y, n2.z)
        det = n1c[i] * n2c[j] - n1c[j] * n2c[i]
        xi = (d1 * n2c[j] - d2 * n1c[j]) / det
        xj = (n1c[i] * d2 - n2c[i] * d1) / det
        point_c = [0.0, 0.0, 0.0]
        point_c[ax] = 0.0
        point_c[i] = xi
        point_c[j] = xj
        point = GVector(point_c[0], point_c[1], point_c[2])
        return GLine.from_values(point, direction)

    def intersect_line(self, line: "GLine") -> GVector | None:
        """See _freecad_impl.py's own docstring -- pure GVector math, no native fallback needed."""
        denom = self.Axis.dot(line.Direction)
        if abs(denom) < NUMERIC_DOUBLE_TOL:
            return None
        t = self.Axis.dot(self.Position - line.Position) / denom
        return line.Position + line.Direction * t


class GCylinder:
    def __init__(self, gp_cyl, geom_surface=None):
        ax3 = gp_cyl.Position()
        self.Center = _to_gvector(gp_cyl.Location())
        self.Axis = _to_gvector(ax3.Direction())
        self.Radius = gp_cyl.Radius()
        self.XDir = _to_gvector(ax3.XDirection())
        self.__native__ = geom_surface

    @classmethod
    def from_values(cls, center: GVector, axis: GVector, radius: float, xdir: GVector | None = None) -> "GCylinder":
        cylinder = cls.__new__(cls)
        cylinder.Center = center
        cylinder.Axis = axis
        cylinder.Radius = radius
        cylinder.XDir = xdir
        cylinder.__native__ = None
        return cylinder

    def parameter(self, point: GVector) -> tuple[float, float]:
        return _project_point_on_surface(point, self.__native__)

    def value_at(self, u: float, v: float) -> GVector:
        return cylinder_value_at(self, u, v)

    def tangent_at(self, u: float, v: float) -> tuple[GVector, GVector]:
        return cylinder_tangent_at(self, u, v)

    def is_inside(self, point: GVector) -> bool:
        return is_inside_cylinder(point, self)

    def transform(self, matrix: gp_Trsf) -> "GCylinder":
        center_pnt = to_native_vector(self.Center).Transformed(matrix)
        axis_pnt = gp_Pnt(self.Axis.x, self.Axis.y, self.Axis.z).Transformed(matrix)
        origin = gp_Pnt(0, 0, 0).Transformed(matrix)
        axis = GVector(axis_pnt.X() - origin.X(), axis_pnt.Y() - origin.Y(), axis_pnt.Z() - origin.Z())
        return GCylinder.from_values(_to_gvector(center_pnt), axis, self.Radius)


class GEllipticCylinder:
    """A base (non-composite) analytic surface type, added 2026-09-18 --
    see CLAUDE.md's "Spline-vs-quadric identification" entry. Field names
    mirror GEOReverse's own `GEllipticCylinder` dataclass
    (`GEOReverse/Modules/engine_dependency/_ocp_impl.py`) exactly, so the
    two pipelines share the same shape for this surface -- construction
    (`Gmake_elliptic_cylinder`) is shared code, see `primitives.py`.

    Recognized directly by `Gclassify_surface` from a native
    `GeomAbs_SurfaceOfExtrusion` face whose basis curve is a `Geom_Ellipse`
    and whose extrusion direction is parallel (or antiparallel) to the
    ellipse's own plane normal -- a "straight" sweep. This is always an
    EXACT recognition (the native OCCT representation already carries an
    exact `Geom_Ellipse`, never a fitted approximation), unlike
    `Gsubstitute_spline_quadrics`' sampling-based detection for a
    BSplineSurface that's secretly a cylinder/sphere/torus -- so no
    fitting/tolerance is involved here. An OBLIQUE extrusion (direction
    not parallel to the ellipse's own normal) is deliberately NOT
    recognized -- deriving the true elliptic-cylinder axes/radii of an
    oblique sweep is a materially harder problem, out of scope for now
    (per direct user instruction, matches the pattern of leaving cone out
    of `Gsubstitute_spline_quadrics` until it's solved)."""

    def __init__(self, center, axis, major_radius, minor_radius, major_axis, minor_axis, geom_surface=None):
        self.Center = center
        self.Axis = axis
        self.MajorRadius = major_radius
        self.MinorRadius = minor_radius
        self.MajorAxis = major_axis
        self.MinorAxis = minor_axis
        self.__native__ = geom_surface

    @classmethod
    def from_values(
        cls,
        center: GVector,
        axis: GVector,
        major_radius: float,
        minor_radius: float,
        major_axis: GVector,
        minor_axis: GVector,
    ) -> "GEllipticCylinder":
        return cls(center, axis, major_radius, minor_radius, major_axis, minor_axis)

    def parameter(self, point: GVector) -> tuple[float, float]:
        return _project_point_on_surface(point, self.__native__)

    def is_inside(self, point: GVector) -> bool:
        r = point - self.Center
        x = r.dot(self.MajorAxis)
        y = r.dot(self.MinorAxis)
        return (x / self.MajorRadius) ** 2 + (y / self.MinorRadius) ** 2 - 1 < 0

    def transform(self, matrix: gp_Trsf) -> "GEllipticCylinder":
        def transformed_dir(vec: GVector) -> GVector:
            p = gp_Pnt(vec.x, vec.y, vec.z).Transformed(matrix)
            o = gp_Pnt(0, 0, 0).Transformed(matrix)
            return GVector(p.X() - o.X(), p.Y() - o.Y(), p.Z() - o.Z()).normalized()

        center_pnt = to_native_vector(self.Center).Transformed(matrix)
        return GEllipticCylinder.from_values(
            _to_gvector(center_pnt),
            transformed_dir(self.Axis),
            self.MajorRadius,
            self.MinorRadius,
            transformed_dir(self.MajorAxis),
            transformed_dir(self.MinorAxis),
        )


class GCone:
    def __init__(self, gp_cone, geom_surface=None):
        ax3 = gp_cone.Position()
        self.Apex = _to_gvector(gp_cone.Apex())
        self.Axis = _to_gvector(ax3.Direction())
        self.SemiAngle = gp_cone.SemiAngle()
        self.Radius = gp_cone.RefRadius()
        self.__native__ = geom_surface

    @classmethod
    def from_values(cls, apex: GVector, axis: GVector, semi_angle: float, radius: float | None = None) -> "GCone":
        cone = cls.__new__(cls)
        cone.Apex = apex
        cone.Axis = axis
        cone.SemiAngle = semi_angle
        cone.Radius = radius
        cone.__native__ = None
        return cone

    def parameter(self, point: GVector) -> tuple[float, float]:
        return _project_point_on_surface(point, self.__native__)

    def is_inside(self, point: GVector) -> bool:
        return is_inside_cone(point, self)

    def transform(self, matrix: gp_Trsf) -> "GCone":
        apex_pnt = to_native_vector(self.Apex).Transformed(matrix)
        axis_pnt = gp_Pnt(self.Axis.x, self.Axis.y, self.Axis.z).Transformed(matrix)
        origin = gp_Pnt(0, 0, 0).Transformed(matrix)
        axis = GVector(axis_pnt.X() - origin.X(), axis_pnt.Y() - origin.Y(), axis_pnt.Z() - origin.Z())
        return GCone.from_values(_to_gvector(apex_pnt), axis, self.SemiAngle, self.Radius)


class GSphere:
    def __init__(self, gp_sph, geom_surface=None):
        self.Center = _to_gvector(gp_sph.Location())
        self.Radius = gp_sph.Radius()
        self.__native__ = geom_surface

    @classmethod
    def from_values(cls, center: GVector, radius: float) -> "GSphere":
        sphere = cls.__new__(cls)
        sphere.Center = center
        sphere.Radius = radius
        sphere.__native__ = None
        return sphere

    def parameter(self, point: GVector) -> tuple[float, float]:
        return _project_point_on_surface(point, self.__native__)

    def is_inside(self, point: GVector) -> bool:
        return is_inside_sphere(point, self)

    def transform(self, matrix: gp_Trsf) -> "GSphere":
        center_pnt = to_native_vector(self.Center).Transformed(matrix)
        return GSphere.from_values(_to_gvector(center_pnt), self.Radius)


class GTorus:
    def __init__(self, gp_tor, geom_surface=None):
        ax3 = gp_tor.Position()
        self.Center = _to_gvector(gp_tor.Location())
        self.Axis = _to_gvector(ax3.Direction())
        self.MajorRadius = gp_tor.MajorRadius()
        self.MinorRadius = gp_tor.MinorRadius()
        self.__native__ = geom_surface
        # See _freecad_impl.py's GTorus.__init__ for the full rationale
        # (self-intersecting torus, two sheets, a_sign disambiguation).
        self.Degenerated = self.MinorRadius > self.MajorRadius
        self.a_sign = 1

    @classmethod
    def from_values(cls, center: GVector, axis: GVector, major_radius: float, minor_radius: float) -> "GTorus":
        torus = cls.__new__(cls)
        torus.Center = center
        torus.Axis = axis
        torus.MajorRadius = major_radius
        torus.MinorRadius = minor_radius
        torus.__native__ = None
        torus.Degenerated = minor_radius > major_radius
        torus.a_sign = 1
        return torus

    def parameter(self, point: GVector) -> tuple[float, float]:
        return _project_point_on_surface(point, self.__native__)

    def is_inside(self, point: GVector) -> bool:
        return is_inside_torus(point, self)


def Gclassify_surface(native_face):
    """See _freecad_impl.py's Gclassify_surface docstring -- same
    contract (None for a surface type GEOUNED can't model). The
    BSplineSurface-secretly-a-plane fallback (FreeCAD's face.findPlane())
    has no port here either -- a mislabeled flat face returns None."""
    adaptor = BRepAdaptor_Surface(native_face, True)
    kind = adaptor.GetType()
    if kind == GeomAbs_Plane:
        return GPlane(adaptor.Plane(), BRep_Tool.Surface_s(native_face))
    if kind == GeomAbs_Cylinder:
        return GCylinder(adaptor.Cylinder(), BRep_Tool.Surface_s(native_face))
    if kind == GeomAbs_Cone:
        return GCone(adaptor.Cone(), BRep_Tool.Surface_s(native_face))
    if kind == GeomAbs_Sphere:
        return GSphere(adaptor.Sphere(), BRep_Tool.Surface_s(native_face))
    if kind == GeomAbs_Torus:
        torus = GTorus(adaptor.Torus(), BRep_Tool.Surface_s(native_face))
        # torus.Degenerated already set by GTorus.__init__; refine
        # a_sign (default 1) from a real vertex of the originating face.
        if torus.Degenerated:
            vexp = TopExp_Explorer(native_face, TopAbs_VERTEX)
            vertex = _to_gvector(BRep_Tool.Pnt_s(TopoDS.Vertex(vexp.Current())))
            torus.a_sign = torus_sheet_sign(vertex, torus)
        return torus
    if kind == GeomAbs_SurfaceOfExtrusion:
        return _classify_elliptic_cylinder_extrusion(native_face)
    return None


def _classify_elliptic_cylinder_extrusion(native_face):
    """See `GEllipticCylinder`'s own docstring: recognizes a "straight"
    linear extrusion of an exact `Geom_Ellipse` -- returns None for any
    other extrusion (a different basis curve, or an oblique sweep). OCP's
    own pybind11 binding already returns the concrete-most Python type
    from `BRep_Tool.Surface_s`/`BasisCurve()` (automatic polymorphic
    downcast) -- no explicit DownCast dance needed here, unlike the
    pythonocc-core (SWIG) version of this same function."""
    from OCP.Geom import Geom_Ellipse, Geom_SurfaceOfLinearExtrusion

    native_surf = BRep_Tool.Surface_s(native_face)
    if not isinstance(native_surf, Geom_SurfaceOfLinearExtrusion):
        return None
    basis = native_surf.BasisCurve()
    if not isinstance(basis, Geom_Ellipse):
        return None
    ellipse_axis = basis.Axis().Direction()
    extrusion_dir = native_surf.Direction()
    if abs(abs(ellipse_axis.Dot(extrusion_dir)) - 1.0) > 1e-6:
        return None
    return GEllipticCylinder(
        center=_to_gvector(basis.Location()),
        axis=_to_gvector(ellipse_axis),
        major_radius=basis.MajorRadius(),
        minor_radius=basis.MinorRadius(),
        major_axis=_to_gvector(basis.XAxis().Direction()),
        minor_axis=_to_gvector(basis.YAxis().Direction()),
        geom_surface=native_surf,
    )


class GLine:
    def __init__(self, gp_lin, geom_curve=None):
        self.Position = _to_gvector(gp_lin.Location())
        self.Direction = _to_gvector(gp_lin.Direction())
        self.__native__ = geom_curve

    @classmethod
    def from_values(cls, position: GVector, direction: GVector) -> "GLine":
        line = cls.__new__(cls)
        line.Position = position
        line.Direction = direction
        line.__native__ = None
        return line

    def intersect_line(self, other: "GLine") -> GVector | None:
        """See _freecad_impl.py's GLine.intersect_line docstring for the
        verified boundary this mirrors. Pure GVector math for the
        well-conditioned case; below that, falls back to native only
        when both lines have a real backing curve (from_values-built
        lines have none), otherwise returns None rather than risking a
        silently-wrong point."""
        d1, d2 = self.Direction, other.Direction
        cr = d1.cross(d2)
        crl = cr.length
        if crl < NUMERIC_DOUBLE_TOL:
            return None

        w = other.Position - self.Position
        scale_ref = max(self.Position.length, other.Position.length, 1.0)

        if crl < ANGLE_THRESHOLD:
            if self.__native__ is None or other.__native__ is None:
                return None
            proj = GeomAPI_ProjectPointOnCurve(to_native_vector(self.Position), other.__native__)
            if proj.NbPoints() == 0:
                return None
            return _to_gvector(proj.NearestPoint())

        if abs(w.dot(cr)) / crl > LINE_COPLANAR_REL_TOL * scale_ref:
            return None

        t = (w.cross(d2)).dot(cr) / (crl * crl)
        return self.Position + d1 * t

    def value(self, u: float) -> GVector:
        return self.Position + self.Direction * u

    def parameter(self, point: GVector) -> float:
        return (point - self.Position).dot(self.Direction)


class GCircle:
    def __init__(self, gp_circ, geom_curve=None):
        self.Center = _to_gvector(gp_circ.Location())
        self.Axis = _to_gvector(gp_circ.Position().Direction())
        self.Radius = gp_circ.Radius()
        self.__native__ = geom_curve

    def value(self, u: float) -> GVector:
        return _to_gvector(self.__native__.Value(u))

    def parameter(self, point: GVector) -> float:
        proj = GeomAPI_ProjectPointOnCurve(to_native_vector(point), self.__native__)
        return proj.LowerDistanceParameter()


class GEllipse:
    """Field names match FreeCAD's own `Part.Ellipse` attribute names."""

    def __init__(self, gp_elips, geom_curve=None):
        self.Center = _to_gvector(gp_elips.Location())
        self.Axis = _to_gvector(gp_elips.Position().Direction())
        self.XAxis = _to_gvector(gp_elips.XAxis().Direction())
        self.YAxis = _to_gvector(gp_elips.YAxis().Direction())
        self.MajorRadius = gp_elips.MajorRadius()
        self.MinorRadius = gp_elips.MinorRadius()
        self.__native__ = geom_curve

    def value(self, u: float) -> GVector:
        return _to_gvector(self.__native__.Value(u))

    def parameter(self, point: GVector) -> float:
        proj = GeomAPI_ProjectPointOnCurve(to_native_vector(point), self.__native__)
        return proj.LowerDistanceParameter()


class GBSpline:
    def __init__(self, geom_curve):
        self.__native__ = geom_curve
        self._poles = None

    @property
    def Poles(self) -> list[GVector]:
        """Lazy, cached -- see _occ_impl.py's identical property for why
        (only one real GEOUNED call site, decom_utils_generator.py::
        spline_wires; most BSpline-classified edges never read this).
        No `.DownCast()` needed here -- `self.__native__` is already a
        real `Geom_BSplineCurve` instance in OCP (pybind11 returns the
        most-derived type directly)."""
        if self._poles is None:
            self._poles = [_to_gvector(self.__native__.Pole(i)) for i in range(1, self.__native__.NbPoles() + 1)]
        return self._poles

    def value(self, u: float) -> GVector:
        return _to_gvector(self.__native__.Value(u))

    def parameter(self, point: GVector) -> float:
        proj = GeomAPI_ProjectPointOnCurve(to_native_vector(point), self.__native__)
        return proj.LowerDistanceParameter()


def Gclassify_curve(native_edge):
    """See _freecad_impl.py's Gclassify_curve docstring -- same
    contract (None for a degenerate edge or a real-but-unsupported
    curve type such as Hyperbola/Parabola)."""
    if isinstance(native_edge, GEdge):
        return native_edge.Curve
    curve_and_range = _edge_curve_and_range(native_edge)
    if curve_and_range is None:
        return None
    geom_curve = curve_and_range[0]
    adaptor = BRepAdaptor_Curve(native_edge)
    kind = adaptor.GetType()
    if kind == GeomAbs_Line:
        return GLine(adaptor.Line(), geom_curve)
    if kind == GeomAbs_Circle:
        return GCircle(adaptor.Circle(), geom_curve)
    if kind == GeomAbs_Ellipse:
        return GEllipse(adaptor.Ellipse(), geom_curve)
    if kind == GeomAbs_BSplineCurve:
        return GBSpline(geom_curve)
    return None


class GEdge:
    def __init__(self, native):
        self.__native__ = native
        self.Curve = Gclassify_curve(native)
        vertexes = []
        vexp = TopExp_Explorer(native, TopAbs_VERTEX)
        while vexp.More():
            vertexes.append(_to_gvector(BRep_Tool.Pnt_s(TopoDS.Vertex(vexp.Current()))))
            vexp.Next()
        self.Vertexes = vertexes
        first, last = BRep_Tool.Range_s(native)
        self.ParameterRange = (first, last)
        self.Orientation = _orientation_str(native)
        if BRep_Tool.Degenerated_s(native):
            # A degenerate edge (a topological placeholder for a single
            # point -- e.g. a cone apex or a pole) has no real linear
            # extent, so computing one via BRepGProp.LinearProperties_s
            # is not just unnecessary, it can crash natively: confirmed
            # live, 2026-10-11, ITER-TOKAMAK_comp/blkt_torus.stp -- a
            # degenerate edge left with a corrupted ~546mm native
            # tolerance by an earlier Gsliver_heal/ShapeUpgrade_
            # UnifySameDomain face-merge triggered an access violation
            # here. Skip the native query entirely and report a zero
            # length/inertia directly instead.
            self.Length = 0.0
            self.MatrixOfInertia = GMatrix(*([0.0] * 16))
        else:
            edge_props = _linear_props(native)
            self.Length = edge_props.Mass()
            self.MatrixOfInertia = _to_gmatrix_3x3(edge_props.MatrixOfInertia())

    def value_at(self, u: float) -> GVector:
        adaptor = BRepAdaptor_Curve(self.__native__)
        return _to_gvector(adaptor.Value(u))

    def derivative1_at(self, u: float) -> GVector:
        adaptor = BRepAdaptor_Curve(self.__native__)
        pnt = gp_Pnt()
        deriv = gp_Vec()
        adaptor.D1(u, pnt, deriv)
        return _to_gvector(deriv)

    def normal_at(self, u: float) -> GVector:
        adaptor = BRepAdaptor_Curve(self.__native__)
        pnt = gp_Pnt()
        d1 = gp_Vec()
        d2 = gp_Vec()
        adaptor.D2(u, pnt, d1, d2)
        return _to_gvector(d2)

    def parameter(self, point: GVector) -> float:
        curve_and_range = _edge_curve_and_range(self.__native__)
        proj = GeomAPI_ProjectPointOnCurve(to_native_vector(point), curve_and_range[0])
        return proj.LowerDistanceParameter()

    def curvature(self, u: float) -> float:
        """Curvature of the edge's curve at parametric coordinate `u`
        (0 for a straight line)."""
        curve_and_range = _edge_curve_and_range(self.__native__)
        props = GeomLProp_CLProps(curve_and_range[0], u, 2, GEOM_PROP_TOL)
        return props.Curvature()

    def knots(self) -> list[float]:
        """Unique knot values of the edge's curve (only meaningful for a
        BSpline curve -- see Gclassify_curve/GBSpline). No `.DownCast()`
        needed -- see GBSpline.Poles's own docstring."""
        curve_and_range = _edge_curve_and_range(self.__native__)
        bspline = curve_and_range[0]
        return [bspline.Knot(i) for i in range(1, bspline.NbKnots() + 1)]

    def is_same(self, other: "GEdge") -> bool:
        return self.__native__.IsSame(other.__native__)

    def is_inside(self, point: GVector, tolerance: float) -> bool:
        curve_and_range = _edge_curve_and_range(self.__native__)
        geom_curve, first, last = curve_and_range
        proj = GeomAPI_ProjectPointOnCurve(to_native_vector(point), geom_curve)
        if proj.NbPoints() == 0:
            return False
        if proj.LowerDistance() > tolerance:
            return False
        u = proj.LowerDistanceParameter()
        return (first - tolerance) <= u <= (last + tolerance)

    def distance_to(self, other: "GEdge") -> float:
        """Minimum distance between this edge and `other` (0 if they
        touch or overlap). Native curve-curve extrema query -- no
        GVector equivalent, and much cheaper than a face-level boolean
        since there's no surface/BOP algorithm involved."""
        return BRepExtrema_DistShapeShape(self.__native__, other.__native__).Value()

    def my_distToshape(self, other: "GEdge") -> float:
        """BoundBox-prefilter fast path, mirroring GFace.my_distToshape's
        shape -- but simpler: two 1D curves have no "interior"/volume to
        intersect, so there's no boolean-common step here, only "boxes
        overlap -> ask the real distance" or "boxes clearly separate ->
        the (necessarily coarser, but sufficient for a tolerance
        comparison) BoundBox-center distance," skipping the native call
        entirely for pairs that are obviously far apart."""
        shape1 = self.__native__
        shape2 = other.__native__
        box1 = _bnd_box(shape1)
        box2 = _bnd_box(shape2)
        intersect = (
            min(box1.XMax, box2.XMax) - max(box1.XMin, box2.XMin) > -BOX_TOL
            and min(box1.YMax, box2.YMax) - max(box1.YMin, box2.YMin) > -BOX_TOL
            and min(box1.ZMax, box2.ZMax) - max(box1.ZMin, box2.ZMin) > -BOX_TOL
        )
        if intersect:
            return self.distance_to(other)
        c1 = GVector((box1.XMin + box1.XMax) / 2, (box1.YMin + box1.YMax) / 2, (box1.ZMin + box1.ZMax) / 2)
        c2 = GVector((box2.XMin + box2.XMax) / 2, (box2.YMin + box2.YMax) / 2, (box2.ZMin + box2.ZMax) / 2)
        return (c2 - c1).length

    def export_step(self, filename: str) -> None:
        from .io import _export_shapes_step  # lazy: io.py imports this module too

        _export_shapes_step([self.__native__], filename)


class GWire:
    def __init__(self, native):
        self.__native__ = native
        props = _linear_props(native)
        self.CenterOfMass = _to_gvector(props.CentreOfMass())
        from OCP.BRepTools import BRepTools_WireExplorer

        edges = []
        vertices = []
        wexp = BRepTools_WireExplorer(native)
        while wexp.More():
            edges.append(GEdge(TopoDS.Edge(wexp.Current())))
            vertices.append(_to_gvector(BRep_Tool.Pnt_s(wexp.CurrentVertex())))
            wexp.Next()
        self.Edges = edges
        # BRepTools_WireExplorer.CurrentVertex() is the vertex the current
        # edge starts FROM in wire-traversal order -- one per edge, matching
        # FreeCAD's native Wire.OrderedVertexes convention for a CLOSED wire
        # exactly (N vertices for N edges). For an OPEN wire, FreeCAD's
        # convention has N+1 (also including the last edge's own trailing
        # endpoint, never visited as a "current" vertex by the explorer) --
        # TopExp.Vertices_s gives that endpoint respecting the same
        # traversal-consistent orientation CurrentVertex() already used.
        if edges and not BRep_Tool.IsClosed_s(native):
            v1, v2 = TopoDS_Vertex(), TopoDS_Vertex()
            TopExp.Vertices_s(edges[-1].__native__, v1, v2)
            vertices.append(_to_gvector(BRep_Tool.Pnt_s(v2)))
        self.OrderedVertexes = vertices
        self.MatrixOfInertia = _to_gmatrix_3x3(props.MatrixOfInertia())


def pick_outer_wire(wires: list[GWire]) -> "GWire":
    """Same heuristic as _freecad_impl.py's pick_outer_wire (largest
    mean vertex-to-centroid distance) -- pure GVector/GWire math, no
    backend-specific code, ported unchanged."""
    if len(wires) == 1:
        return wires[0]
    best_wire = None
    best_extension = 0.0
    for wire in wires:
        vertices = wire.OrderedVertexes
        if not vertices:
            # a degenerate (edgeless) wire can never be the meaningful
            # outer boundary -- skip rather than divide by zero
            continue
        center = wire.CenterOfMass
        extension = sum((v - center).length for v in vertices) / len(vertices)
        if extension > best_extension:
            best_extension = extension
            best_wire = wire
    return best_wire


class GFace:
    def __init__(self, native):
        self.__native__ = native
        self.Surface = Gclassify_surface(native)
        edges = []
        eexp = TopExp_Explorer(native, TopAbs_EDGE)
        while eexp.More():
            edges.append(GEdge(TopoDS.Edge(eexp.Current())))
            eexp.Next()
        self.Edges = edges
        vertexes = []
        vexp = TopExp_Explorer(native, TopAbs_VERTEX)
        while vexp.More():
            vertexes.append(_to_gvector(BRep_Tool.Pnt_s(TopoDS.Vertex(vexp.Current()))))
            vexp.Next()
        self.Vertexes = vertexes
        self.BoundBox = _bnd_box(native)
        umin, umax, vmin, vmax = BRepTools.UVBounds_s(native)
        self.ParameterRange = (umin, umax, vmin, vmax)
        self.Orientation = _orientation_str(native)
        props = _surface_props(native)
        self.Area = props.Mass()
        self.CenterOfMass = _to_gvector(props.CentreOfMass())
        # A surface-type-agnostic "how compact is this face's own shape"
        # measure, piggybacking on the SurfaceProperties call already made
        # above (SurfaceProperties_s's own reference point already
        # defaults to the face's centroid, confirmed empirically --
        # recomputing with an explicit GProp_GProps(centroid) gives
        # byte-identical results, so no second pass is needed): Area /
        # RG_max^2, where RG_max is the largest of the 3 principal radii
        # of gyration. A compact shape (disk, square) has this ~O(1); a
        # thin sliver -- even a *curved* one (an annular/arc-shaped
        # strip, where the naive "compare 2 in-plane principal radii to
        # each other" idea fails: a thin ring has near-equal in-plane
        # radii by rotational symmetry, same as a solid disk) -- has
        # negligible area for its own spatial extent, so this ratio comes
        # out orders of magnitude smaller. Verified live, 2026-08-23, on
        # Solidos/test_models/Decomposed/SCDR_90_piece2.stp: every known
        # real face (Cone/Cylinder/Plane, area 8.46-3644mm^2) has
        # Compactness in [0.585, 4.62]; every known sliver (area
        # 0.0003-1.93mm^2, including the 1.93mm^2 one that raw area alone
        # doesn't clearly separate from the real 8.46mm^2 faces) has
        # Compactness in [6e-7, 0.019] -- a >30x gap even for the
        # closest pair.
        principal = props.PrincipalProperties()
        rg_max = max(principal.RadiusOfGyration())
        self.Compactness = self.Area / (rg_max * rg_max) if rg_max > NUMERIC_DOUBLE_TOL else float("inf")
        # The face's own true short physical dimension ("width"), derived
        # from the same RG_max: for a rectangle of length L and width W,
        # RG_max == L/sqrt(12) exactly, so W == Area/(RG_max*sqrt(12)) --
        # and this generalizes correctly to a curved/annular sliver too
        # (RG_max there captures the "spread" along the curve, whatever
        # its shape, and Area/RG_max is still the right cross-section
        # width). Confirmed live, 2026-08-23: recovers 0.055034mm for
        # Solidos/test_models/Decomposed/SCDR_90_piece2.stp's own known
        # sliver (matching its real ParameterRange-derived short
        # dimension exactly) and 5.6mm for
        # Solidos/test_models/RoundCorners/TVA_solid16_cell17.stp's own
        # confirmed-real thin panel -- unlike raw Area or Compactness
        # alone, both of which have real, large-area, legitimately-thin
        # faces (long structural panels/walls) that a naive threshold on
        # either one alone would misclassify (see Tolerances.min_face_width's
        # own docstring for the full corpus-wide verification: every real
        # face in a 109-file/1733-face scan has width >=0.19mm, every
        # known sliver <=0.055mm).
        self.CharacteristicWidth = self.Area / (rg_max * 3.4641016151377544) if rg_max > NUMERIC_DOUBLE_TOL else 0.0

        self.index: int | None = None
        self.__wires__: "list[GWire] | None" = None
        self.__outer_wire__: "GWire | None" = None

    def wires(self) -> "list[GWire]":
        if self.__wires__ is None:
            from OCP.TopAbs import TopAbs_WIRE

            ws = []
            wexp = TopExp_Explorer(self.__native__, TopAbs_WIRE)
            while wexp.More():
                ws.append(GWire(TopoDS.Wire(wexp.Current())))
                wexp.Next()
            self.__wires__ = ws
        return self.__wires__

    def outer_wire(self) -> "GWire":
        if self.__outer_wire__ is None:
            self.__outer_wire__ = pick_outer_wire(self.wires())
        return self.__outer_wire__

    def isEqual(self, face: "GFace") -> bool:
        return self.__native__.IsEqual(face.__native__)

    def isSame(self, face: "GFace") -> bool:
        return self.__native__.IsSame(face.__native__)

    def value_at(self, u: float, v: float) -> GVector:
        surf = BRep_Tool.Surface_s(self.__native__)
        props = GeomLProp_SLProps(surf, u, v, 1, GEOM_PROP_TOL)
        return _to_gvector(props.Value())

    def normal_at(self, u: float, v: float) -> GVector:
        surf = BRep_Tool.Surface_s(self.__native__)
        props = GeomLProp_SLProps(surf, u, v, 1, GEOM_PROP_TOL)
        n = _to_gvector(props.Normal())
        return -n if self.__native__.Orientation() == 1 else n

    def tangent_at(self, u: float, v: float) -> tuple[GVector, GVector]:
        surf = BRep_Tool.Surface_s(self.__native__)
        props = GeomLProp_SLProps(surf, u, v, 1, GEOM_PROP_TOL)
        return _to_gvector(props.D1U()), _to_gvector(props.D1V())

    def parameter(self, point: GVector) -> tuple[float, float]:
        surf = BRep_Tool.Surface_s(self.__native__)
        return _project_point_on_surface(point, surf)

    def is_part_of_domain(self, u: float, v: float) -> bool:
        classifier = _FClass2d(self.__native__, POINT_CLASSIFY_TOL)
        return classifier.Perform(gp_Pnt2d(u, v)) != 1  # != TopAbs_OUT

    def is_strictly_inside_domain(self, u: float, v: float) -> bool:
        """Like `is_part_of_domain`, but a point classified exactly ON
        the trimmed boundary does NOT count -- needed by
        `solid_defects._face_boundary_inside_domain`'s own "is this
        patch entirely, strictly interior to that other face" test,
        which `IntTools_FClass2d`'s own ON-vs-OUT boundary convention
        (see `_FClass2d`'s own import-fallback comment above) can
        otherwise answer differently than `BRepTopAdaptor_FClass2d`
        would have for the exact same point."""
        classifier = _FClass2d(self.__native__, POINT_CLASSIFY_TOL)
        return classifier.Perform(gp_Pnt2d(u, v)) == 0  # == TopAbs_IN

    def tessellate(self, tolerance: float, reset: bool = False) -> list[GVector]:
        if reset:
            BRepTools.Clean_s(self.__native__)
        BRepMesh_IncrementalMesh(self.__native__, tolerance)
        loc = TopLoc_Location()
        triangulation = BRep_Tool.Triangulation_s(self.__native__, loc)
        if triangulation is None:
            return []
        trsf = loc.Transformation()
        points = []
        for i in range(1, triangulation.NbNodes() + 1):
            pnt = triangulation.Node(i).Transformed(trsf)
            points.append(_to_gvector(pnt))
        return points

    def getUVNodes(self):
        BRepMesh_IncrementalMesh(self.__native__, MESH_DEFLECTION)
        loc = TopLoc_Location()
        triangulation = BRep_Tool.Triangulation_s(self.__native__, loc)
        if triangulation is None or not triangulation.HasUVNodes():
            return []
        return [(triangulation.UVNode(i).X(), triangulation.UVNode(i).Y()) for i in range(1, triangulation.NbNodes() + 1)]

    def orientation_outward(self, solid: "GSolid") -> bool:
        umin, umax, vmin, vmax = self.ParameterRange
        u = (umin + umax) / 2.0
        v = (vmin + vmax) / 2.0
        point = self.value_at(u, v)
        normal = self.normal_at(u, v)
        # Increment along the normal to get a point very close to the solid's own
        # surface, just off it, for the classifier probe below.
        probe = point + normal * NUMERIC_TOL
        classifier = BRepClass3d_SolidClassifier(solid.__native__)
        classifier.Perform(to_native_vector(probe), POINT_CLASSIFY_TOL)
        return classifier.State() != TopAbs_IN

    def export_step(self, filename: str) -> None:
        from .io import _export_shapes_step  # lazy: io.py imports this module too

        _export_shapes_step([self.__native__], filename)

    def distance_to(self, other: "GFace") -> float:
        return BRepExtrema_DistShapeShape(self.__native__, other.__native__).Value()

    def my_distToshape(self, other: "GFace") -> float:
        """Mirrors _freecad_impl.py's GFace.my_distToshape (BoundBox
        overlap + boolean-common/edge-identity fast path, falling back
        to the reliable native distance_to() in the remaining ambiguous
        case)."""
        shape1 = self.__native__
        shape2 = other.__native__

        if shape1.IsSame(shape2):
            return 0.0

        box1 = _bnd_box(shape1)
        box2 = _bnd_box(shape2)
        intersect = (
            min(box1.XMax, box2.XMax) - max(box1.XMin, box2.XMin) > -BOX_TOL
            and min(box1.YMax, box2.YMax) - max(box1.YMin, box2.YMin) > -BOX_TOL
            and min(box1.ZMax, box2.ZMax) - max(box1.ZMin, box2.ZMin) > -BOX_TOL
        )
        if intersect:
            try:
                common = BRepAlgoAPI_Common(shape1, shape2).Shape()
                has_content = not common.IsNull()
                if has_content:
                    props = _volume_props(common)
                    has_content = abs(props.Mass()) > VOLUME_MIN_E8
                    if not has_content:
                        exp = TopExp_Explorer(common, TopAbs_FACE)
                        has_content = exp.More()
                        if not has_content:
                            exp = TopExp_Explorer(common, TopAbs_EDGE)
                            has_content = exp.More()
            except Exception:
                if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                    raise
                has_content = False

            if has_content:
                return 0.0

            same = False
            e1exp = TopExp_Explorer(shape1, TopAbs_EDGE)
            while e1exp.More() and not same:
                e1 = TopoDS.Edge(e1exp.Current())
                e2exp = TopExp_Explorer(shape2, TopAbs_EDGE)
                while e2exp.More():
                    e2 = TopoDS.Edge(e2exp.Current())
                    if e1.IsSame(e2):
                        same = True
                        break
                    e2exp.Next()
                e1exp.Next()
            if same:
                return 0.0
            return self.distance_to(other)

        c1 = GVector((box1.XMin + box1.XMax) / 2, (box1.YMin + box1.YMax) / 2, (box1.ZMin + box1.ZMax) / 2)
        c2 = GVector((box2.XMin + box2.XMax) / 2, (box2.YMin + box2.YMax) / 2, (box2.ZMin + box2.ZMax) / 2)
        return (c2 - c1).length


class GShell:
    def __init__(self, native, faces: list[GFace] | None = None):
        self.__native__ = native
        if faces is not None:
            self.Faces = faces
        else:
            fs = []
            fexp = TopExp_Explorer(native, TopAbs_FACE)
            while fexp.More():
                fs.append(GFace(TopoDS.Face(fexp.Current())))
                fexp.Next()
            self.Faces = fs
        self.Orientation = _orientation_str(native)

    def export_step(self, filename: str) -> None:
        from .io import _export_shapes_step  # lazy: io.py imports this module too

        _export_shapes_step([self.__native__], filename)


class GSolid:
    def __init__(self, native):
        self.Solids = []
        faces = []
        fexp = TopExp_Explorer(native, TopAbs_FACE)
        while fexp.More():
            faces.append(GFace(TopoDS.Face(fexp.Current())))
            fexp.Next()
        self.Faces = faces
        for index, face in enumerate(self.Faces):
            face.index = index
        edges = []
        eexp = TopExp_Explorer(native, TopAbs_EDGE)
        while eexp.More():
            edges.append(GEdge(TopoDS.Edge(eexp.Current())))
            eexp.Next()
        self.Edges = edges
        vertexes = []
        vexp = TopExp_Explorer(native, TopAbs_VERTEX)
        while vexp.More():
            vertexes.append(_to_gvector(BRep_Tool.Pnt_s(TopoDS.Vertex(vexp.Current()))))
            vexp.Next()
        self.Vertexes = vertexes
        self.BoundBox = _bnd_box(native)
        self.Orientation = _orientation_str(native)
        self.Area = _surface_props(native).Mass()
        Vprops = _volume_props(native)
        principal = Vprops.PrincipalProperties()

        self.Volume = Vprops.Mass()
        self.CenterOfMass = GVector(*Vprops.CentreOfMass().Coord())
        self.InertiaAxes = (
            GVector(*principal.FirstAxisOfInertia().Coord()),
            GVector(*principal.SecondAxisOfInertia().Coord()),
            GVector(*principal.ThirdAxisOfInertia().Coord()),
        )

        native_solids = []
        sexp = TopExp_Explorer(native, TopAbs_SOLID)
        while sexp.More():
            native_solids.append(TopoDS.Solid(sexp.Current()))
            sexp.Next()
        if len(native_solids) > 1:
            for s in native_solids:
                self.Solids.append(GSolid(s))
        else:
            self.Solids.append(self)

        self.__native__ = native
        self.__shapes__ = native_solids if native_solids else [native]

    def is_inside(self, point: GVector, tolerance: float = 0.0) -> bool:
        classifier = BRepClass3d_SolidClassifier(self.__native__)
        classifier.Perform(to_native_vector(point), tolerance if tolerance > 0 else POINT_CLASSIFY_TOL)
        return classifier.State() == TopAbs_IN

    def optimal_bounding_box(self, use_triangulation: bool = True) -> GBoundBox:
        box = Bnd_Box()
        if use_triangulation:
            BRepBndLib.AddOptimal_s(self.__native__, box)
        else:
            BRepBndLib.Add_s(self.__native__, box)
        # CornerMin()/CornerMax() (not Get()) -- OCP >= 8.0 changed
        # Get()'s own return type to an unregistered C++ struct
        # pybind11 can't convert, but these two stayed plain gp_Pnt on
        # both versions.
        pmin, pmax = box.CornerMin(), box.CornerMax()
        return GBoundBox(pmin.X(), pmin.Y(), pmin.Z(), pmax.X(), pmax.Y(), pmax.Z())

    def center_of_mass(self) -> GVector:
        return _to_gvector(_volume_props(self.__native__).CentreOfMass())

    def find_interior_point(self) -> GVector | None:
        """Same algorithm as _freecad_impl.py's GSolid.find_interior_point
        (center of mass first, then probe inward from each face along
        its inward normal) -- see that docstring for why this strategy
        was chosen over sampling/octree alternatives."""
        native = self.__native__
        first_shape = self.__shapes__[0]
        point = _volume_props(first_shape).CentreOfMass()
        classifier = BRepClass3d_SolidClassifier(native)
        classifier.Perform(point, POINT_CLASSIFY_TOL)
        if classifier.State() == TopAbs_IN:
            return _to_gvector(point)

        volume = abs(_volume_props(native).Mass())
        length = 0.5 * volume**0.33333
        fexp = TopExp_Explorer(native, TopAbs_FACE)
        while fexp.More():
            face = TopoDS.Face(fexp.Current())
            umin, umax, vmin, vmax = BRepTools.UVBounds_s(face)
            u = 0.5 * (umin + umax)
            v = 0.5 * (vmin + vmax)
            classifier2d = _FClass2d(face, POINT_CLASSIFY_TOL)
            if classifier2d.Perform(gp_Pnt2d(u, v)) != 1:  # inside the trimmed domain
                surf = BRep_Tool.Surface_s(face)
                props = GeomLProp_SLProps(surf, u, v, 1, GEOM_PROP_TOL)
                pos = props.Value()
                normal = props.Normal()
                if face.Orientation() == 1:
                    normal = normal.Reversed()
                normal = normal.Reversed()  # inward
                d = length
                for _ in range(12):
                    d = d * 0.5
                    probe = gp_Pnt(pos.X() + d * normal.X(), pos.Y() + d * normal.Y(), pos.Z() + d * normal.Z())
                    classifier.Perform(probe, POINT_CLASSIFY_TOL)
                    if classifier.State() == TopAbs_IN:
                        return _to_gvector(probe)
            fexp.Next()
        return None

    def faces_sharing_edge(self, edge: GEdge) -> list[GFace]:
        matches = []
        fexp = TopExp_Explorer(self.__native__, TopAbs_FACE)
        while fexp.More():
            face = TopoDS.Face(fexp.Current())
            eexp = TopExp_Explorer(face, TopAbs_EDGE)
            found = False
            while eexp.More() and not found:
                if TopoDS.Edge(eexp.Current()).IsSame(edge.__native__):
                    matches.append(face)
                    found = True
                eexp.Next()
            fexp.Next()
        return [GFace(f) for f in matches]

    def is_valid(self) -> bool:
        return BRepCheck_Analyzer(self.__native__).IsValid()

    def fix(self, tolerance: float) -> "GSolid":
        # Thin wrapper -- see _native_fix's own docstring for the full,
        # hard-won history of every step in this repair (UnifyEdges-only-
        # when-already-valid, UnifyFaces' confirmed native-crash risk kept
        # on unconditionally per explicit user decision, the fallback
        # repair running on the original native shape rather than
        # UnifyEdges' own possibly-corrupted output). Extracted to a
        # module-level, native-in/native-out function so
        # Gload_and_process_step/Gcheck_and_repair can call it without
        # ever constructing a GSolid first -- one copy of this fragile
        # logic, not two to keep in sync.
        return GSolid(_native_fix(self.__native__, tolerance))

    def reverse(self) -> "GSolid":
        return GSolid(BRepBuilderAPI_Copy(self.__native__).Shape().Reversed())

    def refine(self, rel_tol: float = NATIVE_VOL_RATIO_TOL) -> "GSolid":
        """See the freecad engine's GSolid.refine docstring -- same
        volume-invariance guard (`rel_tol`, default 1e-6), using
        `_unify_same_domain_safe` (`_native_utils.py`) as the
        removeSplitter() equivalent.

        **`ConeSphere.stp`'s own access-violation crash -- RESOLVED AT
        THE ROOT, 2026-11-07, branch `unified_healing`, superseding the
        "accepted permanent limitation" framing this docstring used to
        carry** (the extensive history below is kept for the record,
        not because the crash is still open). Per direct user
        instruction ("volver a investigar el crash... a lo mejor hay
        que considerar otra herramienta"), re-investigated from scratch
        rather than continuing to work around it: isolated, via direct
        bisection (minimal reproducer: a 2-face compound, no solid
        needed), to EXACTLY `UnifyFaces=True` (confirmed under BOTH
        occ/ocp, OCCT 7.9.3 -- `UnifyEdges`/`ConcatBSplines` alone or
        together never crash, matching the already-documented
        `envelope_structure.stp`/`find_degenerate_plane_faces` signature,
        not the OLDER, pre-OCCT-7.9 "isolated to UnifyEdges" note this
        docstring used to carry, itself already flagged below as likely
        stale). The real mechanism: `ConeSphere.stp`'s one solid is a
        cored spherical shell (2 concentric spheres, R=17.53/21.08)
        whose inner sphere is EXACTLY tangent to a coaxial R=17.53
        cylinder -- the project's own founding motivating tangency bug,
        just on a sphere/cylinder pair instead of the original cube-
        corner/cylinder one. The outer sphere (R=21.08) is split into 3
        wedge faces; bisecting pairs of them found the crash fires
        EXACTLY when `UnifyFaces` tries to merge a face with NO native
        OCCT *degenerate* edge (a pole placeholder, see
        `find_degenerate_plane_faces`'s own docstring) into an ADJACENT
        face on the SAME analytic sphere that DOES carry one -- a pair
        where BOTH or NEITHER face has a degenerate edge merges safely
        (confirmed: the inner sphere's own 2 wedges, both degenerate,
        merge fine; 2 of the outer sphere's 3 wedges, both degenerate,
        merge fine too). The prior investigation's own exhaustive knob
        list (below) never actually tried `ShapeUpgrade_
        UnifySameDomain.KeepShape(edge)` -- "Sets the shape for avoid
        merging of the faces/edges... If the shape is an edge it
        forbids merging of connected faces" (the header's own exact
        words) -- which is precisely the surgical tool for this
        signature: pass it the two faces' own SHARED edge, and
        `UnifyFaces=True` completes safely while still merging
        everything else that's actually safe to merge (confirmed on the
        real fixture: 6 faces -> 4, exact volume match, `BRepCheck`
        valid). `_native_utils.py::_degenerate_pole_keep_edges` finds
        every such pair generically (any sphere/cone/torus, not just
        this one fixture's spheres) and `_unify_same_domain_safe` wires
        `KeepShape` in automatically for every `UnifyFaces=True` call in
        this package -- see both functions' own docstrings.

        **Everything below this point is the now-superseded investigation
        history, kept for the record (what was tried, in what order, and
        why each attempt looked reasonable at the time) -- not a
        currently-accurate account of this crash's status.**

        UnifyFaces=True is a confirmed native-crash source (access
        violation, not a catchable Python exception -- no try/except
        below can recover from it, unlike the Standard_Failure cases
        further down): reproduced live, 2026-08-23, on
        Solidos/test_models/Mixed/ConeSphere.stp's own valid, loaded
        solid, deterministically, both via keyword and positional
        arguments. UnifyEdges=True/UnifyFaces=False completes cleanly on
        the identical input (same volume, still valid) -- this directly
        contradicts an earlier note in this same docstring (and in
        CLAUDE.md's own Phase-4 history) that isolated the crash to
        UnifyEdges specifically; that isolation was not reproduced this
        session and was very likely a stale/reversed finding from an
        earlier OCCT build or a keyword-argument mixup (this
        constructor's own argument order is confirmed swapped relative
        to pythonocc-core -- see this file's module docstring).

        Disabling UnifyFaces here (2026-08-23) was reverted the next day
        (2026-08-24), per explicit user decision, once a 100-file
        test_models corpus differential run showed it silently broke
        cyl_cone.stp/rev_pipe.stp/rc3.stp/TVA_final_allencl's RevCC
        chain-detection -- all 4 depend on UnifyFaces=True's own face
        merging and had already been individually fixed and verified
        earlier in this project's history. Trading 4 known-good files
        for 1 known-bad one is the wrong direction; UnifyFaces=True
        stays on unconditionally (now, as of the fix above, genuinely
        safely -- not merely "unconditionally despite the crash risk").
        Every documented `ShapeUpgrade_UnifySameDomain` configuration
        knob exposed by OCP OTHER than `KeepShape` -- SetSafeInputMode,
        AllowInternalEdges, SetAngularTolerance tight/loose,
        SetLinearTolerance, running on a BRepBuilderAPI_Copy first,
        ConcatBSplines=False, UnifyEdges=False alone -- was tried by an
        earlier investigation and still crashed; confirmed the crash
        occurs inside Build() itself, before Shape() is ever called, so
        no Python-level recovery was possible without avoiding the
        dangerous merge BEFORE calling Build() at all (the FreeCAD
        engine was unaffected throughout, since it uses
        Part.Shape.removeSplitter() rather than this OCCT-7.9.x-specific
        function -- freecad itself is now retired, see CLAUDE.md).

        KNOWN GAP: a hang (not a crash) under UnifyEdges=True was also
        historically reported for this same file under pythonocc-core
        (not OCP) -- not re-verified this session, left as-is since
        UnifyEdges stays enabled here.

        A second, distinct failure mode of the same underlying fragility
        -- unify.Build() outright raising rather than hanging or silently
        mis-refining -- was hit on real geometry in hylife-v06.stp (a
        >300-solid real model) under this engine as StdFail_NotDone, and
        separately on SCDR_90.stp (Solidos/BadCAD_decomposition -- a
        long-documented, pre-existing tangency/non-manifold case, see
        CLAUDE.md's own extensive history on this file) as a plain
        OCP.Standard.Standard_Failure ("Courbes non jointives") --
        confirmed live that StdFail_NotDone is NOT a Python subclass of
        Standard_Failure in OCP's bindings (issubclass() is False despite
        the C++ inheritance), so catching only one does not catch the
        other. OCCT can raise any number of Standard_* failure subtypes
        for a genuinely malformed unify attempt; caught broadly here
        (matching the sibling occ/freecad implementations' own equally
        broad catches for this exact function) and treated the same way
        as the volume-mismatch case: fall back to the untouched original
        shape.

        Pre-heal gate (2026-10-14, see `UNIFY_PREHEAL_TOLERANCE_FLOOR`'s
        own docstring for the full `origSolid_539.stp` finding): when
        this solid carries an inflated BRep tolerance (a BOPAlgo
        tangent-junction weld, the same signature `generic_split`'s own
        heal-retry already recognizes elsewhere), `unify.Build()` is run
        against a `Gheal_topology`-healed copy instead of the raw
        original -- cheap insurance against the exact same
        uncatchable-native-crash class already documented above for
        `ConeSphere.stp`, just a different trigger.

        Second pre-heal signature (2026-10-14, see
        `find_degenerate_plane_faces`'s own docstring for the full
        `envelope_structure.stp` solid-1197 finding): a plane face
        carrying a native OCCT *degenerate* edge is never legitimate (a
        plane has no singular point for such an edge to represent) and
        was confirmed, by direct bisection down to a minimal 2-face
        reproduction, to crash this same `UnifyFaces=True` pass even
        with an unremarkable (not inflated) BRep tolerance -- the
        tolerance-floor check above does not catch it. Checked
        independently of (not instead of) the tolerance floor, since
        the two signatures were confirmed to occur independently of
        each other."""
        source_native = self.__native__
        from .queries import Gsolid_max_tolerance

        needs_preheal = Gsolid_max_tolerance(self) > UNIFY_PREHEAL_TOLERANCE_FLOOR
        if not needs_preheal:
            from ..solid_defects import find_degenerate_plane_faces

            needs_preheal = bool(find_degenerate_plane_faces(self))

        if needs_preheal:
            from .repair import Gheal_topology

            healed = Gheal_topology(self)
            if healed is not None:
                source_native = healed.__native__
        native = source_native
        original_volume = _volume_props(native).Mass()
        copy = BRepBuilderAPI_Copy(native).Shape()
        try:
            refined = _unify_same_domain_safe(copy, True, True, True)
            refined_volume = _volume_props(refined).Mass()
        except Exception:
            if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                raise
            return GSolid(native)
        if not volume_within(refined_volume, original_volume, rel_tol):
            return GSolid(native)
        # ShapeUpgrade_UnifySameDomain can degrade a genuine TopoDS_Solid
        # to a bare TopoDS_Shell that stays BRepCheck-valid (closed) and
        # volume-conserving but is never re-wrapped as a solid -- the
        # same class of bug repair.py's Gsliver_heal/Gcollapse_split_rings/
        # Gtrim_overlapping_coplanar_faces guard against (confirmed live
        # on Big_model_reserved/divertor_cam.stp's own
        # STRUCTURAL_PLATE_2#BYZ2RP_31 solid, 2026-10-07 -- neither
        # BRepCheck_Analyzer nor BRepGProp's volume integral care about
        # the Solid/Shell distinction, so this was invisible until a
        # STEP export round trip exposed it). Reject the refined result
        # rather than silently return a Shell as "the refined solid".
        if not TopExp_Explorer(refined, TopAbs_SOLID).More():
            return GSolid(native)
        return GSolid(refined)

    def translate(self, vector: GVector) -> "GSolid":
        trsf = gp_Trsf()
        trsf.SetTranslation(gp_Vec(vector.x, vector.y, vector.z))
        return GSolid(BRepBuilderAPI_Transform(self.__native__, trsf, True).Shape())

    def rotate(self, axis_point: GVector, axis_dir: GVector, angle_rad: float) -> "GSolid":
        trsf = gp_Trsf()
        axis = gp_Ax1(to_native_vector(axis_point), gp_Dir(axis_dir.x, axis_dir.y, axis_dir.z))
        trsf.SetRotation(axis, angle_rad)
        return GSolid(BRepBuilderAPI_Transform(self.__native__, trsf, True).Shape())

    def export_step(self, filename: str) -> None:
        from .io import _export_shapes_step  # lazy: io.py imports this module too

        _export_shapes_step([self.__native__], filename)

    def copy(self) -> "GSolid":
        return GSolid(BRepBuilderAPI_Copy(self.__native__).Shape())

    def transform_geometry(self, matrix) -> "GSolid":
        """Apply a rigid affine transform (a native gp_Trsf). See
        _freecad_impl.py's own docstring -- not currently used anywhere
        (GEOReverse, this method's only real consumer, is FreeCAD-only),
        kept for backend symmetry."""
        return GSolid(BRepBuilderAPI_Transform(self.__native__, matrix, True).Shape())


# A shape-like argument accepted by generic spatial queries (Gin_contact...).
GShape = GSolid | GFace | GEdge | GShell
