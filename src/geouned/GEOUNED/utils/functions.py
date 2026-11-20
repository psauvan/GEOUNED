#
# Set of useful functions used in different parts of the code
#
import logging
import math
from ...geo.constants import PARAM_ANGLE_TOL, POINT_POINT_TOL, SQUARED_LENGTH_TOL_E8
from .data_constants import twoPi

logger = logging.getLogger("general_logger")

from ...boolean_utils.boolean_function import BoolVariable
from .geometry_gu import ShellFaceGu, is_same_surface
from .geouned_classes import GeounedSurface
from .meta_surfaces import multiplane, get_can_surfaces, get_tcone_surfaces, get_roundcorner_surfaces, get_revConeCyl_surfaces
from .meta_surfaces_utils import (
    commonEdge,
    commonVertex,
    no_convex,
    planar_edges,
    eligible_plane,
    material_direction,
    merge_same_surface_faces,
    is_closed_cylinder_cone,
)
from ..decompose.decom_utils_generator import cks_edge_plane
from ..conversion.cell_definition_functions import cone_apex_plane
from ...geo import GPlane, GCylinder, GCone, GSphere, Gmake_box, surface_geometry
from .basic_functions_part1 import shapes_in_contact


def get_box(comp, enlargeBox):
    # comp is always a GeounedSolid here, whose BoundBox is a GBoundBox
    box = comp.BoundBox.enlarged(enlargeBox)
    return Gmake_box(box.XMin, box.YMin, box.ZMin, box.XMax, box.YMax, box.ZMax)


def get_multiplanes(solidFaces, omit_faces_set=None, tolerances=None):
    """identify and return all multiplanes in the solid."""

    if omit_faces_set is None:
        omit_faces_set = set()
        one_value_return = False
    else:
        one_value_return = True

    planes = []
    for f in solidFaces:
        if isinstance(f.Surface, GPlane):
            planes.append(f)

    multiplane_list = []
    multiplane_objects = []

    for p in planes:
        if p.Index in omit_faces_set:
            continue
        if not eligible_plane(p, tolerances):
            continue
        mp_plane_index = set()
        mplanes = multiplane(p, planes, mp_plane_index, tolerances)
        if len(mplanes) != 1:
            if no_convex(mplanes, tolerances=tolerances):
                mp_params = build_multip_params(mplanes, tolerances=tolerances)
                mp = GeounedSurface(("MultiPlane", mp_params))
                if mp.Surf.PlaneNumber < 2:
                    continue
                for pp in mplanes:
                    omit_faces_set.add(pp.Index)
                multiplane_list.append(mplanes)
                multiplane_objects.append(mp)

    if one_value_return:
        return multiplane_objects
    else:
        return multiplane_objects, omit_faces_set


def get_Can(solidFaces, canface_index=None, *, tolerances):
    """identify and return all can type in the solid."""

    if canface_index is None:
        canface_index = set()
        one_value_return = False
    else:
        one_value_return = True

    can_list = []
    for f in solidFaces:
        if isinstance(f.Surface, GCylinder):
            if f.Index in canface_index:
                continue
            cs, surfindex = get_can_surfaces(f, solidFaces, tolerances=tolerances)
            if cs is not None:
                params = build_can_params(cs, tolerances=tolerances)
                if params is not None:
                    gc = GeounedSurface(("Can", params, f.Orientation))
                    can_list.append(gc)
                    canface_index.update(surfindex)

    if one_value_return:
        return can_list
    else:
        return can_list, canface_index


def get_TCone(solidFaces, Tconeface_index=None, *, tolerances):
    """identify and return all can type in the solid."""

    if Tconeface_index is None:
        Tconeface_index = set()
        one_value_return = False
    else:
        one_value_return = True

    tcone_list = []
    for f in solidFaces:
        if isinstance(f.Surface, GCone):
            if f.Index in Tconeface_index:
                continue
            cs, surfindex = get_tcone_surfaces(f, solidFaces, tolerances=tolerances)
            if cs is not None:
                gc = GeounedSurface(("TCone", build_tcone_params(cs), f.Orientation))
                tcone_list.append(gc)
                Tconeface_index.update(surfindex)

    if one_value_return:
        return tcone_list
    else:
        return tcone_list, Tconeface_index


def get_roundCorner(solidFaces, cornerface_index=None, solid=None, *, tolerances):
    """identify and return all roundcorner type in the solid."""
    if cornerface_index is None:
        cornerface_index = set()
        one_value_return = False
    else:
        one_value_return = True

    corner_list = []
    for f in solidFaces:
        if isinstance(f.Surface, GCylinder):
            if f.Index in cornerface_index:
                continue
            rc, surfindex = get_roundcorner_surfaces(f, solidFaces, {f.Index}, solid=solid, tolerances=tolerances)
            if rc is not None:
                cornerface_index.update(surfindex)
                rc_list, plane_list, multi_round, orientation, closed_set = build_roundC_params(rc, tolerances=tolerances)
                if not multi_round:
                    corner_list.extend(rc_list)
                else:
                    # closed_set (True/False, see build_roundC_params) is
                    # kept on the MultiRoundCorner itself -- like a
                    # MultiPlane, an open (closed_set=False), Reversed
                    # MultiRoundCorner is a genuine local non-convexity in
                    # the solid, and a RevCC segment bordering one of its
                    # own shared junction planes needs the same
                    # AdjacentMultiplanePlanes OR-escape treatment (see
                    # cell_definition.py::simple_solid_definition).
                    gc = GeounedSurface(("MultiRoundCorner", (rc_list, plane_list, orientation, closed_set)))
                    corner_list.append(gc)

    if one_value_return:
        return corner_list
    else:
        return corner_list, cornerface_index


def _raw_u_full_turn(shape):
    """Whether `shape`'s own raw U-parameter span is a full turn --
    the same formula `is_closed_cylinder_cone` itself uses as its
    fallback for a single `GFace`, called directly here instead,
    bypassing `_is_closed_by_winding`'s own prior check.

    `_is_closed_by_winding` walks a face's real boundary loop and can
    legitimately disagree with the raw parametrization (that's its own
    purpose -- a face whose *parameter domain* spans a full turn isn't
    always a genuine closed revolution, e.g. a non-rectangular trim
    within that domain). But for deciding whether some OTHER,
    disjoint face already closes off this same analytic surface
    elsewhere in the solid (`get_reversed_cone_cylinder`'s own
    disjoint-closed-counterpart check), the raw span is the more
    reliable signal: confirmed live, Big_model_reserved/divertor_cam.stp's
    FLANGE_FMU_DIV#BYZ2KS_31 piece0, 2026-10-07 -- a genuinely
    full-circle R=2mm cylinder face (raw U span exactly 2*pi) still read
    as `_is_closed_by_winding`-"not closed", which let a disjoint,
    real-but-tiny (0.32mm^2) arc of the SAME cylinder elsewhere in the
    solid wrongly trigger its own RevCC construction instead of being
    recognized as redundant with the already-closed main face."""
    if type(shape) is ShellFaceGu:
        return is_closed_cylinder_cone(shape)
    umin, umax, vmin, vmax = shape.ParameterRange
    return umax - umin > twoPi - PARAM_ANGLE_TOL


def get_reversed_cone_cylinder(solidFaces, multiplanes, tolerances, conecylface_index=None):
    if conecylface_index is None:
        conecylface_index = set()
        one_value_return = False
    else:
        one_value_return = True

    conecyl_list = []
    for f in solidFaces:
        if f.Index in conecylface_index:
            continue
        if isinstance(f.Surface, (GCylinder, GCone)):
            if f.Orientation == "Reversed":
                revcc_shell = merge_same_surface_faces(f, solidFaces, tolerances=tolerances)
                if is_closed_cylinder_cone(revcc_shell):
                    continue
                # The solid can carry two genuinely disjoint (not
                # physically connected) face groups on the exact same
                # analytic cylinder/cone surface -- e.g. a surface reused
                # at two different extents of the part -- one open, one
                # closed. A closed group needs no additional plane at
                # all (see this function's own Cylinder/Cone branch
                # comment in cell_definition.py: "closed reversed
                # orientation doesn't need additional plane"); the open
                # group here has no way to tell that its own cylinder is
                # already fully, correctly bounded elsewhere by that
                # closed group, so building a RevCC closing plane for it
                # produces a plane that cuts the solid in the wrong
                # place entirely (confirmed live, Big_model_reserved/
                # divertor_cam.stp's own FLANGE_FMU_DIV#BYZ2KS_31 piece0,
                # 2026-10-07: a R=2mm pin-hole cylinder has one closed
                # loop and one disjoint open arc on the same surface).
                # The closed group always takes priority: skip RevCC
                # construction for the open one entirely and omit its
                # own faces, exactly like an already-handled face.
                revcc_indexes = revcc_shell.Indexes if type(revcc_shell) is ShellFaceGu else {f.Index}
                has_disjoint_closed_counterpart = False
                for g in solidFaces:
                    if g.Index in revcc_indexes:
                        continue
                    if not is_same_surface(f.Surface, g.Surface, tolerances=tolerances):
                        continue
                    other_shell = merge_same_surface_faces(g, solidFaces, tolerances=tolerances)
                    if _raw_u_full_turn(other_shell):
                        has_disjoint_closed_counterpart = True
                        break
                if has_disjoint_closed_counterpart:
                    conecylface_index.update(revcc_indexes)
                    continue
                rcc, closed_set = get_revConeCyl_surfaces(revcc_shell, solidFaces, multiplanes, conecylface_index, tolerances)
                if rcc:
                    gc = GeounedSurface(("ReversedConeCylinder", build_RCC_params(rcc), closed_set))
                    conecyl_list.append(gc)

    if one_value_return:
        return conecyl_list
    else:
        return conecyl_list, conecylface_index


def _first_common_edge(face1, face2):
    """The first real edge shared between `face1`/`face2`, or `None` --
    `commonEdge`'s own return shape differs when `face1` is a
    `ShellFaceGu` (a `(edges, face)` tuple) vs a plain face (a bare edge
    list), so this normalizes both to "just the edge" for a caller that
    only needs one real, already-existing tangent edge to reuse (the
    'sewing composite surface' branch's own point 3)."""
    result = commonEdge(face1, face2)
    edges = result[0] if isinstance(result, tuple) else result
    return edges[0] if edges else None


def _common_edges(face1, face2, *, outer2_only=True):
    """Every real edge shared between `face1`/`face2` (never just the
    first) -- same `ShellFaceGu`-vs-plain-face return-shape
    normalization as `_first_common_edge`, kept for a caller whose
    shared boundary may legitimately be a single CLOSED curve
    represented as more than one edge segment (e.g. a Can/TCone's own
    closing circle/ellipse between the cone/cylinder and each closing
    plane -- the 'sewing composite surface' branch's own point 3,
    generalized from a single straight generatrix line). `outer2_only`
    mirrors `get_can_surfaces`'s own `commonEdge(..., outer2_only=False)`
    call: a closing plane can share its boundary with the cone/cylinder
    via its own INNER wire (a washer), not just its outer one."""
    result = commonEdge(face1, face2, outer1_only=True, outer2_only=outer2_only)
    edges = result[0] if isinstance(result, tuple) else result
    return edges or []


def _index_of_plane(plane_list, plane, tolerances):
    """Index of the first GeounedSurface plane of `plane_list` that is the same oriented plane as `plane`, else None."""
    for i, other in enumerate(plane_list):
        if surface_geometry.is_same_oriented_plane_surface(other.Surf, plane.Surf, tolerances):
            return i
    return None


def build_roundC_params(rc_list, *, tolerances):

    roundcorner_list = []
    plane_list = []
    rc_planes = []
    extra_planes = []
    var_id = 0

    for cyl, p1, p2, gpa, corner_points, config_orientation in rc_list:
        config, fwd_corner = config_orientation
        cylOnly = GeounedSurface(("CylinderOnly", (cyl.Surface.Center, cyl.Surface.Axis, cyl.Surface.Radius, 1.0, 1.0)))
        var_id += 1
        cylOnly.bVar = BoolVariable(var_id)

        if gpa is not None:
            index = _index_of_plane(plane_list, gpa, tolerances)
            if index is not None:
                gpa.bVar = plane_list[index].bVar
            else:
                var_id += 1
                gpa.bVar = BoolVariable(var_id)
            if cyl.Orientation == "Forward":
                gpextra = GeounedSurface(("Plane", (gpa.Surf.Position, -gpa.Surf.Axis, 1.0, 1.0, False)))
            else:
                gpextra = gpa
            extra_planes.append(gpextra)
        gcyl = GeounedSurface(("Cylinder", (cylOnly, gpa), cyl.Orientation))

        p1Axis = p1.Surface.Axis if p1.Orientation == "Reversed" else -p1.Surface.Axis
        p2Axis = p2.Surface.Axis if p2.Orientation == "Reversed" else -p2.Surface.Axis

        gp1 = GeounedSurface(("Plane", (p1.CenterOfMass, p1Axis, 1.0, 1.0)))
        gp2 = GeounedSurface(("Plane", (p2.CenterOfMass, p2Axis, 1.0, 1.0)))

        index = _index_of_plane(plane_list, gp1, tolerances)
        if index is not None:
            gp1.bVar = plane_list[index].bVar
        else:
            var_id += 1
            gp1.bVar = BoolVariable(var_id)
            rc_planes.append(p1)

        if not surface_geometry.is_same_oriented_plane_surface(gp1.Surf, gp2.Surf, tolerances):
            index = _index_of_plane(plane_list, gp2, tolerances)
            if index is not None:
                gp2.bVar = plane_list[index].bVar
            else:
                var_id += 1
                gp2.bVar = BoolVariable(var_id)
                rc_planes.append(p2)
            plane_list.extend((gp1, gp2))
        else:
            plane_list.append(gp1)
            rc_planes.append(p2)

        # The real tangent edges (one per plane) and a point on the
        # cylinder's own real, un-oversized face -- found here, from the
        # same real `cyl`/`p1`/`p2` face objects this function already
        # has in scope, purely to be carried forward on RoundCornerParams
        # for the "sewing composite surface" branch's own construction
        # (geo/{occ,ocp}/sewn_composite.py::Gmake_sewn_round_corner_cylinder)
        # -- never recomputed analytically, point 3 of that design.
        edge1 = _first_common_edge(cyl, p1)
        edge2 = _first_common_edge(cyl, p2)
        cyl_hint = cyl.CenterOfMass
        params = (gcyl, (gp1, gp2), config, edge1, edge2, cyl_hint)

        orientation = "Forward" if fwd_corner else "Reversed"
        rc = GeounedSurface(("RoundCorner", params, orientation))
        roundcorner_list.append(rc)

    multi_round = False
    orientation = None
    closed_set = None
    # A group is a MultiRoundCorner candidate exactly when it chains more
    # than one real corner (cylinder) -- not "more than 2 raw planes":
    # a corner whose own two boundary planes coincide (p1==p2, the
    # "aligned planes" case below) contributes only 1 entry to plane_list,
    # so e.g. 2 chained corners can still raw-collapse to as few as 1-2
    # total plane_list entries, and used to be wrongly skipped here.
    if len(rc_list) > 1:
        i = 0
        while i < len(plane_list) - 1:
            pi = plane_list[i]
            n = len(plane_list) - 1
            for j, pj in enumerate(reversed(plane_list[i + 1 :])):
                if surface_geometry.is_same_oriented_plane_surface(pi.Surf, pj.Surf, tolerances):
                    del plane_list[n - j]
            i += 1

        multi_round = True

        # check if closed set of RC: a plane touched by only 1 corner is a
        # loose/open end; a plane touched by 2 is an internal junction. A
        # closed ring has every one of its own planes at degree 2 -- no
        # count-based shortcut (e.g. corner count == plane count) is
        # equivalent to this in general (several independent, non-
        # contiguous corners bounding the same physical wall is neither a
        # closed ring nor a simple open chain, but can still coincidentally
        # match such a count) -- so this walks the real per-plane degree
        # directly, same test as before this function's own gate widened
        # to also cover small (1-2 distinct plane) groups.
        closed_set = True
        for p in rc_planes:
            count = 0
            for cyl, p1, p2, _, _, _ in rc_list:
                if surface_geometry.is_same_plane_surface(
                    p1.Surface, p.Surface, tolerances
                ) or surface_geometry.is_same_plane_surface(p2.Surface, p.Surface, tolerances):
                    count += 1
                    if count == 2:
                        break
            if count == 1:
                closed_set = False
                break

        if len(plane_list) > 1:
            # convex_planes needs every plane actually bounding the group,
            # not just the shared corner planes (plane_list): each
            # cylinder's own closing plane (gpa/extra_planes, already used
            # per-corner as `pcid` in multi_round_corner_region) also
            # constrains the group's real shape. With only the 2-3 shared
            # corner planes, the convexity/turning-consistency check can be
            # too under-determined to ever fail (confirmed on a real
            # fixture: 3 shared planes alone always passed as "convex",
            # while the same 3 planes plus their 3 per-cylinder closing
            # planes correctly failed) -- plane_list itself (the group's
            # own top-level AND/OR terms) is left untouched, only the
            # convexity/orientation *test* sees the richer set.
            convexity_planes = list(plane_list)
            for p in extra_planes:
                if _index_of_plane(convexity_planes, p, tolerances) is None:
                    convexity_planes.append(p)

            # Orientation still comes from the bounding planes -- same
            # centroid + reference-direction formula convex_planes itself
            # uses, kept here since it's unaffected by whether the group
            # turns out convex or not (that part is now points-based,
            # below).
            center = convexity_planes[0].Surf.Position
            for p in convexity_planes[1:]:
                center = center + p.Surf.Position
            center = center / len(convexity_planes)
            ref = convexity_planes[0].Surf.Position - center
            ref = (ref - cyl.Surface.Axis * ref.dot(cyl.Surface.Axis)).normalized()
            orientation = "Forward" if convexity_planes[0].Surf.Axis.dot(ref) < 0 else "Reversed"
            if len(convexity_planes) < 3 and closed_set:
                # see convex_planes's own docstring for this exact case
                orientation = "Reversed"

            point_sets = [corner_points for _, _, _, _, corner_points, _ in rc_list]
            multi_round = surface_geometry.convex_round_corner_points(point_sets, cyl.Surface.Axis)

        if multi_round:
            if len(plane_list) > 1:
                cylinder_list = []
                # for rc in roundcorner_list:
                #    cylinder_list.append(rc.Surf.Cylinder)
                # roundcorner_list = cylinder_list
                center = plane_list[0].Surf.Position
                for p in plane_list[1:]:
                    center = center + p.Surf.Position
                center = center / len(plane_list)
                dotvalue = p.Surf.Axis.dot(p.Surf.Position - center)
                if abs(dotvalue) < POINT_POINT_TOL:  # aligned planes (point-to-plane distance)
                    orientation = rc.Surf.Cylinder.Orientation
                else:
                    orientation = "Reversed" if dotvalue > 0 else "Forward"
            else:
                # Deduplication above can collapse plane_list down to a
                # single shared plane -- e.g. several independent,
                # non-contiguous cylinders (not merge-able by
                # merge_same_surface_faces, since they don't actually
                # touch each other) that each individually bound against
                # the same physical wall. There's no second plane to
                # derive a group-relative orientation from (convex_planes
                # itself needs >= 2 points), so fall back to the
                # last-processed corner's own already-computed cylinder
                # orientation, exactly like the "aligned planes" case
                # above already does.
                orientation = rc.Surf.Cylinder.Orientation
    params = (roundcorner_list, plane_list, multi_round, orientation, closed_set)
    return params


def build_RCC_params(rc):
    # Each chain segment (cylinder or cone) becomes a Tier-2 "Cylinder"/
    # "Cone" GeounedSurface, bundling its own additional plane directly
    # (and, for a cone, its own ApexPlane) -- MetaSurfacesDict.add_reversedCC
    # reads these straight off each element to build the RevCC's boolean
    # region (n=1: AND[s,p]; n>1: AND[OR[all p_i], AND(OR[s_i,-p_i])]),
    # so no separate plane-grouping/orientation bookkeeping is needed here
    # any more.
    #
    # mp_planes (from get_join_cone_cyl's _find_adjacent_multiplane_planes,
    # a real curved-edge topological-adjacency walk, not a coincident-point
    # heuristic) lists the real component planes -- of a MultiPlane, or of
    # an open/Reversed MultiRoundCorner, see cell_definition.py -- physically
    # bordering each segment's own cylinder/cone -- since the RevCC's
    # cylinders/cones are all near-coaxial, the same real plane can
    # genuinely be found adjacent to more than one segment.
    # _find_adjacent_multiplane_planes always returns the same GeounedSurface
    # object reference for the same real match, so a plain identity check is
    # enough to dedupe, no geometric comparison (is_same_plane) needed here.
    cylcones = []
    adjacent_mp_planes = []
    for cc in rc:
        if cc.Type == "Cylinder":
            cylOnly, plane, mp_planes = cc.Params
            gcylcone = GeounedSurface(("Cylinder", (cylOnly, plane)))
        else:
            cone, apexPlane, plane, mp_planes = cc.Params
            gcylcone = GeounedSurface(("Cone", (cone, apexPlane, plane)))
        cylcones.append(gcylcone)

    return cylcones, mp_planes


def _closing_plane(cyl, edges, kind, secondary, *, tolerances):
    """The plane closing a Can/RoundCorner-style secondary surface off
    against cyl's own boundary. A real circular/elliptical tangency
    (planar_edges) already has an exact plane through its curve's own
    center (cks_edge_plane) -- kept as-is. A non-planar (generally
    BSpline) tangency has no such center; the plane there is computed
    analytically from the two real surfaces themselves, not guessed
    from the tangency curve's shape -- see
    surface_geometry.find_can_plane. Returns None if that analytic
    computation finds the main cylinder isn't actually split into two
    disjoint pieces by the secondary surface -- the caller must treat
    that as "this isn't a valid Can", not fall back to a guess."""
    if planar_edges(edges, tolerances=tolerances):
        return cks_edge_plane(cyl, edges)
    result = surface_geometry.find_can_plane(cyl.Surface.Center, cyl.Surface.Axis, cyl.Surface.Radius, kind, secondary)
    if result is None:
        return None
    position, normal = result

    # find_can_plane's normal comes from a cross product, which has no
    # preferred sign of its own -- cks_edge_plane's own convention
    # ("positive plane direction toward material", enforced there via
    # the identical material_direction-based check) has to be applied
    # here too, since find_can_plane never sees a real edge/face to
    # derive it from.
    edge = edges[0]
    p0, p1 = edge.ParameterRange
    pos = edge.value_at(0.5 * (p0 + p1))
    vect, _ = material_direction(pos, cyl, edge)
    if normal.dot(vect) < 0:
        normal = -normal

    return GeounedSurface(("Plane", (position, normal, 1.0, 1.0)))


def build_can_params(cs, *, tolerances):
    cyl_in, sr1, sr2 = cs
    shell = type(cyl_in) is ShellFaceGu
    if not shell:
        cyl = cyl_in
    else:
        cyl = cyl_in.Faces[0]

    bsurf = []
    sid = 0
    # The real edges shared between the cylinder (cyl_in, possibly a
    # merged ShellFaceGu) and each closing surface -- carried forward on
    # CanParams for the "sewing composite surface" branch's own
    # construction (geo/{occ,ocp}/sewn_composite.py::Gmake_sewn_can)
    # instead of build_complex_shape, mirroring build_tcone_params's own
    # Edge1/Edge2. Captured for every branch, including Plane (which
    # otherwise never needs the real edges for its own boolean-algebra
    # construction below).
    edge_lists = []
    # The closing face `s`'s own COMPLETE real boundary (every edge of
    # the actual face in the solid, not just the one shared with the
    # cylinder) -- also carried forward on CanParams, for the same
    # sewing branch's own cap construction. Confirmed directly by the
    # user, 2026-10-26: a cone (or any other) closing surface's real
    # face in the solid already encodes its own true extent exactly
    # (a frustum's own 2 real circular edges, or a genuine apex vertex
    # if the face really does narrow to a point) -- reusing it exactly
    # is simpler and more robust than reconstructing a pole/apex
    # boundary analytically (which the sewing branch tried first, see
    # geo/ocp/sewn_composite.py's own module docstring, and which the
    # existing boolean-definition code below never needed either: a
    # Can's own cone branch always closes the region with an
    # additional PLANE -- `cone_apex_plane`/`_closing_plane` -- never
    # by treating the apex as a topological boundary).
    face_edge_lists = []
    for s, r, omit in (sr1, sr2):
        if type(s.Surface) is GPlane:
            if shell:
                edges, _ = commonEdge(cyl_in, s, outer1_only=True, outer2_only=False)
            else:
                edges = commonEdge(cyl, s, outer1_only=True, outer2_only=False)
            normal = -s.Surface.Axis if s.Orientation == "Forward" else s.Surface.Axis
            if r == "OR":
                normal = -normal  # plane axis toward cylinder center
            if not omit:
                normal = -normal  # virtual can surface
            gs = GeounedSurface(("Plane", (s.Surface.Position, normal, 1.0, 1.0)))
            sid += 1
            gs.bVar = BoolVariable(sid)

        elif type(s.Surface) is GCylinder:
            if shell:
                edges, cyl = commonEdge(cyl_in, s, outer1_only=True, outer2_only=False)
            else:
                edges = commonEdge(cyl, s, outer1_only=True, outer2_only=False)

            if r is None:
                # adjacent cylinder has same radius and is parallel to cylinder --
                # this is a continuation of the same analytic surface, not a
                # split-by-a-different-surface Can, so the tangency-curve-only
                # plane (cks_edge_plane) is still the right tool here.
                pa = cks_edge_plane(cyl, edges)
                if pa is not None:
                    sid += 1
                    pa.bVar = BoolVariable(sid)
                r = "AND" if s.Orientation == "Forward" else "OR"
                gs = GeounedSurface(("Plane", (pa.Surf.Position, pa.Surf.Axis, 1.0, 1.0)))
                gs.bVar = pa.bVar
            else:
                pa = _closing_plane(cyl, edges, "cylinder", s.Surface, tolerances=tolerances)
                if pa is None:
                    return None
                sid += 1
                pa.bVar = BoolVariable(sid)

                cylOnly = GeounedSurface(("CylinderOnly", (s.Surface.Center, s.Surface.Axis, s.Surface.Radius, 1.0, 1.0)))
                sid += 1
                cylOnly.bVar = BoolVariable(sid)

                if omit:
                    orientation = s.Orientation
                else:
                    orientation = "Reversed" if s.Orientation == "Forward" else "Forward"

                gs = GeounedSurface(("Cylinder", (cylOnly, pa), orientation))

        elif type(s.Surface) is GCone:
            if shell:
                edges, cyl = commonEdge(cyl_in, s, outer1_only=True, outer2_only=False)
            else:
                edges = commonEdge(cyl, s, outer1_only=True, outer2_only=False)

            coneOnly = GeounedSurface(("ConeOnly", (s.Surface.Apex, s.Surface.Axis, s.Surface.SemiAngle, 1.0, 1.0)))
            sid += 1
            coneOnly.bVar = BoolVariable(sid)

            # apex distance from cylinder axis
            cp = s.Surface.Apex - cyl.Surface.Center
            a = cyl.Surface.Axis
            alpha = cp.dot(a)
            sqr = cp.dot(cp) - alpha * alpha
            if abs(sqr) < SQUARED_LENGTH_TOL_E8:
                adist = 0
            else:
                adist = math.sqrt(sqr)

            if adist < cyl.Surface.Radius:
                apexPlane = cone_apex_plane(s, tolerances)
                if apexPlane is not None:
                    sid += 1
                    apexPlane.bVar = BoolVariable(sid)
                pa = None
            else:
                apexPlane = None
                pa = _closing_plane(cyl, edges, "cone", s.Surface, tolerances=tolerances)
                if pa is None:
                    return None
                sid += 1
                pa.bVar = BoolVariable(sid)

            if omit:
                orientation = s.Orientation
            else:
                orientation = "Reversed" if s.Orientation == "Forward" else "Forward"

            gs = GeounedSurface(("Cone", (coneOnly, apexPlane, pa), orientation))

        elif type(s.Surface) is GSphere:
            if shell:
                edges, cyl = commonEdge(cyl_in, s, outer1_only=True, outer2_only=False)
            else:
                edges = commonEdge(cyl, s, outer1_only=True, outer2_only=False)

            edges = commonEdge(cyl, s, outer1_only=True, outer2_only=False)
            sphOnly = GeounedSurface(("SphereOnly", (s.Surface.Center, s.Surface.Radius)))
            sid += 1
            sphOnly.bVar = BoolVariable(sid)

            pa = _closing_plane(cyl, edges, "sphere", s.Surface, tolerances=tolerances)
            if pa is None:
                return None
            sid += 1
            pa.bVar = BoolVariable(sid)

            if omit:
                orientation = s.Orientation
            else:
                orientation = "Reversed" if s.Orientation == "Forward" else "Forward"
            gs = GeounedSurface(("Sphere", (sphOnly, pa), orientation))

        edge_lists.append(edges)
        face_edge_lists.append(s.Edges)
        bsurf.append((gs, r))

    cylOnly = GeounedSurface(("CylinderOnly", (cyl.Surface.Center, cyl.Surface.Axis, cyl.Surface.Radius, 1.0, 1.0)))
    sid += 1
    cylOnly.bVar = BoolVariable(sid)
    gcyl = GeounedSurface(("Cylinder", (cylOnly, None), cyl.Orientation))

    return (
        gcyl,
        bsurf[0],
        bsurf[1],
        cyl.Orientation,
        edge_lists[0],
        edge_lists[1],
        face_edge_lists[0],
        face_edge_lists[1],
    )


def build_tcone_params(ks):
    kne_in, p1, p2 = ks
    shell = type(kne_in) is ShellFaceGu
    if not shell:
        kne = kne_in
    else:
        kne = kne_in.Faces[0]

    bsurf = []
    # The real edges shared between the cone (kne_in, possibly a merged
    # ShellFaceGu if the cone face was split into several pieces) and
    # each closing plane -- a TCone's own closing surface is always a
    # plane (get_tcone_surfaces already rejects anything else), and its
    # real boundary with the cone is always a single closed, planar
    # curve (a circle, or an ellipse for an oblique closing plane),
    # possibly represented as more than one edge segment. Found here,
    # from the same real `kne_in`/`s` face objects this function already
    # has in scope, purely to be carried forward on TConeParams for the
    # "sewing composite surface" branch's own construction
    # (geo/{occ,ocp}/sewn_composite.py::Gmake_sewn_tcone) -- never
    # recomputed analytically, the same point 3 of that design already
    # used for RoundCorner/MultiPlane.
    edge_lists = []
    sid = 0
    for s, r, omit in (p1, p2):
        edge_lists.append(_common_edges(kne_in, s, outer2_only=False))
        normal = -s.Surface.Axis if s.Orientation == "Forward" else s.Surface.Axis
        if r == "OR":
            normal = -normal  # plane axis toward cone center
        if not omit:
            normal = -normal  # virtual can surface
        gs = GeounedSurface(("Plane", (s.Surface.Position, normal, 1.0, 1.0)))
        sid += 1
        gs.bVar = BoolVariable(sid)
        bsurf.append((gs, r))

    coneOnly = GeounedSurface(("ConeOnly", (kne.Surface.Apex, kne.Surface.Axis, kne.Surface.SemiAngle, 1.0, 1.0)))
    sid += 1
    coneOnly.bVar = BoolVariable(sid)
    gcone = GeounedSurface(("Cone", (coneOnly, None, None), kne.Orientation))
    return (gcone, bsurf[0], bsurf[1], edge_lists[0], edge_lists[1])


def _multiplane_chain_order(n, dedup_adjacency):
    """`(ordered_plane_indices, ordered_edges)` if the real adjacency
    graph on the `n` deduplicated planes (`dedup_adjacency`: `{(i, j):
    edge}`, `i < j`, one entry per real junction edge between 2
    DISTINCT deduplicated planes) is a single simple OPEN CHAIN
    (a path) through every one of the `n` planes -- the "sewing
    composite surface" branch's own prerequisite for building the
    MultiPlane's `.shape` by sewing (`build_shape_functions.py::
    makeMultiPlanes`, `geo/{occ,ocp}/sewn_composite.py::
    Gmake_sewn_multiplane_chain`) instead of the box-cut cascade.

    `None` for any other real topology: a plane touched by more than 2
    real neighbors (a branching/star junction), a closed ring (every
    node degree 2, but `len(dedup_adjacency) == n`, not `n - 1`), or a
    disconnected group (shouldn't normally occur -- `multiplane`'s own
    walk only ever grouped these planes together because they ARE all
    connected -- kept as a defensive `None`, not an assumption)."""
    neighbors = {i: [] for i in range(n)}
    for (i, j), e in dedup_adjacency.items():
        neighbors[i].append((j, e))
        neighbors[j].append((i, e))

    if n < 2 or len(dedup_adjacency) != n - 1:
        return None
    if any(len(v) > 2 for v in neighbors.values()):
        return None

    endpoints = [i for i, v in neighbors.items() if len(v) <= 1]
    if len(endpoints) != 2:
        return None

    order = [endpoints[0]]
    edges_order = []
    visited = {endpoints[0]}
    current = endpoints[0]
    while len(order) < n:
        nxt = next((item for item in neighbors[current] if item[0] not in visited), None)
        if nxt is None:
            return None  # disconnected -- not a single chain through every plane
        order.append(nxt[0])
        edges_order.append(nxt[1])
        visited.add(nxt[0])
        current = nxt[0]

    return order, edges_order


def build_multip_params(plane_list, *, tolerances):

    planeparams = []
    plane_dedup_index = []
    edges = []
    material_hints = []

    for p in plane_list:
        # plane = PlaneGu(p)
        # planeparams.append((plane.Position, plane.Axis, plane.dim1, plane.dim2))
        normal = -p.Surface.Axis if p.Orientation == "Forward" else p.Surface.Axis
        gp = GeounedSurface(("Plane", (p.Surface.Position, normal, 1.0, 1.0)))
        same_index = None
        for k, pp in enumerate(planeparams):
            if surface_geometry.is_same_plane_surface(pp.Surf, gp.Surf, tolerances):
                same_index = k
                break
        if same_index is None:
            planeparams.append(gp)
            material_hints.append(p.CenterOfMass)
            same_index = len(planeparams) - 1
        plane_dedup_index.append(same_index)

    ajdacent_planes = [[] for i in range(len(plane_list))]
    dedup_adjacency = {}
    for i, p1 in enumerate(plane_list):
        for j, p2 in enumerate(plane_list[i + 1 :], start=i + 1):
            Edges = commonEdge(p1, p2)
            if Edges:
                e = Edges[0]
                edges.append(e)
                ajdacent_planes[i].append((j, e))
                ajdacent_planes[j].append((i, e))
                di, dj = plane_dedup_index[i], plane_dedup_index[j]
                if di != dj:
                    key = (min(di, dj), max(di, dj))
                    if key not in dedup_adjacency:
                        dedup_adjacency[key] = e

    vertex_list = []
    for i, e1 in enumerate(edges):

        for e2 in edges[i + 1 :]:
            vertex_list.extend(commonVertex(e1, e2))

    vertexes = []
    while len(vertex_list) > 0:
        v = vertex_list.pop()
        n = 0
        for vi in reversed(vertex_list):
            if v == vi:
                n += 1
                vertex_list.remove(vi)
        if n > 0:
            vertexes.append((v, n + 1))

    # "sewing composite surface" branch: a simple open chain through
    # every deduplicated plane can be sewn directly
    # (Gmake_sewn_multiplane_chain) instead of the box-cut cascade --
    # see build_shape_functions.py::makeMultiPlanes. None of these 3
    # lists is built (chain_planes/chain_edges/chain_hints stay None)
    # when the real topology isn't a simple chain (branching, closed
    # ring, ...); makeMultiPlanes falls back to the original
    # construction in that case.
    chain = _multiplane_chain_order(len(planeparams), dedup_adjacency)
    if chain is None:
        chain_planes = chain_edges = chain_hints = None
    else:
        order, edges_order = chain
        chain_planes = [planeparams[idx] for idx in order]
        chain_hints = [material_hints[idx] for idx in order]
        chain_edges = edges_order

    return (planeparams, edges, vertexes, chain_planes, chain_edges, chain_hints)
