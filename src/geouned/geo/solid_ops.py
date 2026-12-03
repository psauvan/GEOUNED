"""
geo/solid_ops.py

Engine-agnostic *policy* helpers that sit one layer above the raw kernel
primitives (`Gfuse`, `Gcut`, `Gsplit`, ...) -- "how to combine solids
robustly, with a safe fallback", not "how to call the boolean kernel".
Shared between GEOUNED's forward pipeline (`build_region/`) and
GEOReverse's reverse pipeline, which previously each carried their own
near-identical copy (`build_region/splitFunction.py::FuseSolid` and
`GEOReverse/Modules/matrix_utils.py::fuse_solids`).

Lives at the `geo/` top level, next to `vector_geometry.py` /
`surface_geometry.py` / `solid_defects.py`, because nothing here touches
a CAD kernel directly -- every name it uses (`Gfuse`, `Gmake_compound`,
`Gclose_open_solid`) is itself already engine-dispatched by
`geo/__init__.py`. The imports are function-local to keep this module
free of an import cycle with `geo/__init__.py`.
"""

from . import STRICT_EXCEPTIONS, STRICT_LEVEL_CANDIDATE, STRICT_LEVEL_REPAIR
from .constants import (
    DEFAULT_FIX_TOLERANCE,
    DEGENERATE_SOLID_VOL_AREA_RATIO,
    FUSE_REFINE_REL_TOL,
    MAX_REPAIR_VOLUME_REL_CHANGE,
    NUMERIC_DOUBLE_TOL,
    NUMERIC_TOL,
    SLIVER_SOLID_VOL_AREA_RATIO,
)
from .volume_utils import volume_within


class GCompound:
    """Lightweight, engine-agnostic container for a group of independent
    solids -- deliberately NOT a native TopoDS_Compound wrap.

    Confirmed live (RoundCorners/rrc23.stp, rrc3.stp, Options.meta_surfaces=
    False, on BOTH occ and ocp -- ruling out a binding-specific bug):
    wrapping several touching solids into a real native compound and
    reading its own aggregate `.Volume`, or re-extracting `.Solids` from it
    and rebuilding another compound, is not reliable in OCCT -- the
    individual pieces' own `.Volume` stays correct throughout, but the
    compound's own aggregate volume can silently drift (observed both
    inflated and deflated by the same ~84 mm^3 in different runs of the
    IDENTICAL code, and once by cross-contaminating two pieces' own volumes
    with each other while the total stayed conserved). GEOUNED itself never
    actually needs a real compound for this kind of bookkeeping: a solid's
    own recursively-decomposed pieces are a container of independent,
    irreducible solids GEOUNED needs to track as a group (for the cell
    definition, the void generator, cache storage, ...) -- not a single
    fused/merged shape. So this class holds them as a plain Python list and
    computes Volume/BoundBox as a sum/union over the pieces' own (always
    reliable) individual properties, never through a native aggregate
    operation. `.export_step()` is the one remaining native escape hatch
    (debug dumps, or any other "let me look at this solid" use): it builds
    a fresh, one-shot TopoDS_Compound purely to serialize the pieces to
    disk side by side, without ever fusing/merging them into each other,
    and that compound is never re-extracted or reused afterward, so it
    isn't exposed to the same corruption.
    """

    def __init__(self, solids):
        self.Solids = list(solids)

    @property
    def Volume(self):
        return sum(s.Volume for s in self.Solids)

    @property
    def BoundBox(self):
        bbox = None
        for s in self.Solids:
            bbox = s.BoundBox if bbox is None else bbox.union(s.BoundBox)
        return bbox

    def export_step(self, filename):
        from . import Gmake_compound

        Gmake_compound(self.Solids).export_step(filename)


def ensure_healed(solid: "GSolid", tolerances) -> "tuple[GSolid, bool, bool]":
    """The ONE entry point for "is this `GSolid` safe to process" --
    see `docs/planning/solid_healing_compilation.md` §6b/§6c for the
    full invariant-contract framing this formalizes. A thin,
    engine-agnostic dispatch to `Gcheck_and_repair` (already
    engine-dispatched by `geo/__init__.py`), not a reimplementation:
    the "full" tier this project's own `ensure_healed` design discussion
    describes IS `check_solid_defects` + `Gcheck_and_repair`'s repair
    cascade, called through exactly as-is.

    Returns `(result, ok, changed)`:
      - `result`: `solid` itself when nothing needed fixing (or nothing
        could fix it); a NEW `GSolid` when a repair actually ran and
        succeeded. Never a defensive copy made "just in case" -- plain
        identity (`result is solid`) is what `changed` reports.
      - `ok`: `False` only when real defects were found and nothing in
        the repair cascade resolved them (`Gcheck_and_repair`'s own
        second return value, unchanged) -- the caller is holding a
        `result` that still carries the defect.
      - `changed`: `True` when `result` is a genuinely different object
        than `solid` -- the caller must not reuse any face-index
        bookkeeping (`omitFaces`, a cached `GFace` reference, ...)
        computed against the original `solid`, the same "rebuild
        candidates against the fixed geometry, with a fresh omitfaces"
        discipline `generic_split` already applies after its own
        `.fix()` calls.

    **Deliberately only one tier, for now** -- `docs/planning/
    solid_healing_compilation.md` §6b's own two-tier design (a cheap
    `is_valid()` pre-check before every single `Gsplit` candidate
    attempt, this full battery only on first entry / pre-check
    failure) is NOT wired in here: nothing calls this function from
    inside `generic_split`'s own hot recursive loop, which already
    has its own, separately-verified, heavily-tuned cheap-check-and-
    retry mechanism (tolerance reset + `.fix()` before every
    candidate) -- per direct user decision, 2026-11-07, that mechanism
    stays as-is, not replaced, absent a demonstrated bug. If a future
    caller genuinely needs the cheap tier, add it as an explicit
    `scope` parameter then, against a real measured need -- not
    speculatively now.

    Real call sites, per direct user design (2026-11-07): right before
    a solid is PROCESSED to reproduce its own boolean expression
    (`simple_solid_definition`) or walked for void-generation point
    classification -- in both cases "healed" means "can be read
    correctly for this one purpose", not "is now the one canonical,
    permanently-propagated geometry for every consumer" (the exported
    `CADSolid`/STEP output is deliberately NOT re-pointed at `result`
    by this function -- a caller that also needs that stays responsible
    for it, by design, not as an oversight)."""
    from . import Gcheck_and_repair

    result, ok = Gcheck_and_repair(solid, tolerances)
    changed = result is not solid
    return result, ok, changed


def Gfuse_solids(parts, tolerances=None):
    """Boolean-union `parts` (a list of `GSolid`) into one `GSolid`, or
    `None` if `parts` is empty.

    Robust against a failed / invalid fuse: falls back through
    `fix(1e-6)` (ShapeFix_Shape) and finally an unfused `Gmake_compound`
    (which keeps each part's own, possibly-overlapping boundary instead
    of a true union) rather than raising.

    When `tolerances` is given, each part is first passed through
    `Gclose_open_solid`: a split can leave a part as an *open* solid from
    a known cause (a doubled BOPAlgo tangent seam -- one trimming
    surface's boundary curve emitted twice, once per adjacent face, at a
    plane-tangent-to-cylinder intersection). An open part poisons the
    boolean fuse entirely (BRepAlgoAPI_Fuse with an invalid operand
    returns an empty result), so `Gfuse` would give up to an unfused
    compound. Closing the doubled seam first lets the real fuse -- across
    the genuine coplanar shared wall the two parts do share -- succeed.
    Confirmed on `Test RoundCorners/rc1.stp`'s RoundCorner `surf.shape`
    (2026-09-04): open 21826.54mm^3 wedge + 463617.49mm^3 block -> one
    valid 485444mm^3 solid instead of a 2-shell compound.
    `Gclose_open_solid` is a no-op (returns None) for any already-
    watertight part or unrecognised open part, so this never changes a
    case that was already fusing.

    ShapeFix_Shape (`fix()`) doesn't always repair a genuinely invalid
    boolean-fuse result (e.g. a real solid with 4 valid input parts whose
    `Gfuse()` came back topologically invalid per BRepCheck_Analyzer,
    confirmed via a real case on `Solidos/Cans/rev_can_1.stp`) -- but it
    is a stronger repair than `refine()`/removeSplitter and fixed it
    there without changing the volume. Try it before giving up on a real
    fused solid and falling back to an unmerged compound.

    `refine()` (removeSplitter / ShapeUpgrade_UnifySameDomain) is applied
    only as a final tidy step, and only on a single, BRepCheck-valid
    (hence watertight) solid: run against a not-properly-closed fuse
    result (an open shell, or an unfused >1-solid compound) it
    historically errored / mangled the geometry. It is called with
    `rel_tol=1e-4` rather than the strict `1e-6` default: merging the
    redundant tangent-seam faces a boolean fuse leaves (e.g. a
    RoundCorner composite `surf.shape` where a slanted plane is tangent
    to a fillet cylinder) legitimately moves the volume by ~1e-6
    relative -- the merged tangent face sits a hair outside where the two
    split faces met -- and the strict guard would then discard the clean
    result and keep the redundant-edge solid (confirmed on
    `Test RoundCorners/cs_1.stp`: 13 faces / 54 edges -> 7 faces / 30
    edges, dV_rel 1.7e-6, matching FreeCAD's own guard-less "Refine
    shape"). `1e-4` stays far below the ~3.4% corruption signal the
    guard exists to catch. Any residual invalid refine result is
    discarded.
    """
    from . import Gclose_open_solid, Gfuse, Gmake_compound

    if not parts:
        return None

    if tolerances is not None:
        parts = [(Gclose_open_solid(p, tolerances) or p) for p in parts]

    try:
        fused = Gfuse(parts)
    except Exception:
        if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
            raise
        fused = None

    if fused is not None:
        if fused.is_valid():
            gsolid = fused
        else:
            fix_tolerance = tolerances.fix_tolerance if tolerances is not None else DEFAULT_FIX_TOLERANCE
            try:
                fixed = fused.fix(fix_tolerance)
            except Exception:
                if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                    raise
                fixed = None

            if fixed is not None and fixed.is_valid():
                gsolid = fixed
            else:
                gsolid = Gmake_compound(parts)
    else:
        gsolid = Gmake_compound(parts)

    if len(gsolid.Solids) == 1 and gsolid.is_valid():
        try:
            refined = gsolid.refine(rel_tol=FUSE_REFINE_REL_TOL)
            if refined.is_valid():
                gsolid = refined
        except Exception:
            if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                raise

    # `refine()`'s own ShapeUpgrade_UnifySameDomain pass (just above) can
    # leave a face whose native surface is a generic GeomAbs_
    # SurfaceOfRevolution (or BSpline) that is secretly one of the 5
    # analytic types -- Gclassify_surface reports it as `None`, which a
    # downstream face-identity check (e.g. `is_same_surface`) then
    # crashes on with a bare KeyError. Confirmed live, 2026-10-15,
    # envelope_structure.stp solid 1197's own merge_sliver_pieces call: a
    # 712mm^3 sliver fused into its real neighbor left 4 faces this way,
    # all of which turned out to be real torus patches (the rounded
    # tangent blend the fuse+refine created). Try the same opportunistic
    # substitution the load-time/post-split repair cascades already use
    # elsewhere; never let this auxiliary step abort an otherwise-fine
    # fuse (a bare `tolerances=None` caller -- GEOReverse sometimes
    # passes this -- has no fit/volume tolerance to run it with, so it
    # is skipped then too).
    if tolerances is not None and len(gsolid.Solids) == 1:
        try:
            from . import Gspline_surface, Gsubstitute_spline_quadrics

            if Gspline_surface(gsolid.__native__):
                substituted, resolved = Gsubstitute_spline_quadrics(gsolid, tolerances)
                if resolved:
                    gsolid = substituted
        except Exception:
            if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                raise

    if gsolid.Volume < 0:
        gsolid = gsolid.reverse()
    return gsolid


def _shared_face_area(sliver, candidate, tolerance) -> float:
    """Sum of `min(fa.Area, fb.Area)` over every pair of faces (one from
    `sliver`, one from `candidate`) that are in real contact at
    `tolerance` -- an approximation of how much boundary area the two
    solids genuinely share, used by `merge_sliver_pieces` to tell a
    sliver's TRUE split-sibling (which shares one large, exact face with
    it -- the real cut cross-section) apart from a piece it merely
    happens to touch at an unrelated edge or corner (a small or zero
    shared area). `tolerance` should be tight (NUMERIC_TOL-scale): the
    pieces of one BOPAlgo_Splitter call are an exact, gapless partition
    of their own base fragment, so a sliver and its real neighbor already
    share a literal, zero-gap boundary face -- a loose tolerance here
    would instead register every merely-nearby piece as a "shared face"
    candidate too."""
    from . import Gin_contact

    total = 0.0
    for fa in sliver.Faces:
        for fb in candidate.Faces:
            if Gin_contact(fa, fb, tolerance):
                total += min(fa.Area, fb.Area)
    return total


def is_sliver_solid(piece) -> bool:
    """True if `piece`, as a WHOLE solid, is a thin-wedge artifact --
    `abs(Volume) / Area < SLIVER_SOLID_VOL_AREA_RATIO`. Deliberately NOT
    `find_sliver_faces` (a per-FACE `CharacteristicWidth` check): confirmed
    live, 2026-10-04 (`Complex_cell/SCDR_90.stp`), that the latter is the
    wrong signal for "should this piece be eliminated" -- a real,
    substantial 133000 mm^3 piece can carry 2 individually-thin FACES
    (e.g. a genuine narrow rib/wall) while being nowhere near a thin solid
    overall (its own Volume/Area ratio there was 6.9, vs. 1.6e-3-2.3e-2
    for every confirmed true sliver measured so far) -- fusing that piece
    away as a "sliver" produced a self-contradictory boolean cell
    definition downstream. See `SLIVER_SOLID_VOL_AREA_RATIO`'s own
    docstring for the measured margin on both sides.

    Promoted from a `solid_ops`-private helper to a public one, 2026-10-05,
    once `generic_split`'s own candidate loop (`decom_one_generators.py`)
    became a second real caller -- see that call site's own comment for
    why a candidate split producing mostly sliver debris must be read the
    same way merge_sliver_pieces itself already does."""
    try:
        area = piece.Area
    except Exception:
        if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
            raise
        return False
    if area == 0:
        return False
    return abs(piece.Volume) / area < SLIVER_SOLID_VOL_AREA_RATIO


def merge_sliver_pieces(pieces, tolerances):
    """Once a solid has been fully decomposed into its final irreducible
    pieces, eliminate any genuine thin-sliver piece that survived the
    whole `Gsplit` repair cascade by fusing it into whichever OTHER piece
    shares the most real boundary area with it -- its true split-sibling.

    Root cause this exists for (confirmed live, 2026-10-04,
    `struct_plate3.stp` solid3 -- see CLAUDE.md): the SOURCE solid itself
    carries a small, genuine geometric imprecision (e.g. one nominally
    flat face tilted ~0.001 rad from the rest of the model's own exactly
    coplanar faces at the same nominal height) -- not a BOPAlgo_Splitter
    tolerance misconfiguration, confirmed by sweeping `FuzzyValue`
    natively and finding a genuinely unstable, BRepCheck-INVALID
    intermediate regime right at the critical gap width, so adjusting it
    there is not a safe fix and would also affect every other, unrelated
    candidate cut tried against the same base fragment. When a candidate
    cutting plane (built from the "good", exactly-flat faces) ends up
    cutting across that tiny real discrepancy, BOPAlgo_Splitter correctly
    computes the resulting sub-mm gap as its own genuine, valid, separate
    microscopic solid -- the kernel did its job; the defect is the source
    solid's own imprecision. `_raw_bop_split`'s own `Gsliver_heal` step
    already tries to absorb a thin face WITHIN one piece (a redundant/
    defeaturable coplanar face on an otherwise normal solid) -- but a
    sliver that is its own wholly separate solid, bounded by real faces
    on every side, is not that kind of defect, and `Gsliver_heal`
    correctly declines it (returns None), leaving the sliver as its own
    final piece -- which is what left a cell in the MCNP/OpenMC output
    with no sensible boolean definition (lost particles).

    A single, non-cascading pass, by design: picking a sliver's merge
    partner by solid-to-solid contact alone (even at a tight tolerance)
    is not enough -- a solid with many faces (e.g. the model's own outer
    envelope piece) can be in real contact with almost every other piece
    of the same decomposed solid, so iteratively re-checking a freshly
    fused result for more sliver faces and merging again can snowball
    into absorbing the ENTIRE decomposition into one piece (confirmed
    live: an earlier, iterative version of this function collapsed
    `struct_plate3.stp` solid3 from 9 pieces down to 1, losing ~1044 mm^3
    and producing an internally-contradictory cell definition downstream
    -- see CLAUDE.md). Instead: every sliver detected in the ORIGINAL
    piece list is matched, once, against its own best (largest shared
    boundary area, via `_shared_face_area`) neighbor among the
    NON-sliver pieces; several slivers sharing the same neighbor are
    fused into it together, in one `Gfuse_solids` call. The merged
    result is never itself re-examined for new sliver faces.

    Returns a (possibly shorter) list of GSolid: a non-sliver piece with
    no sliver merged into it is returned unchanged. A sliver that cannot
    actually be eliminated this way -- no real (`_shared_face_area > 0`)
    neighbor among the non-sliver pieces, or `Gfuse_solids` itself fails
    to produce one genuine, volume-conserved solid -- is DROPPED rather
    than kept as its own output piece (fixed 2026-12-03, per direct user
    design, after `esfera/Barrel_bottom.stp` under OCP 8.0.1.1 showed
    why keeping it is actively harmful, not just imprecise): by
    `is_sliver_solid`'s own definition a sliver's average thickness is
    below `SLIVER_SOLID_VOL_AREA_RATIO` (5e-2 mm) everywhere, so its real
    volume is always negligible relative to any solid it was ever a part
    of -- but a bare 2-3-face sliver passed on to `simple_solid_definition`
    as its own, first-class decomposed piece is a genuinely fragile input:
    it can trigger `omit_isolated_planes` into omitting its only other
    bounding plane (leaving an unbounded half-space instead of the real
    thin slab) and, even once that is guarded against, still introduces
    extra, physically meaningless 2-plane AND-terms into the cell's own
    boolean OR, which is exactly what produced Barrel_bottom.stp's own
    MCNP lost particles. Dropping it keeps `meta_obj.Solids` down to the
    one real, well-formed solid the rest of the pipeline actually cares
    about, at the cost of a volume error several orders of magnitude
    below `SLIVER_SOLID_VOL_AREA_RATIO`'s own threshold times the
    sliver's own area -- confirmed negligible against this project's own
    `MAX_REPAIR_VOLUME_REL_CHANGE`-scale tolerances in every measured
    case so far."""
    slivers = [p for p in pieces if is_sliver_solid(p)]
    if not slivers:
        return list(pieces)
    non_slivers = [p for p in pieces if p not in slivers]

    groups: dict[int, list] = {}
    unmatched = []
    for sliver in slivers:
        best_idx, best_area = None, 0.0
        for idx, candidate in enumerate(non_slivers):
            area = _shared_face_area(sliver, candidate, NUMERIC_TOL)
            if area > best_area:
                best_idx, best_area = idx, area
        if best_idx is None:
            unmatched.append(sliver)
        else:
            groups.setdefault(best_idx, []).append(sliver)

    result = []
    for idx, candidate in enumerate(non_slivers):
        if idx in groups:
            parts = [candidate] + groups[idx]
            fused = Gfuse_solids(parts, tolerances)
            # A fuse can come back BRepCheck-valid yet hold a fraction of
            # the material (Barrel_bottom.stp: 786 million mm^3 in, 51186
            # out, from parts carrying inflated edge tolerances) -- keep
            # the parts unmerged rather than accept that.
            parts_volume = sum(abs(p.Volume) for p in parts)
            # Gfuse_solids's own documented policy falls back to an
            # UNFUSED Gmake_compound (one GSolid wrapping several native
            # TopoDS_Solid, see its own docstring) when the real boolean
            # fuse genuinely fails -- that compound trivially conserves
            # volume (it's just `parts` wrapped unchanged), so the volume
            # check above alone can never catch this case. Confirmed
            # live, 2026-12-02, esfera/Barrel_bottom.stp under OCP
            # 8.0.1.1: `fused` came back a 3-solid compound (the real
            # body + both slivers, never actually merged) that passed
            # the volume gate -- `result.append(fused)` then silently
            # handed meta_obj.Solids a "piece" that isn't one native
            # solid at all, which simple_solid_definition (reading only
            # .Solids[0]) read as just one of the two microscopic
            # slivers, writing a cell definition for 8 mm^3 instead of
            # the real ~786 million mm^3 body. A decomposed piece must
            # stay exactly what the rest of the pipeline assumes it is --
            # one single, genuinely irreducible native solid -- so a
            # fuse that didn't achieve that is treated the same as one
            # that failed outright: drop the sliver(s) below rather than
            # pass them on as their own, separately-written pieces (see
            # this function's own docstring for why that is now the
            # policy, not just keeping them unmerged).
            if (
                fused is not None
                and len(fused.Solids) == 1
                and volume_within(abs(fused.Volume), parts_volume, MAX_REPAIR_VOLUME_REL_CHANGE)
            ):
                result.append(fused)
            else:
                # The fuse itself failed to produce one genuine solid --
                # keep the real (non-sliver) candidate, but drop the
                # sliver(s) that couldn't be merged into it rather than
                # pass them through as their own, separately-written
                # pieces. See this function's own docstring for why.
                result.append(candidate)
        else:
            result.append(candidate)
    # `unmatched` slivers have no real neighbor to merge into at all --
    # the same "cannot be eliminated by merging" case, so they are
    # dropped too, not kept as isolated pieces.
    return result


# ---------------------------------------------------------------------------
# Split cascade: BuildDepth / BuildSolidParts / filterparts / SplitSolid /
# SplitBase / joinBase / getPart / space_decomposition
# ---------------------------------------------------------------------------
#
# Shared 2026-09-17-18 between GEOUNED's `build_region/` (constructs the
# small solid a composite meta-surface -- RoundCorner/Can/TCone/
# MultiRoundCorner -- itself represents, from its own 2-4 primitive
# components) and GEOReverse's `CAD/buildSolidCell.py` (reconstructs an
# arbitrary MCNP/OpenMC cell's solid from its boolean surface definition:
# starting from a bounding box, split whatever pieces come out by each of
# the cell's own real surfaces one at a time, and keep/reject/keep-splitting
# each resulting piece per the cell's boolean definition). Despite the
# different end goal, this recursive cascade was found to be essentially
# line-for-line identical in both pipelines -- previously two independently
# hand-kept-in-sync copies. See CLAUDE.md's "build_region/ vs
# CAD/buildSolidCell.py+splitFunction.py unification" entry for the full
# rationale and the two remaining, genuine differences this module
# generalizes over rather than hides:
#
# - `classify(point, surf) -> bool`, a pluggable point-classification
#   callable: GEOUNED passes `lambda p, s: s.is_inside(p)` (its own
#   `CellSurface.is_inside` already delegates to the shared `geo`
#   plane/cylinder/cone/sphere descriptors); GEOReverse passes its own,
#   much richer `CAD/splitFunction.py::surface_side` (~15 surface types,
#   including the exotic quadrics) unchanged. Neither is touched by this
#   move.
# - `hasattr(cell, "build_BoundBox")` / `hasattr(cell, "buildSurfaceShape")`
#   guards: GEOUNED's `CellObj` always has its single, already-known,
#   always-Forward `.boundBox` set once up front (by
#   `build_shape_functions.py::build_complex_shape`, which also pre-builds
#   every surface's shape against that one box before this cascade ever
#   runs) and never recomputes it per subcell -- neither method exists on
#   `CellObj`, so these guards are a no-op for it, exactly matching its
#   previous (commented-out / absent) behavior. GEOReverse's `CadCell` has
#   both: an arbitrary CSG cell's own subcells genuinely need their own,
#   tighter box (`build_BoundBox`, which can come back `Reversed`, falling
#   back to `cell.externalBox`), and each surface's shape is built lazily,
#   sized to whatever box is current at that recursion depth
#   (`buildSurfaceShape`).
#
# Every duck-typed name used here (`.definition`, `.surfaces`, `.boundBox`,
# `.externalBox`, `.getSubCell()`, `.makeBox()`, `.copy()` on the cell;
# `.type`, `.shape`, `.buildShape(boundBox)` on a surface) already existed
# identically on both `CellObj`/`CellSurface` (GEOUNED) and `CadCell`/its
# surface classes (GEOReverse) -- no new interface, no ABC.


class SplitBase:
    def __init__(self, base, knownSurf={}, orientation="Forward"):
        self.base = base  # GSolid
        self.knownSurf = knownSurf
        self.orientation = orientation


def joinBase(baseList, tolerances=None):
    shape = []
    surf = {}
    removedKeys = []
    fwd = True
    for b in baseList:
        if b.orientation == "Reversed":
            fwd = False
        if b.base is not None:
            shape.append(b.base)
        for k, v in b.knownSurf.items():
            if k in removedKeys:
                continue
            if k not in surf.keys():
                surf[k] = v
            else:
                if surf[k] == v:
                    continue
                else:
                    surf[k] = None
                    removedKeys.append(k)

    newbase = Gfuse_solids(shape, tolerances)
    orientation = "Forward" if fwd else "Reversed"
    return SplitBase(newbase, surf, orientation)


def getPart(slist):
    sol = []
    for s in slist:
        if type(s) is list:
            sol.extend(getPart(s))
        else:
            sol.append(s)
    return sol


def space_decomposition(solids, surfaces, classify, min_volume):
    """Get the position of each subregion of `solids` with respect to all
    of `surfaces`, via the caller-supplied `classify(point, surf) -> bool`
    point-classification callable (see this section's own module-level
    comment for what each pipeline passes)."""
    component = []
    good_solids = []
    for c in solids:
        if c.Volume < min_volume:
            if abs(c.Volume) < min_volume:
                continue
            else:
                c = c.reverse()
                print("Negative solid Volume", c.Volume)
        Svalues = {}
        point = c.find_interior_point()
        if point is None:
            continue  # point not found in solid (solid is surface or very thin can be source of lost particules in MCNP)
        for surf in surfaces:
            Svalues[surf.id] = classify(point, surf)

        component.append(Svalues)
        good_solids.append(c)
    return component, good_solids


def SplitSolid(base, surfacesCut, cellObj, tolerances, classify):
    """Split `base` (a `SplitBase`, or list/tuple of them) with `surfacesCut`
    (always exactly one real surface -- the tuple form is legacy, only its
    first element is ever used). `cellObj` is the cell being reconstructed;
    `tolerances` a `GEOUNED.utils.data_classes.Tolerances` instance passed
    straight through to `Gsplit`; `classify` the point-classification
    callable (see this section's own module-level comment).

    Returns `(fullPart, cutPart)`: solids fully enclosed in the cell, and
    solids not fully enclosed (needing more splitting against the cell's
    other surfaces)."""
    from . import GFace, GSolid, Gsplit
    from ..boolean_utils.boolean_function import evaluate_three_valued

    fullPart = []
    cutPart = []

    if type(base) is list or type(base) is tuple:
        for b in base:
            fullList, cutList = SplitSolid(b, surfacesCut, cellObj, tolerances, classify)
            fullPart.extend(fullList)
            cutPart.extend(cutList)
        return fullPart, cutPart

    # resulting cell orientation is "Reversed" only if both
    # cells have reversed orientations
    if cellObj.boundBox.Orientation == base.orientation:
        orientation = cellObj.boundBox.Orientation
    else:
        orientation = "Forward"

    if abs(base.base.Volume / base.base.Area) < DEGENERATE_SOLID_VOL_AREA_RATIO:
        return fullPart, cutPart

    tool = surfacesCut[0].shape
    if tool is not None:
        # GEOUNED's own CellSurface.buildShape() stores a bare native shape
        # on `.shape`; GEOReverse's surface classes already store a `geo`
        # wrapper (GFace for a plane, GSolid for cylinder/cone/sphere/the
        # exotic quadrics) -- accept either.
        if not isinstance(tool, (GSolid, GFace)):
            tool = GSolid(tool)
        try:
            Solids = [s.__native__ for s in Gsplit(base.base, tool, tolerances).solids]
        except Exception as e:
            # Was a silent `except Exception: Solids = []` in GEOReverse's
            # own copy (GEOUNED's had no try/except at all -- would have
            # crashed outright). Kept as a fallback (continue with the
            # uncut solid) in both, per direct user decision, but now
            # printed rather than swallowed -- same "surface the real
            # error" principle already applied to
            # CAD/buildCAD.py::BuildUniverseCells this same session.
            if STRICT_EXCEPTIONS & STRICT_LEVEL_CANDIDATE:
                raise
            print(f"SplitSolid: Gsplit failed ({type(e).__name__}: {e}) -- falling back to uncut solid")
            Solids = []
        if not Solids:
            Solids = [base.base.__native__]
        Solids = [GSolid(s) for s in Solids]
    else:
        Solids = [base.base]

    partPositions, partSolids = space_decomposition(Solids, surfacesCut, classify, tolerances.min_solid_volume)

    for pos, sol in zip(partPositions, partSolids):
        pos.update(base.knownSurf)
        inSolid = evaluate_three_valued(cellObj.definition, pos)

        if inSolid:
            fullPart.append(SplitBase(sol, pos, orientation))
        elif inSolid is None:
            cutPart.append(SplitBase(sol, pos, orientation))
    return fullPart, cutPart


def filterparts(parts, cell, tolerances, classify):
    from . import myBox

    process_part = []
    keep_part = []
    cellBox = cell.boundBox
    built = False
    if type(parts) is SplitBase:
        parts = (parts,)
    for p in parts:
        if p is None:
            process_part.append(p)
            continue
        cBox = myBox(cellBox.Box, "Forward")
        pbb = p.base.BoundBox

        pBox = myBox(pbb, "Forward")
        cBox.mult(pBox)
        if cBox.Box is None:
            if p.orientation == "Forward":
                if cellBox.Orientation == "Reversed":
                    keep_part.append(p)
            else:
                if cellBox.Orientation == "Reversed":
                    keep_part.append(p)
                    if not built:
                        built = True
                        cellpart = BuildDepth(cell, None, tolerances, classify)
                        keep_part.extend(cellpart)
        else:
            process_part.append(p)
    return process_part, keep_part


def BuildSolidParts(cell, base, tolerances, classify):

    # part if several base in input
    if isinstance(base, (list, tuple)):
        fullPart = []
        cutPart = []

        for b in base:
            fullList, cutList = BuildSolidParts(cell, b, tolerances, classify)
            fullPart.extend(fullList)
            cutPart.extend(cutList)

        return fullPart, cutPart

    if base:
        boundBox = base.base.BoundBox
        if (
            boundBox.XLength < NUMERIC_DOUBLE_TOL
            or boundBox.YLength < NUMERIC_DOUBLE_TOL
            or boundBox.ZLength < NUMERIC_DOUBLE_TOL
        ):
            return [], []
    else:
        # GEOUNED's CellObj has no build_BoundBox at all (its single,
        # always-Forward boundBox is already set once by the caller) --
        # see this section's own module-level comment.
        if cell.boundBox is None and hasattr(cell, "build_BoundBox"):
            cell.build_BoundBox(cell.externalBox, enlarge=0.2)
        if cell.boundBox.Orientation == "Reversed":
            boundBox = cell.externalBox.Box
        else:
            boundBox = cell.boundBox.Box

    if boundBox is None:
        return [], []

    surfaces = tuple(cell.surfaces.values())
    # GEOUNED pre-builds every surface's shape once, up front, against the
    # cell's own single box (build_shape_functions.py::build_complex_shape)
    # -- CellObj has no buildSurfaceShape method, so this is a no-op there.
    if hasattr(cell, "buildSurfaceShape"):
        cell.buildSurfaceShape(boundBox)

    if not surfaces:
        print("not cutting surfaces")
        return tuple(base.base), tuple()

    if base is None:
        cellBox = cell.makeBox()
        if cellBox is None:
            return [], []
        base = SplitBase(cellBox, orientation=cell.boundBox.Orientation)

    planes = []
    others = []
    for s in surfaces:
        if s.type == "plane":
            planes.append(s)
        else:
            others.append(s)

    cut = base
    full = []
    for p in planes:
        newf, cut = SplitSolid(cut, (p,), cell, tolerances, classify)
        full.extend(newf)
        if len(cut) == 0:
            break

    for surf in others:
        newf, cut = SplitSolid(cut, (surf,), cell, tolerances, classify)
        full.extend(newf)
        if len(cut) == 0:
            break

    if type(cut) is SplitBase:
        cut = [cut]

    return full, cut


def BuildDepth(cell, base, tolerances, classify):
    from ..boolean_utils.boolean_function import BoolSequence

    cell.definition.group_single()
    if cell.definition.level == 0:
        # if base is None build solid from cell boundBox
        # else base is build solid split by cell surfaces
        base, cut = BuildSolidParts(cell, base, tolerances, classify)
        return base

    if type(base) is not list:
        base = [base]
    newBase = []

    for CS in base:
        if type(cell.definition.elements) is not bool:
            if cell.definition.level == 0:
                tmp = BoolSequence(operator=cell.definition.operator)
                tmp.append(cell.definition)
                cell.definition = tmp

            if cell.definition.operator == "AND":
                part = CS
                for e in cell.definition.elements:
                    subcell = cell.getSubCell(e)
                    keep = []
                    if part is not None:
                        if hasattr(subcell, "build_BoundBox"):
                            subcell.build_BoundBox(cell.externalBox, enlarge=10)
                        if subcell.boundBox.Box is None:
                            if subcell.boundBox.Orientation == "Reversed":
                                continue
                            else:
                                part = []
                                break

                        part, keep = filterparts(part, subcell, tolerances, classify)
                        if len(part) == 0:
                            if len(keep) == 0:
                                break
                            else:
                                part = keep
                                continue
                    part = BuildDepth(subcell, part, tolerances, classify)
                    part.extend(keep)
                newBase.extend(part)
            else:
                cellParts = []
                for e in cell.definition.elements:
                    subcell = cell.getSubCell(e)
                    if CS is not None:
                        if hasattr(subcell, "build_BoundBox"):
                            subcell.build_BoundBox(cell.externalBox, enlarge=10)
                        if subcell.boundBox.Box is None:
                            if subcell.boundBox.Orientation == "Reversed":
                                if type(CS) is SplitBase:
                                    cellParts.append(CS)
                                else:
                                    cellParts.extend(CS)
                            continue
                        part, keep = filterparts(CS, subcell, tolerances, classify)
                        cellParts.extend(keep)
                        if len(part) == 0:
                            continue
                    else:
                        part = CS
                    part = BuildDepth(subcell, part, tolerances, classify)
                    cellParts.extend(part)

                JB = joinBase(cellParts, tolerances)
                if JB.base is not None:
                    newBase.append(JB)

        elif cell.definition.elements:
            newBase.append(CS)

    return newBase
