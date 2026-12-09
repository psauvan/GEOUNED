"""
geo/ocp/io.py

STEP load/export and the assembly-label walk (Gload_step_labels, via
OCP's own XCAF document tree).
"""

from __future__ import annotations

from OCP.BOPAlgo import BOPAlgo_Splitter
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.IFSelect import IFSelect_RetDone
from OCP.ShapeBuild import ShapeBuild_ReShape
from OCP.ShapeFix import ShapeFix_Shape
from OCP.STEPControl import (
    STEPControl_AsIs,
    STEPControl_Reader,
    STEPControl_Writer,
)
from OCP.TopAbs import TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from ..io_utils import (
    GLabelNode,
    suppress_native_stdout,
)
from .topology import GEdge, GFace, GShape, GShell, GSolid
from .repair import Gcheck_and_repair, Gspline_surface
from .open_solid_repair import _repair_open_solid
from .spline_quadrics import Gsubstitute_spline_quadrics
from ._native_utils import _native_fix
from ..constants import DEFAULT_FIX_TOLERANCE


def _promote_open_shells(shape, tolerances):
    """Scan `shape` for any free-standing `TopAbs_SHELL` (one not already
    nested inside a `TopAbs_SOLID` -- the 3-argument `TopExp_Explorer`
    form's own `ToAvoid` parameter skips every shell already inside a
    solid subtree for free) and attempt `_repair_open_solid` on each,
    substituting the result back into the shape tree in place via
    `ShapeBuild_ReShape`. Once promoted, the new solid is
    indistinguishable from any other -- every downstream
    `TopExp_Explorer(shape, TopAbs_SOLID)` traversal (here, in
    `Gload_step_labels`'s own `count_solids`, in GEOUNED's own
    `load_cad` loop) just finds it like any ordinary solid, with no
    special-casing needed anywhere else. A shell that fails to repair
    is left untouched -- the existing "0 solids found" / corrupted-
    solid handling downstream is unaffected, exactly as if this
    function had never run. Returns `shape` itself, unchanged, if
    nothing needed promoting (the overwhelmingly common case -- this
    function is cheap to call unconditionally: a well-formed STEP file
    has no free-standing shells at all, so the explorer loop below
    simply finds nothing and returns immediately).

    Must be called from BOTH `Gload_and_process_step` (the real,
    GEOUNED-facing load path) and `Gload_step_labels` (which re-reads
    the same file independently via its own XCAF document) -- these two
    functions' own solid COUNTS must stay positionally aligned (see
    `Gload_step_labels`'s own docstring), so a shell promoted in one but
    not the other would desynchronize them. `Gload_step` itself (the
    plain, no-repair loading primitive used by tests/GEOReverse) is
    deliberately NOT touched -- see its own docstring for why it stays
    exactly as-is."""
    reshaper = ShapeBuild_ReShape()
    changed = False
    explorer = TopExp_Explorer(shape, TopAbs_SHELL, TopAbs_SOLID)
    while explorer.More():
        shell = TopoDS.Shell(explorer.Current())
        repaired = _repair_open_solid(shell, tolerances)
        if repaired is not None:
            reshaper.Replace(shell, repaired)
            changed = True
        explorer.Next()
    return reshaper.Apply(shape) if changed else shape


def _export_shapes_step(native_shapes: list, filename: str) -> None:
    # STEPControl_Writer prints its own "Statistics on Transfer (Write)"
    # banner directly via std::cout, unconditionally, split across TWO
    # calls (confirmed live, 2026-08-27, by isolating each call with its
    # own flush-marked print: the first half prints during Transfer(),
    # the second half during Write() -- wrapping only Write() leaves the
    # first half visible). No Interface_Static parameter or WorkSession
    # trace-level setter exists to silence it either way; see
    # io_utils.py's suppress_native_stdout docstring.
    with suppress_native_stdout():
        writer = STEPControl_Writer()
        for shape in native_shapes:
            writer.Transfer(shape, STEPControl_AsIs)
        status = writer.Write(filename)
    if status != IFSelect_RetDone:
        raise RuntimeError(f"STEP export failed for {filename} (status={status})")


def Gfirst_shell(native_shape):
    """The first shell of a native solid shape. See _freecad_impl.py's
    Gfirst_shell docstring for why this exists and where it's called
    from."""
    from OCP.TopAbs import TopAbs_SHELL

    explorer = TopExp_Explorer(native_shape, TopAbs_SHELL)
    return TopoDS.Shell(explorer.Current())


def Gload_step(filename: str) -> list[GSolid]:
    """Loads a STEP file's solids and heals each one (`GSolid.fix(1e-6)`)
    before returning it -- see _occ_impl.py's own Gload_step docstring
    for the full account of why this healing step is required (confirmed
    live, 2026-08-16, hylife-v06.stp solid 17): a raw STEPControl_Reader
    load can carry small tolerance/topology issues invisible to
    BRepCheck_Analyzer.IsValid() but severe enough to make later native
    BOP calls pathologically slow or hang outright on otherwise simple,
    valid-looking geometry. Re-verified true for OCP specifically during
    this file's own Phase-1 validation (rev_pipe.stp, 2026-08-16):
    unhealed, BOPAlgo_Splitter silently dropped a whole output solid
    (self-intersection/unused-faces warnings, no hard error); healed via
    ShapeFix_Shape right after load, the same cut reproduces FreeCAD's
    own clean 2-piece split to ~0.01%.

    KNOWN GAP, accepted per explicit user decision (2026-08-24): loading
    Solidos/test_models/Mixed/ConeSphere.stp under this engine crashes
    the process here (native access violation inside `fix()`'s own
    `UnifyFaces=True` call, not a catchable Python exception -- see
    `fix()`'s own docstring for the full account of why UnifyFaces=True
    is kept on unconditionally despite this). A same-day attempt to work
    around it by disabling UnifyFaces was tried and reverted, since it
    silently broke 4 other, previously-fixed files' RevCC chain
    detection -- confirmed via a 100-file test_models corpus differential.
    ConeSphere.stp remains untranslatable under this engine; the FreeCAD
    engine handles it cleanly (uses `Part.Shape.removeSplitter()`, not
    this OCCT-7.9.x-specific function).

    This is the plain loading primitive -- no defect check/repair, no
    spline detection -- kept exactly as-is for every caller that just
    wants solids back (tests, GEOReverse's own round-trip checks). See
    `Gload_and_process_step` for GEOUNED's own richer load-time pass."""
    reader = STEPControl_Reader()
    status = reader.ReadFile(filename)
    if status != IFSelect_RetDone:
        raise RuntimeError(f"STEP read failed for {filename} (status={status})")
    reader.TransferRoots()
    shape = reader.OneShape()
    solids = []
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    while explorer.More():
        solids.append(GSolid(_native_fix(TopoDS.Solid(explorer.Current()), DEFAULT_FIX_TOLERANCE)))
        explorer.Next()
    return solids


def Gexport_binary(solid: GSolid, filename: str) -> None:
    """Writes ONE solid to `filename`, exactly as it is in memory (no
    compound, no other operation), in OCCT's own native binary shape
    format (`BinTools`) instead of STEP. Not an exchange format at all --
    no other application reads it, and no format translation happens on
    write, so there is no risk of an analytic quadric surface (plane/
    cylinder/cone/sphere/torus/...) being downgraded to a generic
    spline/revolution/extrusion representation the way an exchange
    format's own reader/writer pair sometimes forces (see GEOReverse's
    own "STEP round-trip for Geom_Hyperbola-based..." entry in
    CLAUDE.md for a real example of that happening with STEP) --
    `BinTools` serializes the exact in-memory geometry directly. Purely
    for GEOUNED's own internal round-trips (the decompose cache).
    Measured, 2026-09-27, a small multi-quadric compound: ~3x smaller,
    ~7x faster to write, ~50x faster to read than the equivalent STEP
    round-trip, with identical surface classification afterward on all
    3 engines.

    Only one solid per file, by design: grouping several solids (e.g. the
    touching pieces of a decomposed solid) into one native compound to
    write them together is not a reliable round-trip in OCCT -- see
    `geo.solid_ops.GCompound`'s own docstring."""
    from OCP.BinTools import BinTools

    ok = BinTools.Write_s(solid.__native__, filename)
    if not ok:
        raise RuntimeError(f"binary shape export failed for {filename}")


def Gload_binary(filename: str) -> GSolid:
    """Counterpart to `Gexport_binary`: reads the one solid of `filename`
    (raises if the file holds anything else). Deliberately does NOT apply the
    same defensive `_native_fix` healing `Gload_step` applies after every
    STEP load -- confirmed live, 2026-09-27 (a real decompose-cache
    reload, `Solidos/test_models/Big_model_reserved/shed_shutter.stp`):
    `_native_fix`'s own `ShapeUpgrade_UnifySameDomain` step crashed with a
    native `Standard_Failure: Courbes non jointives` on a solid that is
    otherwise perfectly valid (it's the exact bit-for-bit geometry
    `main_split` itself produced -- a `BinTools` round-trip has no reader
    reconstruction step at all, unlike STEP, so there is nothing here to
    heal, and forcing a fresh unify pass on already-fine geometry can
    itself introduce a topological failure that was never present).
    `Gload_step`'s own healing exists specifically to compensate for
    STEP's own reader; it does not generalize to this loader."""
    from OCP.BinTools import BinTools
    from OCP.TopoDS import TopoDS_Shape

    shape = TopoDS_Shape()
    ok = BinTools.Read_s(shape, filename)
    if not ok:
        raise RuntimeError(f"binary shape import failed for {filename}")
    if shape.ShapeType() != TopAbs_SOLID:
        raise RuntimeError(f"{filename} does not hold a single solid")
    return GSolid(TopoDS.Solid(shape))


def Gload_and_process_step(filename: str, tolerances) -> "tuple[list[GSolid | None], list[int], list[int]]":
    """GEOUNED's own load-time pass: load every solid, natively fix it
    (`_native_fix`, the same healing `Gload_step` applies, required
    regardless of defect detection -- see `Gload_step`'s own docstring),
    build its `GSolid` right there in the loop, then run `Gcheck_and_
    repair` and `Gspline_surface` on it -- one pass over the solids,
    per explicit user direction (2026-08-28): read and process each
    solid in the same loop, with the `GSolid` built as one clear,
    unconditional step rather than deferred/optimized away.

    A solid `Gspline_surface` flags now gets one more chance before
    being counted as a `spline_indices` entry: `Gsubstitute_spline_
    quadrics` (2026-09-18, see its own module docstring) attempts to
    replace any BSplineSurface face that's secretly a cylinder/sphere/
    torus with the real analytic surface. Only added to `spline_indices`
    -- triggering the caller's existing remove/stop policy, unchanged --
    if that substitution does NOT fully resolve the solid (a genuinely
    unsupported surface type, a fit that doesn't match closely enough,
    or a cone-shaped spline face, deliberately excluded -- see that
    module's own docstring for why).

    Returns `(gsolids, corrupted_indices, spline_indices)`:
      - `gsolids[i]` is the (possibly repaired) `GSolid` for solid `i`,
        positionally aligned with the original solid order (never
        dropped -- matching `Gload_step_labels`' own node/solid-count
        alignment contract), or `None` only when `i` is
        corrupted-and-unrepairable. A solid with an unsupported
        ("spline") surface still gets its real `GSolid` here -- `Gload_
        and_process_step` itself has no concept of `spline_surfaces`'
        3-way stop/remove/ignore mode (`corrupted_solids` only has 2
        modes, stop/remove, with no "keep it anyway" option, so `None`
        is always correct there instead) -- `load_cad` is the one that
        knows the mode and decides whether to null this entry out for
        "remove"/"stop", or genuinely attempt translation on the
        as-loaded spline geometry for "ignore".
      - `corrupted_indices`/`spline_indices` are plain solid indices
        (0-based, matching `gsolids`' own positions) -- NOT `GSolid`
        objects -- since `GEOUNED/loadfile/load_step.py::load_cad` uses
        them directly for `i in removed_indexes` membership tests and to
        look up each one's own label/comment for reporting.

    If `Gcheck_and_repair` actually repairs the solid, the `GSolid` it
    returns is already a fresh one built from the truly-repaired native
    shape (each repair function -- `Gcollapse_split_rings`/
    `Gsliver_heal`/`Gdefeature` -- constructs its own `GSolid` internally
    from its own repaired result) -- so if the original solid had a
    sliver face, that sliver is gone from the `GSolid` this loop keeps,
    not just from some intermediate native shape never actually used.

    Checked in the same order `load_cad`'s own predecessor loop used:
    repair first (a solid that gets successfully repaired is still
    eligible for the spline check on its own, possibly-different,
    repaired geometry), corrupted-and-unrepaired short-circuits to a
    placeholder without ever reaching the spline check (matching the old
    loop's own `continue` there -- safe regardless of `corrupted_solids`
    mode, since "stop" mode exits before `gsolids` is ever used further
    anyway)."""
    reader = STEPControl_Reader()
    status = reader.ReadFile(filename)
    if status != IFSelect_RetDone:
        raise RuntimeError(f"STEP read failed for {filename} (status={status})")
    reader.TransferRoots()
    shape = reader.OneShape()
    shape = _promote_open_shells(shape, tolerances)
    gsolids = []
    corrupted_indices = []
    spline_indices = []
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    index = 0
    while explorer.More():
        native_solid = _native_fix(TopoDS.Solid(explorer.Current()), tolerances.fix_tolerance)
        gsolid = GSolid(native_solid)
        gsolid, ok = Gcheck_and_repair(gsolid, tolerances)
        if not ok:
            corrupted_indices.append(index)
            gsolids.append(None)
        else:
            if Gspline_surface(gsolid.__native__):
                gsolid, resolved = Gsubstitute_spline_quadrics(gsolid, tolerances)
                if not resolved:
                    spline_indices.append(index)
            gsolids.append(gsolid)
        index += 1
        explorer.Next()

    return gsolids, corrupted_indices, spline_indices


def Gload_step_labels(filename: str) -> list[GLabelNode]:
    """
    Parse the STEP file's assembly tree via XCAF and return one
    `GLabelNode` per solid-bearing leaf, in the same order as
    `Gload_step`'s solids -- see `GLabelNode`'s own docstring for the
    positional-alignment contract this must satisfy. Only XCAF "simple
    shape" leaf labels are ever appended to the returned list (an
    assembly label's own conceptual shape is just a grouping container,
    matching FreeCAD's `Import.insert()`-based version, which only ever
    sees `Part::Feature` leaf objects, never the group/assembly
    containers STEP's importer builds around them) -- but assembly
    labels are still walked and given their own `GLabelNode`, used as
    the `parent` of their children, exactly like the FreeCAD version's
    non-solid-bearing ancestor nodes.
    """
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label

    try:
        # OCP < 8.0: this templated container class lives in TDF itself.
        from OCP.TDF import TDF_LabelSequence
    except ImportError:
        # OCP >= 8.0: consolidated into the generic OCP.collections
        # module under a new name -- same Length()/Value() API,
        # confirmed directly.
        from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    def _label_name(label) -> str:
        """OCP's TDF_Label has no GetLabelName() convenience method
        (that's a pythonocc-core-only addon) -- the standard OCCT
        pattern is finding the TDataStd_Name attribute directly and
        reading its TCollection_ExtendedString value out via
        ToExtString() (confirmed live: pybind11 converts that to a real
        Python str). Returns "" for a label with no name attribute."""
        name_attr = TDataStd_Name()
        if label.FindAttribute(TDataStd_Name.GetID_s(), name_attr):
            return name_attr.Get().ToExtString()
        return ""

    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    app.NewDocument(TCollection_ExtendedString("XmlXCAF"), doc)

    reader = STEPCAFControl_Reader()
    reader.SetColorMode(False)
    reader.SetNameMode(True)
    reader.SetLayerMode(False)
    reader.SetMatMode(False)
    status = reader.ReadFile(filename)
    if status != IFSelect_RetDone:
        raise RuntimeError(f"STEP read failed for {filename} (status={status})")
    reader.Transfer(doc)

    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    nodes: list[GLabelNode] = []

    def count_solids(shape) -> int:
        # Promoted here too, not just in Gload_and_process_step: this
        # function's own job is purely to keep the returned node list's
        # own n_solids count positionally aligned with what that OTHER
        # function will separately count from its own, independently-
        # read copy of the same file -- a free-standing shell promoted
        # in one but not the other would desynchronize them (see
        # `_promote_open_shells`'s own docstring).
        shape = _promote_open_shells(shape, None)
        n = 0
        exp = TopExp_Explorer(shape, TopAbs_SOLID)
        while exp.More():
            n += 1
            exp.Next()
        return n

    def walk(label, parent_node):
        name = _label_name(label)
        if shape_tool.IsReference_s(label):
            referred = TDF_Label()
            shape_tool.GetReferredShape_s(label, referred)
            walk(referred, parent_node)
            return
        if shape_tool.IsAssembly_s(label):
            node = GLabelNode(label=name, parent=parent_node, n_solids=0)
            comps = TDF_LabelSequence()
            shape_tool.GetComponents_s(label, comps)
            for i in range(1, comps.Length() + 1):
                walk(comps.Value(i), node)
        elif shape_tool.IsSimpleShape_s(label):
            n_solids = count_solids(shape_tool.GetShape_s(label))
            if n_solids == 0:
                return
            if n_solids == 1:
                nodes.append(GLabelNode(label=name, parent=parent_node, n_solids=1))
            else:
                # A single XCAF "simple shape" label whose own geometry is a
                # compound of several solids -- unlike FreeCAD's Import.insert(),
                # which splits this into several separate Part::Feature leaf
                # objects (with auto-suffixed names), XCAF keeps it as one
                # label. Split into one node per solid here too, to preserve
                # the positional-alignment contract with Gload_step's own
                # per-solid TopExp_Explorer walk. The suffix below does NOT
                # attempt to replicate FreeCAD's own internal auto-suffix
                # convention (an undocumented Document-level object-naming
                # counter, not reliably derivable from XCAF data alone) --
                # it exists only so the N solids' own written comments
                # (load_step.py's `comment + "/" + label`) stay distinct
                # from each other. Confirmed live, 2026-08-24, without this:
                # every one of the N solids got the exact same label text,
                # not just a differently-suffixed one -- a real regression
                # from FreeCAD's own distinguishable-per-solid comments, not
                # merely a cosmetic mismatch.
                for i in range(n_solids):
                    nodes.append(GLabelNode(label=f"{name}_{i + 1}", parent=parent_node, n_solids=1))

    free_labels = TDF_LabelSequence()
    shape_tool.GetFreeShapes(free_labels)
    for i in range(1, free_labels.Length() + 1):
        walk(free_labels.Value(i), None)

    return nodes


def Gexport_step(shapes: list[GShape], filename: str) -> None:
    _export_shapes_step([shape.__native__ for shape in shapes], filename)
