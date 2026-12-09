"""
GEOUNED/decompose/decompose_cache.py

Persists each solid's decomposed convex pieces (`main_split`'s own
output, the CPU-expensive phase of the pipeline) across runs, keyed by
the solid's own STEP label (`GeounedSolid.StepLabel`) -- see
`Settings.load_from_cache`'s own docstring for the full user-facing
contract.

Pieces are stored via `geo`'s own `Gexport_binary`/`Gload_binary`
(OCCT's/FreeCAD's native binary shape format, `BinTools`/
`exportBinary`/`importBinary`), never via STEP: this is a purely
internal, GEOUNED-to-GEOUNED round-trip, never meant to be opened by any
other tool, and going through STEP would mean paying its write/read cost
for nothing (measured, 2026-09-27: the binary format is ~3x smaller,
~7x faster to write, ~50x faster to read for a small multi-quadric
compound) while also carrying STEP's own, unrelated, already-documented
risk of an analytic quadric surface being downgraded to a generic
spline/revolution/extrusion representation on some rarer surface types
(see GEOReverse's own "STEP round-trip for Geom_Hyperbola-based..."
entry in CLAUDE.md) -- the binary format serializes the exact in-memory
geometry directly, with no format translation at all, so that risk
cannot arise here regardless of what surface types a cached piece has.

Deliberately holds NO geometric fingerprint/comparison: change detection
is user-driven (the `__modified__` label marker parsed in
`loadfile/load_step.py::load_cad`), not automatic -- a solid edited
without the marker silently reuses its stale cached decomposition, an
explicit, accepted trade-off (see CLAUDE.md's "Decomposition rerun cache"
entry and the `project_decomposition_rerun_cache_design` memory for the
full design rationale).

Only phase 1 (decomposition into convex pieces) is ever cached here --
phase 2 (`conversion/cell_definition.py::build_definition`, which
registers surfaces into the model-wide, deduplicated `Surfaces` registry
and assigns final numbering) always reruns identically for every solid,
so this cache can only ever change how long a run takes, never its
written output.

Every piece is written to its own file, exactly as it is in memory
(`geo.Gexport_binary` takes one solid only): pieces are never grouped
into a native compound to be written together -- wrapping touching
solids in a compound and extracting them again is not a reliable
round-trip in OCCT (see `geo.solid_ops.GCompound`). Piece `j` of a label
is `<namespace dir>/<label_key(label)>_<j>.bin`, and the manifest
records each label's own `{"file": label_key(label), "count": n}`
(plus `"dir"`, the consolidated directory, outside `tmp/`).

Two-tier storage, per direct user design (2026-09-27):
- `decompose_cache/{solids,enclosures}.<token>/` + `manifest.json`: the
  consolidated result of the last FULLY successful decomposition run.
  Written unconditionally at the end of any run that completes both the
  `solids` and `enclosures` passes without raising -- regardless of
  `Settings.load_from_cache` -- so even a deliberate "ignore the cache,
  redo everything" run leaves behind a fresh, trustworthy cache for the
  next one.
- `decompose_cache/tmp/`: the pieces of each freshly decomposed solid,
  written incrementally as the run progresses, plus
  its own manifest kept up to date atomically after every solid --
  purely a crash-recovery staging area, gated by the internal
  `TMP_CACHE` constant (`utils/data_constants.py`, default True). If a
  run is interrupted (raises) before reaching the final consolidation
  step, this is what survives on disk; the NEXT `load_from_cache=True`
  run overlays it on top of the last good consolidated cache (tmp's own
  entries win, being the freshest), so an interrupted run can be resumed
  from exactly where it left off. Cleared out once a run's own
  consolidation succeeds -- its data is folded into the fresh
  consolidated directories at that point, so it's no longer needed.
"""

from __future__ import annotations

import hashlib
import json
import logging
import os
import shutil
import uuid
from importlib.metadata import version
from pathlib import Path

from ...geo import CAD_ENGINE, STRICT_EXCEPTIONS, STRICT_LEVEL_REPAIR, GSolid, Gexport_binary, Gload_binary, kernel_version
from ...geo.constants import TMP_CACHE

logger = logging.getLogger("general_logger")

_MANIFEST_NAME = "manifest.json"
_NAMESPACES = ("solids", "enclosures")
_TMP_NAMESPACE_DIRS = {"solids": "pieces", "enclosures": "enclosures"}
# Bumped whenever the on-disk layout changes, so a cache written in an
# older layout is ignored (global key mismatch) instead of misread.
# 2: one file per piece (1 was one compound file per label/namespace).
_CACHE_FORMAT = 2

# Every Tolerances field the decomposition path (main_split/generic_split/
# Gsplit's own retry cascade) actually reads -- confirmed from
# decompose/decom_one_generators.py. A change to any of these can produce
# a different decomposition for geometry that itself didn't change, so it
# must invalidate the whole cache, not just be ignored.
_DECOMPOSITION_TOLERANCE_FIELDS = (
    "split_tolerance",
    "fix_tolerance",
    "volume_tolerance",
    "scale",
    "scale_up_floor",
    "min_solid_volume",
)


def label_key(label: str) -> str:
    """A filesystem-safe cache filename for a raw STEP label -- the label
    itself stays the manifest's own (human-readable) JSON key."""
    return hashlib.sha1(label.encode("utf-8")).hexdigest()


def compute_global_key(options, tolerances) -> dict:
    """Everything that invalidates the WHOLE cache if it differs from a
    prior run's: GEOUNED version, CAD engine/kernel, and every
    Tolerances/Options field the decomposition path itself reads --
    including `options.meta_surfaces` (whether `get_surfaces` tries
    composite candidate surfaces -- Can/TCone/RoundCorner/MultiPlane --
    before falling back to basic ones): it directly changes the
    candidate-surface order `main_split`'s own recursive splitting uses,
    so a cached solid's pieces from a `meta_surfaces=True` run are not
    trustworthy for a `meta_surfaces=False` run, or vice versa, even
    though the input geometry itself never changed."""
    return {
        "cache_format": _CACHE_FORMAT,
        "geouned_version": version("geouned"),
        "cad_engine": CAD_ENGINE,
        "kernel_version": kernel_version(),
        "decomposition_params": {
            **{field: getattr(tolerances, field) for field in _DECOMPOSITION_TOLERANCE_FIELDS},
            "cut_large_cell": options.cut_large_cell,
            "meta_surfaces": options.meta_surfaces,
        },
    }


def _piece_file(directory: Path, key: str, j: int) -> Path:
    return directory / f"{key}_{j}.bin"


def _write_pieces(pieces, directory: Path, key: str) -> None:
    """One file per piece, each written exactly as it is in memory."""
    directory.mkdir(parents=True, exist_ok=True)
    for j, piece in enumerate(pieces):
        Gexport_binary(piece, str(_piece_file(directory, key, j)))


def _read_pieces(directory: Path, key: str, count: int) -> "list[GSolid]":
    return [Gload_binary(str(_piece_file(directory, key, j))) for j in range(count)]


def _atomic_write_json(path: Path, data) -> None:
    """Writes `data` to `path` via a temp file + `os.replace` -- the file
    at `path` is always either its previous, fully-valid content or the
    new, fully-valid content, never a partially-written state, no matter
    when a crash happens."""
    tmp_path = path.with_suffix(path.suffix + ".tmp")
    with open(tmp_path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, sort_keys=True)
    os.replace(tmp_path, path)


class DecomposeCache:
    """Wraps a `<Settings.outPath>/decompose_cache/` directory. See
    `Settings.load_from_cache`'s own docstring for the user-facing
    contract, and this module's own docstring for the two-tier storage
    design."""

    def __init__(self, cache_dir, options, tolerances, enabled: bool):
        self.cache_dir = Path(cache_dir)
        self.tmp_dir = self.cache_dir / "tmp"
        self.enabled = enabled
        self._global_key = compute_global_key(options, tolerances)
        self._manifest = {ns: {} for ns in _NAMESPACES}
        self._tmp_overrides = {ns: {} for ns in _NAMESPACES}
        self._tmp_manifest = {"global_key": self._global_key, **{ns: {} for ns in _NAMESPACES}}
        # Every solid processed this run (cache hit or freshly
        # decomposed), tracked so the final consolidation never needs to
        # re-read anything from disk.
        self._all_pieces = {ns: {} for ns in _NAMESPACES}

    def load(self) -> None:
        """Reads the manifest of the last good consolidated cache (if
        `enabled` and one exists with a matching `global_key`) -- the
        pieces themselves are read lazily, per label, by `lookup` -- and
        overlays any leftover `tmp/` staging from an interrupted previous
        run on top of it. A no-op entirely when `enabled` is False --
        every subsequent `lookup()` then simply finds nothing, so the run
        decomposes every solid as if there were no cache at all.

        Reading the cache is defensive throughout (a corrupted manifest,
        a `.bin` file a native library fails to parse, ...) -- this
        function's whole job is to make a LATER, expensive decomposition
        run faster; it must never be the reason a run that would
        otherwise succeed fails instead. Any failure here is treated
        exactly like a normal cache miss: logged, and the affected
        namespace (or the whole cache) is left empty, so every solid in
        it simply gets (re)decomposed as if there were nothing cached."""
        if not self.enabled:
            return

        manifest_path = self.cache_dir / _MANIFEST_NAME
        if manifest_path.exists():
            try:
                with open(manifest_path, "r", encoding="utf-8") as f:
                    manifest = json.load(f)
                if manifest.get("global_key") == self._global_key:
                    self._manifest = manifest
                else:
                    logger.info(
                        "decompose cache: stored parameters (GEOUNED version/engine/kernel/decomposition "
                        "tolerances) differ from this run's own -- ignoring the cached result entirely"
                    )
            except Exception as e:
                if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                    raise
                logger.warning(
                    "decompose cache: failed to read %s (%s: %s) -- ignoring the cached result "
                    "entirely, every solid will be (re)decomposed this run",
                    manifest_path,
                    type(e).__name__,
                    e,
                )
        else:
            logger.info("decompose cache: no cached result found under %s", self.cache_dir)

        tmp_manifest_path = self.tmp_dir / _MANIFEST_NAME
        if tmp_manifest_path.exists():
            try:
                with open(tmp_manifest_path, "r", encoding="utf-8") as f:
                    tmp_manifest = json.load(f)
                if tmp_manifest.get("global_key") == self._global_key:
                    for namespace in _NAMESPACES:
                        self._tmp_overrides[namespace] = tmp_manifest.get(namespace, {})
                    logger.info(
                        "decompose cache: found tmp staging from an interrupted previous run -- "
                        "resuming from it (its own entries take precedence)"
                    )
            except Exception as e:
                if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                    raise
                logger.warning(
                    "decompose cache: failed to read %s (%s: %s) -- ignoring the interrupted "
                    "previous run's tmp/ staging entirely",
                    tmp_manifest_path,
                    type(e).__name__,
                    e,
                )

    def lookup(self, namespace: str, label: str) -> "list[GSolid] | None":
        """Cached pieces for `label`, or None if there is no usable cache
        entry. Checks the freshest source first (an interrupted previous
        run's own `tmp/` staging, if any), then the last good consolidated
        cache. Always None when `enabled` is False. Does not check label
        uniqueness for the current run -- the caller (core.py, which
        already computed the current run's own label counts) is expected
        to only call this for a label it has already confirmed is unique
        this run.

        A read failure here is treated exactly like a cache miss (`None`)
        -- see `load()`'s own docstring for why this whole class never
        lets a caching problem fail an otherwise-good decomposition."""
        if not self.enabled:
            return None

        tmp_entry = self._tmp_overrides[namespace].get(label)
        entry = self._manifest.get(namespace, {}).get(label)
        sources = (
            (tmp_entry, self.tmp_dir / _TMP_NAMESPACE_DIRS[namespace]),
            (entry, None if entry is None else self.cache_dir / entry["dir"]),
        )
        for entry, directory in sources:
            if entry is None:
                continue
            try:
                return _read_pieces(directory, entry["file"], entry["count"])
            except Exception as e:
                if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                    raise
                logger.warning(
                    "decompose cache: failed to read the cached pieces of %r from %s (%s: %s)",
                    label,
                    directory,
                    type(e).__name__,
                    e,
                )
        return None

    def record(self, namespace: str, label: str, pieces) -> None:
        """Tracks `pieces` in memory for the final consolidation, without
        touching `tmp/` -- used for a cache HIT (nothing changed, nothing
        new to persist)."""
        self._all_pieces[namespace][label] = pieces

    def store(self, namespace: str, label: str, pieces) -> None:
        """A freshly (re)decomposed solid: records it (see `record`) and,
        if `TMP_CACHE`, immediately persists it to `tmp/` for crash
        safety -- the `tmp/` manifest is rewritten atomically right away,
        so it's never more than one solid behind the real progress of
        this run.

        Writing the cache is defensive: a failure partway through this
        (a native export error, a full disk, ...) only means this ONE
        solid won't be recoverable from `tmp/` if the run is interrupted
        before it finishes -- it must never fail the run itself, which
        already has this solid's own real, freshly-decomposed pieces in
        hand regardless (see `record`, called first, unconditionally).
        Confirmed live, 2026-09-27: an intermittent native crash was
        observed inside `Gexport_binary` (occ engine) during a long test
        session -- not reproduced on 2 later attempts, so its exact
        cause is unconfirmed, but the underlying design risk it exposed
        (an auxiliary, purely-for-next-time cache write taking down an
        otherwise fully successful run) is real regardless of whether
        that specific occurrence was a fluke."""
        self.record(namespace, label, pieces)
        if not TMP_CACHE:
            return
        namespace_dir = self.tmp_dir / _TMP_NAMESPACE_DIRS[namespace]
        key = label_key(label)
        try:
            # drop the label from the tmp manifest first: if the run dies
            # while its files are half rewritten, no entry points to them
            if self._tmp_manifest[namespace].pop(label, None) is not None:
                _atomic_write_json(self.tmp_dir / _MANIFEST_NAME, self._tmp_manifest)
            _write_pieces(pieces, namespace_dir, key)
            self._tmp_manifest[namespace][label] = {"file": key, "count": len(pieces)}
            _atomic_write_json(self.tmp_dir / _MANIFEST_NAME, self._tmp_manifest)
        except Exception as e:
            if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                raise
            logger.warning(
                "decompose cache: failed to stage %r to tmp/ (%s: %s) -- this run itself is "
                "unaffected, but this solid won't be recoverable from tmp/ if the run is "
                "interrupted before it finishes",
                label,
                type(e).__name__,
                e,
            )

    def finalize(self, namespaces, usable_labels: dict) -> None:
        """Called ONCE, only after a run's decomposition pass(es)
        complete without raising -- builds a fresh consolidated
        `<namespace>.<token>/` directory (one file per piece) + its slice
        of `manifest.json` for every
        namespace in `namespaces` (the ones this run actually attempted
        -- e.g. `enclosures` is left out entirely when
        `Settings.voidGen` is False or there are no enclosures this run,
        so a namespace that wasn't touched keeps whatever was already
        cached for it, untouched, rather than being wiped), from every
        solid tracked this run (`record`/`store`, which only ever
        happens for a usable -- unique, trustworthy -- label; a label no
        longer present this run simply never entered `_all_pieces` and
        is therefore silently absent from the new cache, no explicit
        reconciliation needed). Discards `tmp/` once done (its data is
        now folded into the fresh consolidated files, for every
        namespace actually finalized).

        Never reached if the run raises partway through -- the previous
        run's own consolidated cache is left completely untouched in
        that case, and whatever `tmp/` staging exists (if `TMP_CACHE`)
        still reflects this run's own partial progress for the next
        `load_from_cache=True` run's `load()` to pick up.

        Writing the consolidated cache is defensive for the exact same
        reason `store()` is (see its own docstring): this runs at the
        very end of an otherwise fully successful decomposition, so a
        failure here must never propagate up and abort the rest of the
        pipeline (`build_solid_definition`/`build_void`/...) over what
        is, in the end, only a missed optimization opportunity for a
        future run. A namespace whose own write fails falls back to
        whatever was cached for it before (unchanged), and `tmp/` is
        kept (not cleared) whenever any namespace failed, so a future
        run can still recover this run's own progress from it."""
        manifest = {"global_key": self._global_key}
        any_failed = False
        written_dirs = {}
        for namespace in _NAMESPACES:
            if namespace not in namespaces:
                # Not attempted this run -- keep whatever was loaded at
                # the start of this run (or nothing, if there was none)
                # completely untouched.
                manifest[namespace] = self._manifest.get(namespace, {})
                continue
            labels = sorted(label for label in self._all_pieces[namespace] if label in usable_labels[namespace])
            # Written to a new directory: the previous one stays valid (and
            # referenced by the previous manifest) until the new manifest
            # is in place.
            dir_name = f"{namespace}.{uuid.uuid4().hex[:8]}"
            target = self.cache_dir / dir_name
            try:
                entries = {}
                for label in labels:
                    pieces = self._all_pieces[namespace][label]
                    key = label_key(label)
                    _write_pieces(pieces, target, key)
                    entries[label] = {"dir": dir_name, "file": key, "count": len(pieces)}
                manifest[namespace] = entries
                written_dirs[namespace] = dir_name
            except Exception as e:
                if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                    raise
                any_failed = True
                logger.warning(
                    "decompose cache: failed to write the consolidated %s (%s: %s) -- this run's "
                    "own decomposition result will not be cached for a future run, but this run "
                    "itself is unaffected. Falling back to whatever was cached before (if "
                    "anything); keeping tmp/ staging so a future run can still recover this run's "
                    "own progress",
                    target,
                    type(e).__name__,
                    e,
                )
                manifest[namespace] = self._manifest.get(namespace, {})
                shutil.rmtree(target, ignore_errors=True)

        try:
            self.cache_dir.mkdir(parents=True, exist_ok=True)
            _atomic_write_json(self.cache_dir / _MANIFEST_NAME, manifest)
        except Exception as e:
            if STRICT_EXCEPTIONS & STRICT_LEVEL_REPAIR:
                raise
            any_failed = True
            logger.warning(
                "decompose cache: failed to write %s (%s: %s) -- this run's own decomposition "
                "result will not be cached for a future run, but this run itself is unaffected",
                self.cache_dir / _MANIFEST_NAME,
                type(e).__name__,
                e,
            )
            for dir_name in written_dirs.values():
                shutil.rmtree(self.cache_dir / dir_name, ignore_errors=True)
            written_dirs = {}

        # The new manifest is in place: older data of the finalized
        # namespaces (previous directories, or a single-file `<ns>.bin`
        # from cache format 1) is no longer referenced.
        for namespace, dir_name in written_dirs.items():
            for old in self.cache_dir.glob(f"{namespace}.*"):
                if old.name == dir_name:
                    continue
                if old.is_dir():
                    shutil.rmtree(old, ignore_errors=True)
                else:
                    old.unlink(missing_ok=True)

        if not any_failed and self.tmp_dir.exists():
            shutil.rmtree(self.tmp_dir)
