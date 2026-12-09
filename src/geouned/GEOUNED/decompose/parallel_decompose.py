"""
GEOUNED/decompose/parallel_decompose.py

Multi-process decomposition (`Options.n_process > 1`).

Native CAD objects (OCP/pythonocc-core shapes) cannot be pickled, so they
never cross a process boundary: the parent writes the solids to decompose
to binary files (`geo.Gexport_binary`, OCCT's native `BinTools` format),
a worker reads them, runs `main_split` and writes the decomposed pieces
back to binary files, and the parent reads those back as soon as the
worker reports them as done. Only file paths, indices, piece counts and
`Options`/`Tolerances` travel through the process pool.

Every solid is written to its own file, exactly as it is in memory, and
read back alone: never grouped into a native compound (see
`_write_solids`).

Work is handed out in batches of `Options.batch_size` consecutive solids
(default 1). Batches are given to workers as they become free (the pool's
own task queue: a worker only takes the next batch once it has finished
the previous one), never split into fixed shares up front --
decomposition times vary by orders of magnitude between solids, so a
fixed share per worker would leave workers idle while one of them is
still on a long list.

The work directory is `<cache_dir>/parallel/<namespace>/` (`input/`,
`output/`). It is cleared at the start of every parallel decomposition
pass and removed by `cleanup_work_dir` once the run no longer needs the
decomposed pieces on disk.

Windows (and macOS) start workers with `spawn`: every worker re-imports
the user's script as a module, so a script that runs a parallel
conversion must protect its top-level code with
`if __name__ == "__main__":`.
"""

from __future__ import annotations

import logging
import os
import shutil
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from concurrent.futures.process import BrokenProcessPool
from pathlib import Path

from tqdm import tqdm

from ...geo import CAD_ENGINE, Gexport_binary, Gload_binary
from ..utils.log_utils import setup_logger
from .decom_one_generators import main_split

logger = logging.getLogger("general_logger")

_WORK_DIR_NAME = "parallel"


def work_dir(cache_dir) -> Path:
    return Path(cache_dir) / _WORK_DIR_NAME


def cleanup_work_dir(cache_dir) -> None:
    path = work_dir(cache_dir)
    if path.exists():
        shutil.rmtree(path, ignore_errors=True)


def _split(items: list, size: int) -> list:
    """Consecutive slices of `items` of at most `size` elements."""
    return [items[i : i + size] for i in range(0, len(items), size)]


def _solid_file(directory, index: int, j: int) -> str:
    return str(Path(directory) / f"{index}_{j}.bin")


def _write_solids(solids, directory, index: int) -> None:
    """One file per solid, each written exactly as it is in memory (see
    `geo.Gexport_binary`)."""
    for j, solid in enumerate(solids):
        Gexport_binary(solid, _solid_file(directory, index, j))


def _read_solids(directory, index: int, count: int) -> list:
    return [Gload_binary(_solid_file(directory, index, j)) for j in range(count)]


def _init_worker(log_dir: str) -> None:
    """Each worker writes its own log files: loggers are configured per
    process, and several processes appending to the same file would mix
    their lines."""
    pid = os.getpid()
    log_path = Path(log_dir)
    log_path.mkdir(parents=True, exist_ok=True)
    setup_logger("general_logger", log_path / f"geouned_general_worker{pid}.log")
    setup_logger("fuzzy_logger", log_path / f"geouned_fuzzy_worker{pid}.log")
    setup_logger("solids_logger", log_path / f"geouned_solids_worker{pid}.log")


def _decompose_batch(batch, options, tolerances, debug_folder):
    """Worker entry point. `batch` is `(input_dir, output_dir, indices,
    input_counts, enclosure_flags)`: solid `indices[k]` is read from its
    `input_counts[k]` files in `input_dir`, and its decomposed pieces are
    written to `output_dir`, one file per piece. Returns the piece count
    of each index. An exception propagates to the parent unchanged, as it
    would in the sequential path."""
    input_dir, output_dir, indices, input_counts, enclosure_flags = batch

    piece_counts = []
    for index, n_input, is_enclosure in zip(indices, input_counts, enclosure_flags):
        t0 = time.time()
        solids = _read_solids(input_dir, index, n_input)
        if debug_folder is not None:
            name = "origEnclosure" if is_enclosure else "origSolid"
            solids[0].export_step(str(Path(debug_folder) / f"{name}_{index}.stp"))

        comsolid = main_split(solids, options, tolerances)
        pieces = comsolid.Solids

        if debug_folder is not None:
            name = "compEnclosure" if is_enclosure else "compSolid"
            comsolid.export_step(str(Path(debug_folder) / f"{name}_{index}.stp"))

        _write_solids(pieces, output_dir, index)
        piece_counts.append(len(pieces))
        logger.info(f"worker {os.getpid()}: solid {index} decomposed in {len(pieces)} pieces ({time.time() - t0:.1f}s)")

    return indices, piece_counts


def decompose_in_parallel(targets, namespace, cache_dir, log_dir, options, tolerances, debug_folder, description, on_done):
    """Decomposes `targets` (a list of `(index, GeounedSolid)`) with
    `options.n_process` worker processes, in batches of
    `options.batch_size` solids. `on_done(index, pieces)` is called in the
    parent for every solid of a batch as soon as that batch is finished --
    the caller updates the `GeounedSolid` and the decompose cache there."""
    if not targets:
        return

    base = work_dir(cache_dir) / namespace
    if base.exists():
        shutil.rmtree(base)
    input_dir = base / "input"
    output_dir = base / "output"
    input_dir.mkdir(parents=True)
    output_dir.mkdir(parents=True)

    batches = []
    for group in _split(targets, options.batch_size):
        for index, m in group:
            _write_solids(m.Solids, input_dir, index)
        batches.append(
            (
                str(input_dir),
                str(output_dir),
                [index for index, _m in group],
                [len(m.Solids) for _index, m in group],
                [m.IsEnclosure for _index, m in group],
            )
        )

    n_workers = min(options.n_process, len(batches))

    # Workers are spawned processes: they import geouned afresh and read
    # the engine from the environment, so pin it to the parent's own.
    os.environ["GEOUNED_CAD_ENGINE"] = CAD_ENGINE

    debug = None if debug_folder is None else str(debug_folder)
    done_indices = set()
    executor = ProcessPoolExecutor(max_workers=n_workers, initializer=_init_worker, initargs=(str(log_dir),))
    try:
        # The pool keeps these in a queue and gives the next one to
        # whichever worker finishes first.
        futures = {executor.submit(_decompose_batch, batch, options, tolerances, debug): batch for batch in batches}

        with tqdm(total=len(targets), desc=description) as progress:
            for future in as_completed(futures):
                try:
                    indices, piece_counts = future.result()
                except BrokenProcessPool as e:
                    unfinished = sorted(index for index, _m in targets if index not in done_indices)
                    raise RuntimeError(
                        "A decomposition worker process died (most likely a native crash of the CAD kernel). "
                        f"Solids not decomposed yet: {unfinished}"
                    ) from e
                for index, n_pieces in zip(indices, piece_counts):
                    on_done(index, _read_solids(output_dir, index, n_pieces))
                    done_indices.add(index)
                progress.update(len(indices))
    except BaseException:
        executor.shutdown(wait=False, cancel_futures=True)
        raise
    executor.shutdown(wait=True)
