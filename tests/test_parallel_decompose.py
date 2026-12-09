"""
Tests for multi-process decomposition (`Options.n_process > 1`,
`GEOUNED/decompose/parallel_decompose.py`): it must give the same pieces
and cell definitions as the sequential path, interact with the decompose
cache the same way, and leave no work files behind.

The fixture mixes plain boxes (not split) with L-shaped solids (a box with
a corner cut away, split in 2 pieces with meta_surfaces=False), so the
workers do real splits.
"""

import json

import pytest

import geouned
from geouned.GEOUNED import core as core_module
from geouned.GEOUNED.decompose import parallel_decompose
from geouned.GEOUNED.loadfile import load_step as load_step_module
from geouned.geo import GLabelNode, Gcut, Gexport_step, Gmake_box


def _make_step(path):
    shapes = []
    for i in range(3):
        x = i * 30
        shapes.append(Gmake_box(x, 0, 0, x + 10, 10, 10))
        block = Gmake_box(x, 20, 0, x + 20, 40, 10)
        corner = Gmake_box(x + 10, 30, -1, x + 21, 41, 11)
        shapes.extend(Gcut(block, [corner]))
    Gexport_step(shapes, str(path))


def _run(tmp_path, step_path, n_process, out_name, load_from_cache=False, batch_size=5):
    settings = geouned.Settings(outPath=str(tmp_path / out_name), voidGen=False, load_from_cache=load_from_cache)
    options = geouned.Options(n_process=n_process, meta_surfaces=False, batch_size=batch_size)
    c = geouned.CadToCsg(options=options, settings=settings)
    c.load_step_file(str(step_path))
    c.decompose_solids()
    c.build_solid_definition()
    return c


def _summary(c):
    return [(len(m.Solids), round(m.Volume, 6), str(m.Definition)) for m in c.meta_list]


@pytest.mark.parametrize("batch_size", [1, 4, 10])
def test_parallel_matches_sequential(tmp_path, batch_size):
    # 6 solids: batch_size 4 leaves a last, partial batch; 10 puts them all in one
    step_path = tmp_path / "model.stp"
    _make_step(step_path)

    seq = _run(tmp_path, step_path, 1, "seq")
    par = _run(tmp_path, step_path, 2, "par", batch_size=batch_size)

    assert _summary(par) == _summary(seq)
    assert sorted(len(m.Solids) for m in par.meta_list) == [1, 1, 1, 2, 2, 2]
    # the work directory is removed once decomposition is done
    assert not parallel_decompose.work_dir(tmp_path / "par" / "decompose_cache").exists()


def test_parallel_run_feeds_and_reads_the_cache(tmp_path, monkeypatch):
    step_path = tmp_path / "model.stp"
    _make_step(step_path)
    labels = ["A", "B", "C", "D", "E", "F"]
    monkeypatch.setattr(
        load_step_module,
        "Gload_step_labels",
        lambda *args, **kwargs: [GLabelNode(label=label, parent=None, n_solids=1) for label in labels],
    )

    first = _run(tmp_path, step_path, 2, "out", load_from_cache=True)
    manifest = json.loads((tmp_path / "out" / "decompose_cache" / "manifest.json").read_text(encoding="utf-8"))
    assert set(manifest["solids"]) == set(labels)

    calls = []
    real = core_module.decompose_in_parallel

    def spy(targets, *args, **kwargs):
        calls.append(len(targets))
        return real(targets, *args, **kwargs)

    monkeypatch.setattr(core_module, "decompose_in_parallel", spy)
    second = _run(tmp_path, step_path, 2, "out", load_from_cache=True)
    # every solid is served from the cache: nothing is sent to the workers
    assert calls == [0]
    assert _summary(second) == _summary(first)


def test_n_process_and_batch_size_validation():
    with pytest.raises(ValueError):
        geouned.Options(n_process=0)
    with pytest.raises(TypeError):
        geouned.Options(n_process=2.0)
    with pytest.raises(ValueError):
        geouned.Options(batch_size=0)
    with pytest.raises(TypeError):
        geouned.Options(batch_size=True)
