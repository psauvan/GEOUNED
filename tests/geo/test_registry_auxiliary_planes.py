"""The surface registry merges an auxiliary plane (one GEOUNED builds itself, `PlaneParams.real` False) with a real
plane within the wide add_pln_* tolerance whatever the registration order, and the written plane is always the real
one."""

import pytest

from geouned.geo import GVector
from geouned.GEOUNED.utils.data_classes import Tolerances
from geouned.GEOUNED.utils.geouned_classes import GeounedSurface, SurfacesDict

GAP = 5.0e-3  # mm: above pln_distance (1e-4), below add_pln_distance (1e-2)


def _plane(z, axis_z=1.0, real=True):
    return GeounedSurface(("Plane", (GVector(0, 0, z), GVector(0, 0, axis_z), 1.0, 1.0, real)))


def _registry():
    return SurfacesDict(tolerances=Tolerances())


@pytest.mark.parametrize("axis_z", [1.0, -1.0])
def test_auxiliary_after_real_merges_and_keeps_real(axis_z):
    reg = _registry()
    real_id, _ = reg.add_plane(_plane(10.0), False)
    aux_id, exist = reg.add_plane(_plane(10.0 + GAP, axis_z, real=False), False)
    assert exist and aux_id == real_id
    assert len(reg["PZ"]) == 1
    stored = reg["PZ"][0].Surf
    assert stored.real and stored.Position.z == pytest.approx(10.0) and stored.Axis.z == pytest.approx(1.0)


@pytest.mark.parametrize("axis_z", [1.0, -1.0])
def test_real_after_auxiliary_replaces_it(axis_z):
    reg = _registry()
    aux_id, _ = reg.add_plane(_plane(10.0 + GAP, real=False), False)
    real_id, exist = reg.add_plane(_plane(10.0, axis_z), False)
    assert exist and real_id == aux_id
    assert len(reg["PZ"]) == 1
    stored = reg["PZ"][0].Surf
    # the stored plane takes the real geometry but keeps the sense of its own axis (earlier references were signed
    # against it), so it is the same plane as the real one, oriented as the auxiliary one was
    assert stored.real
    assert stored.Position.z == pytest.approx(10.0)
    assert stored.Axis.z == pytest.approx(1.0)


def test_two_real_planes_keep_the_strict_tolerance():
    reg = _registry()
    reg.add_plane(_plane(10.0), False)
    _, exist = reg.add_plane(_plane(10.0 + GAP), False)
    assert not exist
    assert len(reg["PZ"]) == 2
