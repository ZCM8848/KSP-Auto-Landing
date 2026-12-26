from types import SimpleNamespace

from recovery.types import Situation


def test_situation_mapping() -> None:
    assert Situation.from_krpc(SimpleNamespace(name="flying")) == Situation.FLYING
    assert Situation.from_krpc(SimpleNamespace(name="pre_launch")) == Situation.PRE_LAUNCH
    assert Situation.from_krpc(SimpleNamespace(name="landed")) == Situation.LANDED
    assert Situation.from_krpc(None) == Situation.UNKNOWN
    assert Situation.from_krpc(SimpleNamespace(name="bogus")) == Situation.UNKNOWN


def test_vab_helipad_targets_distinct_and_aligned() -> None:
    import math

    from recovery.data import VAB_A_JNSQ, VAB_B_JNSQ, LandingSite

    assert isinstance(VAB_A_JNSQ, LandingSite)
    assert isinstance(VAB_B_JNSQ, LandingSite)
    assert VAB_A_JNSQ != VAB_B_JNSQ
    # JNSQ Kerbin equatorial radius ~1.6e6 m; pads are ~27-28 m apart E-W on the VAB roof.
    m_per_deg = math.radians(1.0) * 1_600_425.74
    d_east = (VAB_A_JNSQ.lon - VAB_B_JNSQ.lon) * m_per_deg
    d_north = (VAB_A_JNSQ.lat - VAB_B_JNSQ.lat) * m_per_deg
    assert 27.0 <= d_east <= 28.5
    assert abs(d_north) < 1.0

