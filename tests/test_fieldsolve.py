import math

from mars.fieldsolve import Layer, Lines, Stackup


def microstrip():
    return Stackup([Layer("F.Cu", "copper", 0.035), Layer("d", "dielectric", 0.16, 4.3),
                    Layer("In1.Cu", "copper", 0.035)], planes=["In1.Cu"])


def test_microstrip_close_to_hammerstad():
    # w = 0.3, h = 0.16, er = 4.3, t = 35 um: Hammerstad-Jensen with thickness correction ~ 48-50 ohm
    z0, td, ee = Lines(microstrip()).single("F.Cu", 0.3)
    assert 46 < z0 < 51
    assert 2.9 < ee < 3.4
    assert abs(td - math.sqrt(ee) / 0.299792458) < 0.05


def test_symmetric_stripline_close_to_cohn():
    st = Stackup([Layer("In1.Cu", "copper", 0.035), Layer("a", "dielectric", 0.2, 4.0),
                  Layer("S", "copper", 0.0175), Layer("b", "dielectric", 0.2, 4.0),
                  Layer("In3.Cu", "copper", 0.035)], planes=["In1.Cu", "In3.Cu"])
    z0, td, ee = Lines(st).single("S", 0.15)
    assert abs(z0 - 52.6) / 52.6 < 0.04          # Cohn: about 52.6 ohm
    assert abs(ee - 4.0) < 0.02                  # homogeneous dielectric


def test_coupling_falls_with_spacing_and_pair_impedance():
    ln = Lines(microstrip())
    kb = [ln.pair("F.Cu", 0.3, g)["kb"] for g in (0.15, 0.3, 0.6)]
    assert kb[0] > kb[1] > kb[2] > 0
    p = ln.pair("F.Cu", 0.3, 0.15)
    assert p["z_odd"] < ln.single("F.Cu", 0.3)[0] < p["z_even"]
    assert p["kf_ps_per_mm"] < 0                 # microstrip FEXT is negative
