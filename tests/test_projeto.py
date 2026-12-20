"""Verifica que o projeto atende aos requisitos do Grupo G7."""
import warnings

import numpy as np
import control as ct
import pytest

from modelo_planta import TS, PlantaContinua
from metricas import metricas_degrau
from projeto_controlador import projetar, controlador_de, simular_hibrido

warnings.filterwarnings("ignore", module="control")


@pytest.fixture(scope="module")
def proj():
    return projetar()


def test_gz_zoh_confere_formula_analitica(proj):
    # Gp(z) = (1 - z^-1) Z{Gp(s)/s}; polos em e^{-Ts} e e^{-10Ts}
    polos = np.sort(proj["Gz"].poles().real)
    assert polos == pytest.approx(np.sort([np.exp(-TS), np.exp(-10 * TS)]), rel=1e-12)
    assert ct.dcgain(proj["Gz"]) == pytest.approx(0.1, rel=1e-9)


def test_estavel_e_polos_no_lugar(proj):
    polos = proj["T"].poles()
    assert np.all(np.abs(polos) < 1)
    assert np.min(np.abs(polos - proj["zd"])) < 1e-9


def test_requisitos_degrau(proj):
    t = np.arange(0, 4, TS)
    y = np.asarray(ct.forced_response(proj["T"], T=t, U=np.ones_like(t)).outputs).ravel()
    m = metricas_degrau(t, y, 1.0)
    assert m["sobressinal_pct"] < 10.0                  # requisito
    assert m["sobressinal_pct"] == pytest.approx(4.6, abs=0.3)   # zeta = 0,7
    assert m["t_acom"] == pytest.approx(1.0, abs=0.1)   # Tacom ~ 1 s
    assert abs(m["erro_regime"]) < 1e-4                 # erro nulo ao degrau
    assert ct.dcgain(proj["T"]) == pytest.approx(1.0, abs=1e-9)


def test_hibrido_igual_discreto_nas_amostras(proj):
    n = 150
    r = np.ones(n)
    y_h, _, _, _ = simular_hibrido(proj, r)
    t = np.arange(n) * TS
    y_d = np.asarray(ct.forced_response(proj["T"], T=t, U=r).outputs).ravel()
    assert np.max(np.abs(y_h - y_d)) < 1e-9


def test_anti_windup_com_saturacao(proj):
    """Com |u| <= 15 o laço continua estável e sem erro em regime."""
    n = 400
    y, u, _, _ = simular_hibrido(proj, np.ones(n), u_max=15.0)
    assert np.max(np.abs(u)) <= 15.0 + 1e-12
    assert abs(y[-1] - 1.0) < 1e-3
    assert np.max(y) < 1.15


def test_planta_rk4_valor_final():
    p = PlantaContinua()
    for _ in range(1500):      # 30 s >> constante de tempo de 1 s
        y = p.passo(1.0)
    assert y == pytest.approx(0.1, rel=1e-6)
