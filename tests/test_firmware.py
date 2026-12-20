"""Compila o código C do firmware para o PC e confere com o modelo Python."""
import shutil
import subprocess
import time
import warnings
from pathlib import Path

import numpy as np
import pytest

from controlador import ControladorDif
from projeto_controlador import projetar, controlador_de

RAIZ = Path(__file__).resolve().parents[1]
FW = RAIZ / "firmware"
warnings.filterwarnings("ignore", module="control")
pytestmark = pytest.mark.skipif(shutil.which("gcc") is None, reason="gcc ausente")


def _compilar(tmp_path, nome, fontes):
    exe = tmp_path / nome
    subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{FW/'src'}",
                    *map(str, fontes), "-o", str(exe)], check=True)
    return exe


def test_coeficientes_h_atualizado():
    proj = projetar()
    txt = (FW / "src" / "coeficientes.h").read_text()
    for nome, val in zip(("B0", "B1", "B2"), proj["num_d"]):
        linha = next(l for l in txt.splitlines() if l.startswith(f"#define CTRL_{nome} "))
        assert float(linha.split("(")[1].rstrip(")")) == pytest.approx(val, rel=1e-12)


@pytest.mark.parametrize("u_max", [None, 12.0])
def test_controlador_c_igual_python(tmp_path, u_max):
    exe = _compilar(tmp_path, "drv", [RAIZ / "tests" / "driver_controlador.c",
                                      FW / "src" / "controlador.c"])
    rng = np.random.default_rng(1)
    e = np.concatenate([np.ones(50), rng.normal(0, 0.5, 300)])
    args = [str(exe)] + ([str(u_max)] if u_max else [])
    out = subprocess.run(args, input="\n".join(f"{x:.17g}" for x in e), capture_output=True,
                         text=True, check=True).stdout
    u_c = np.array(out.split(), float)
    ctrl = controlador_de(projetar(), u_max=u_max or 100.0)
    u_py = np.array([ctrl.passo(x) for x in e])
    assert np.max(np.abs(u_c - u_py)) < 1e-9


def test_hil_ponta_a_ponta_com_emulador(tmp_path):
    """Firmware (núcleo C) num pty + planta_hil.py: deve reproduzir a resposta ideal."""
    exe = _compilar(tmp_path, "emu", [FW / "host" / "emulador_host.c",
                                      FW / "src" / "nucleo.c", FW / "src" / "controlador.c"])
    proc = subprocess.Popen([str(exe)], stdout=subprocess.PIPE, text=True)
    try:
        porta = proc.stdout.readline().split()[1]
        csv = tmp_path / "hil.csv"
        import planta_hil
        planta_hil.main(["--porta", porta, "--cenario", "completo", "--duracao", "8",
                         "--sem-grafico", "--saida", str(csv)])
    finally:
        proc.kill()
    import comparar_hil
    dados = comparar_hil.carregar(csv)
    assert len(dados["k"]) == 400
    assert np.all(np.diff(dados["k"]) == 1)
    assert dados["atrasos"][-1] == 0
    _, y_id, u_id = comparar_hil.resposta_ideal(projetar(), dados["r"], dados["d"])
    assert np.max(np.abs(dados["y"] - y_id)) < 1e-6
    assert np.max(np.abs(dados["u"] - u_id)) < 1e-4
    # a mudança de referência em t = 5 s é aplicada exatamente na amostra 250
    assert dados["r"][249] == 1.0 and dados["r"][250] == 0.5
