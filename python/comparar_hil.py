"""Etapa 3 — Comparação entre a resposta HIL (controlador no Pico) e a ideal.

A resposta ideal é calculada com o modelo discreto Gp(z) (ZOH) e D(z), usando
exatamente os sinais r[k] e d[k] registrados no ensaio (superposição):
    Y(z) = T(z) R(z) + S_d(z) D(z),   T = DGp/(1+DGp),  S_d = Gp/(1+DGp)
    U(z) = D/(1+DGp) R(z) - DGp/(1+DGp) D(z)

Uso:
    .venv/bin/python python/comparar_hil.py dados/hil_completo.csv
"""
import argparse
import json
import sys
import warnings
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import control as ct

sys.path.insert(0, str(Path(__file__).resolve().parent))
from modelo_planta import TS                         # noqa: E402
from projeto_controlador import projetar             # noqa: E402
from metricas import metricas_degrau, formatar       # noqa: E402

RAIZ = Path(__file__).resolve().parents[1]


def carregar(caminho):
    a = np.genfromtxt(caminho, delimiter=",", names=True)
    return {n: a[n] for n in a.dtype.names}


def resposta_ideal(proj, r, d):
    Gz, Dz = proj["Gz"], proj["Dz"]
    L = Dz * Gz
    T = ct.minreal(ct.feedback(L, 1), tol=1e-7, verbose=False)
    Sd = ct.minreal(ct.feedback(Gz, Dz), tol=1e-7, verbose=False)
    Tu = ct.minreal(ct.feedback(Dz, Gz), tol=1e-7, verbose=False)
    Ud = ct.minreal(-ct.feedback(L, 1), tol=1e-7, verbose=False)
    t = np.arange(len(r)) * TS

    def sim(sys_, x):
        return np.asarray(ct.forced_response(sys_, T=t, U=x).outputs).ravel()

    y = sim(T, r) + sim(Sd, d)
    u = sim(Tu, r) + sim(Ud, d)
    return t, y, u


def main(argv=None):
    warnings.filterwarnings("ignore", module="control")
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?", default=str(RAIZ / "dados" / "hil_completo.csv"))
    ap.add_argument("--fig", help="arquivo da figura (padrão: figuras/comparacao_<csv>.png)")
    a = ap.parse_args(argv)

    caminho = Path(a.csv)
    dados = carregar(caminho)
    proj = projetar()
    k = dados["k"].astype(int)
    if np.any(np.diff(k) != 1) or k[0] != 0:
        print("AVISO: amostras ausentes na telemetria")
    r, d = dados["r"], dados["d"]
    t, y_id, u_id = resposta_ideal(proj, r, d)
    y_hil, u_hil = dados["y"], dados["u"]
    u_max = json.loads((RAIZ / "resultados" / "projeto.json").read_text())["u_max"]
    saturou = np.any(np.abs(u_hil) >= u_max - 1e-9)

    # métricas do 1º degrau (0 -> r[0]) até a primeira mudança de r ou d
    mud = np.nonzero((np.diff(r) != 0) | (np.diff(d) != 0))[0]
    n1 = mud[0] + 1 if len(mud) else len(r)
    m_hil = metricas_degrau(t[:n1], y_hil[:n1], r_final=r[0])
    m_id = metricas_degrau(t[:n1], y_id[:n1], r_final=r[0])
    erro = y_hil - y_id

    print(formatar(m_id, "Ideal (Gp(z) + D(z)), 1º degrau:"))
    print(formatar(m_hil, "HIL (Pico + planta contínua no PC), 1º degrau:"))
    print(f"máx |y_HIL - y_ideal| = {np.max(np.abs(erro)):.3e}")
    print(f"máx |u_HIL - u_ideal| = {np.max(np.abs(u_hil - u_id)):.3e}")
    if "texec_us" in dados:
        print(f"t_exec no Pico: média {dados['texec_us'].mean():.1f} us, "
              f"máx {dados['texec_us'].max():.0f} us (Ts = {TS*1e6:.0f} us)")
        print(f"atrasos de y: {int(dados['atrasos'][-1])}, estouros de Ts: "
              f"{int(dados['overruns'][-1])}")
    if saturou:
        print("ATENÇÃO: houve saturação; a comparação linear deixa de valer nesses trechos")

    fig, axs = plt.subplots(3, 1, figsize=(10, 9), sharex=True,
                            gridspec_kw={"height_ratios": [3, 2, 1.3]})
    axs[0].step(t, r, where="post", c="k", ls="--", lw=1, label="r[k]")
    axs[0].plot(t, y_id, c="tab:gray", lw=3, alpha=0.6, label="y ideal (Gp(z), python-control)")
    axs[0].plot(t, y_hil, ".", c="tab:blue", ms=2.5, label="y HIL (controlador no RP2040)")
    if np.any(d != 0):
        ax_d = axs[0].twinx()
        ax_d.step(t, d, where="post", c="tab:orange", lw=1, alpha=0.7)
        ax_d.set_ylabel("perturbação d", color="tab:orange")
        ax_d.set_ylim(-0.5, max(1.0, d.max() * 4))
    axs[0].set_ylabel("saída")
    axs[0].legend(loc="lower right", fontsize=8)
    axs[0].set_title(f"HIL × ideal — 1º degrau: Mp {m_hil['sobressinal_pct']:.2f} % "
                     f"(ideal {m_id['sobressinal_pct']:.2f} %), Tacom {m_hil['t_acom']:.2f} s "
                     f"(ideal {m_id['t_acom']:.2f} s), ess {m_hil['erro_regime']:.1e}")
    axs[1].step(t, u_id, where="post", c="tab:gray", lw=3, alpha=0.6, label="u ideal")
    axs[1].step(t, u_hil, where="post", c="tab:red", lw=1, label="u HIL (Pico)")
    axs[1].set_ylabel("controle u")
    axs[1].legend(loc="upper right", fontsize=8)
    axs[2].plot(t, erro, c="tab:purple", lw=1)
    axs[2].set_ylabel("y_HIL − y_ideal")
    axs[2].set_xlabel("tempo [s]")
    for ax in axs:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    saida = Path(a.fig) if a.fig else RAIZ / "figuras" / f"comparacao_{caminho.stem}.png"
    fig.savefig(saida, dpi=150)
    print(f"Figura: {saida}")

    resumo = {"arquivo": str(caminho.name), "metricas_hil": m_hil, "metricas_ideal": m_id,
              "max_erro_y": float(np.max(np.abs(erro))),
              "max_erro_u": float(np.max(np.abs(u_hil - u_id))), "saturou": bool(saturou)}
    (RAIZ / "resultados" / f"comparacao_{caminho.stem}.json").write_text(
        json.dumps(resumo, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
