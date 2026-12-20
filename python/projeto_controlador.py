"""Etapas 1 e 2 — Projeto do controlador discreto D(z) do Grupo G7.

Planta: Gp(s) = 1/((s+1)(s+10)),  Ts = 0,02 s
Requisitos: erro nulo ao degrau, zeta = 0,7 (sobressinal < 10 %), Tacom ~ 1 s (±2 %).

Executar a partir da raiz do projeto:
    .venv/bin/python python/projeto_controlador.py

Saídas:
    figuras/*.png                   gráficos de análise e resposta simulada
    resultados/projeto.json         parâmetros, coeficientes e métricas
    firmware/src/coeficientes.h     coeficientes da equação a diferenças (gerado)
"""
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
from modelo_planta import TS, NUM_S, DEN_S, PlantaContinua      # noqa: E402
from controlador import ControladorDif                          # noqa: E402
from metricas import metricas_degrau, formatar                  # noqa: E402

RAIZ = Path(__file__).resolve().parents[1]
FIG = RAIZ / "figuras"
RES = RAIZ / "resultados"

# ------------------------------------------------------------------ requisitos
ZETA = 0.7
TACOM = 1.0          # tempo de acomodação desejado (±2 %)
U_MAX = 100.0        # limite do "atuador" virtual (saturação no firmware)


def requisitos_plano_s(zeta=ZETA, tacom=TACOM):
    """sigma e wn para a faixa de ±2 %.

    Envoltória exp(-sigma t)/sqrt(1-zeta^2) = 0,02  =>
        sigma = -ln(0,02 sqrt(1 - zeta^2)) / Tacom
    (para zeta = 0,7 isto dá 4,26/Tacom; a regra 4/Tacom subestima sigma).
    """
    sigma = -np.log(0.02 * np.sqrt(1 - zeta**2)) / tacom
    wn = sigma / zeta
    wd = wn * np.sqrt(1 - zeta**2)
    return sigma, wn, wd


def projetar(ts=TS, zeta=ZETA, tacom=TACOM):
    """Projeto analítico por alocação dos polos dominantes no plano z."""
    Gs = ct.tf(NUM_S, DEN_S)
    Gz = ct.c2d(Gs, ts, method="zoh")          # Gp(z) com ZOH

    # Gp(z) = (b1 z + b0)/((z - pa)(z - pb))
    b1, b0 = np.asarray(Gz.num[0][0], float)
    pa, pb = np.exp(-1.0 * ts), np.exp(-10.0 * ts)
    c = b0 / b1                                 # zero de Gp(z) em z = -c

    sigma, wn, wd = requisitos_plano_s(zeta, tacom)
    sd = complex(-sigma, wd)
    zd = np.exp(sd * ts)                        # polo desejado no plano z
    r, th = abs(zd), np.angle(zd)
    alpha1, alpha0 = -2 * r * np.cos(th), r**2  # z^2 + alpha1 z + alpha0

    # D(z) = K (z - pa)(z - pb) / ((z - 1)(z - p))
    # L(z) = D Gp = K b1 (z + c) / ((z - 1)(z - p))
    # 1 + L = 0  =>  z^2 + (K b1 - 1 - p) z + (p + K b1 c) = 0
    Kb = (1 + alpha1 + alpha0) / (1 + c)
    K = Kb / b1
    p = alpha0 - Kb * c

    num_d = K * np.poly([pa, pb])               # [b0, b1, b2] de D(z)
    den_d = np.poly([1.0, p])                   # [1, a1, a2]
    Dz = ct.tf(num_d, den_d, ts)

    L = Dz * Gz
    # minreal remove os cancelamentos exatos polo-zero (z = pa e z = pb)
    T = ct.minreal(ct.feedback(L, 1), tol=1e-7, verbose=False)
    Tu = ct.minreal(ct.feedback(Dz, Gz), tol=1e-7, verbose=False)   # R -> U

    return dict(Gs=Gs, Gz=Gz, Dz=Dz, L=L, T=T, Tu=Tu, K=K, p=p, c=c, b1=b1, b0=b0,
                pa=pa, pb=pb, zd=zd, sigma=sigma, wn=wn, wd=wd,
                num_d=num_d, den_d=den_d)


def controlador_de(proj, u_max=U_MAX):
    b = proj["num_d"]
    a = proj["den_d"]
    return ControladorDif(b0=b[0], b1=b[1], b2=b[2], a1=a[1], a2=a[2], u_max=u_max)


def simular_hibrido(proj, r, d=None, ts=TS, u_max=U_MAX, n_sub=20):
    """Controlador discreto + planta CONTÍNUA (RK4 com u mantido por ZOH).

    Mesmo procedimento usado pelo script HIL, mas sem a serial: serve para
    verificar o comportamento entre amostras e o efeito da saturação.
    r, d: vetores por amostra (referência e perturbação na entrada da planta).
    """
    n = len(r)
    d = np.zeros(n) if d is None else np.asarray(d, float)
    ctrl = controlador_de(proj, u_max)
    planta = PlantaContinua(n_sub=n_sub)
    y = np.zeros(n)
    u = np.zeros(n)
    tf_, yf = [0.0], [0.0]
    for k in range(n):
        y[k] = planta.saida()
        u[k] = ctrl.passo(r[k] - y[k])
        # integra com saída fina para mostrar o comportamento entre amostras
        for j in range(n_sub):
            planta.passo(u[k] + d[k], ts / n_sub)
            tf_.append(k * ts + (j + 1) * ts / n_sub)
            yf.append(planta.saida())
    return y, u, np.array(tf_), np.array(yf)


def coeficientes_c(proj, u_max=U_MAX):
    b = proj["num_d"]
    a = proj["den_d"]
    return f"""/* ARQUIVO GERADO por python/projeto_controlador.py — não editar à mão. */
#ifndef COEFICIENTES_H
#define COEFICIENTES_H

/* Grupo G7 — Gp(s) = 1/((s+1)(s+10)), Ts = {TS} s
 * D(z) = K (z - {proj['pa']:.10f})(z - {proj['pb']:.10f}) / ((z - 1)(z - {proj['p']:.10f}))
 * K = {proj['K']:.10f}
 * u[k] = -A1 u[k-1] - A2 u[k-2] + B0 e[k] + B1 e[k-1] + B2 e[k-2]
 */
#define TS_US   {int(round(TS * 1e6))}u
#define CTRL_B0 ({b[0]:.15e})
#define CTRL_B1 ({b[1]:.15e})
#define CTRL_B2 ({b[2]:.15e})
#define CTRL_A1 ({a[1]:.15e})
#define CTRL_A2 ({a[2]:.15e})
#define CTRL_UMAX ({u_max:.6f})

#endif
"""


# ---------------------------------------------------------------- gráficos
def _circulo_unitario(ax):
    th = np.linspace(0, 2 * np.pi, 400)
    ax.plot(np.cos(th), np.sin(th), "k--", lw=0.8, label="círculo unitário")


def _curva_zeta(ax, zeta, ts, wmax):
    wn = np.linspace(0, wmax, 400)
    s = -zeta * wn + 1j * wn * np.sqrt(1 - zeta**2)
    z = np.exp(s * ts)
    ax.plot(z.real, z.imag, ":", c="tab:green", lw=1, label=f"ζ = {zeta}")
    ax.plot(z.real, -z.imag, ":", c="tab:green", lw=1)


def figura_polos_zeros(proj, nome):
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.8))

    def desenhar(ax, sys_, ms=9):
        if sys_ is proj["Gz"]:
            # zeros de D (vermelho, maiores) sobre os polos de Gp: cancelamento
            for s_, m, cor, lab, tam in ((proj["Dz"], "s", "tab:red", "$D$", ms + 4),
                                         (proj["Gz"], "x", "tab:blue", "$G_p$", ms)):
                p, z = s_.poles(), s_.zeros()
                ax.plot(p.real, p.imag, m, c=cor, ms=tam, mew=2, mfc="none",
                        label=f"polos {lab}")
                ax.plot(z.real, z.imag, "o", mfc="none", c=cor, ms=tam, mew=1.5,
                        label=f"zeros {lab}")
        else:
            p, z = sys_.poles(), sys_.zeros()
            ax.plot(p.real, p.imag, "x", c="tab:purple", ms=ms, mew=2, label="polos T(z)")
            ax.plot(z.real, z.imag, "o", mfc="none", c="tab:purple", ms=ms, label="zeros T(z)")
            zd = np.array([proj["zd"], np.conj(proj["zd"])])
            ax.plot(zd.real, zd.imag, "*", c="tab:orange", ms=ms + 5, alpha=0.6,
                    label="polos desejados")

    for ax, sys_, tit in ((axs[0], proj["Gz"], "Planta $G_p(z)$ e controlador $D(z)$"),
                          (axs[1], proj["T"], "Malha fechada $T(z)$")):
        _circulo_unitario(ax)
        desenhar(ax, sys_)
        ax.set_aspect("equal")
        ax.set_xlim(-1.2, 1.2)
        ax.set_ylim(-1.2, 1.2)
        ax.grid(alpha=0.3)
        ax.set_title(tit)
        ax.set_xlabel("Re(z)")
        ax.set_ylabel("Im(z)")
        ax.legend(fontsize=7, loc="lower left")
        # detalhe próximo de z = 1
        ins = ax.inset_axes([0.05, 0.62, 0.42, 0.34])
        th = np.linspace(-0.2, 0.2, 100)
        ins.plot(np.cos(th), np.sin(th), "k--", lw=0.8)
        desenhar(ins, sys_, ms=7)
        ins.set_xlim(0.78, 1.03)
        ins.set_ylim(-0.11, 0.11)
        ins.grid(alpha=0.3)
        ins.tick_params(labelsize=6)
        ax.indicate_inset_zoom(ins, edgecolor="gray")
    fig.tight_layout()
    fig.savefig(FIG / nome, dpi=150)
    plt.close(fig)


def figura_lugar_raizes(proj, nome):
    """Lugar das raízes de 1 + K·L1(z), L1 = (z-pa)(z-pb)/((z-1)(z-p)) · Gp(z)."""
    L1 = proj["L"] / proj["K"]
    num = np.asarray(L1.num[0][0], float)
    den = np.asarray(L1.den[0][0], float)
    n = max(len(num), len(den))
    num = np.pad(num, (n - len(num), 0))
    den = np.pad(den, (n - len(den), 0))
    ks = np.concatenate([np.linspace(0, 3 * proj["K"], 1500), np.linspace(3 * proj["K"], 800, 600)])
    raizes = np.array([np.sort_complex(np.roots(den + k * num)) for k in ks])

    fig, axs = plt.subplots(1, 2, figsize=(11, 4.8))
    for ax, lim in ((axs[0], (-1.3, 1.3, -1.3, 1.3)), (axs[1], (0.75, 1.02, -0.15, 0.15))):
        _circulo_unitario(ax)
        _curva_zeta(ax, ZETA, TS, 60)
        th = np.linspace(0, 2 * np.pi, 300)
        rr = np.exp(-proj["sigma"] * TS)
        ax.plot(rr * np.cos(th), rr * np.sin(th), "-.", c="tab:gray", lw=0.8,
                label=f"|z| = e^(-σTs), Tacom = {TACOM} s")
        for j in range(raizes.shape[1]):
            ax.plot(raizes[:, j].real, raizes[:, j].imag, ".", ms=1.5, c="tab:blue")
        pc = proj["T"].poles()
        ax.plot(pc.real, pc.imag, "rs", ms=7, mfc="none", mew=1.5, label=f"K = {proj['K']:.2f}")
        p1 = np.roots(den)
        ax.plot(p1.real, p1.imag, "kx", ms=9, mew=2, label="polos de L(z)")
        z1 = np.roots(num[np.argmax(np.abs(num) > 0):])
        ax.plot(z1.real, z1.imag, "ko", mfc="none", ms=9, label="zeros de L(z)")
        ax.set_xlim(*lim[:2])
        ax.set_ylim(*lim[2:])
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.set_xlabel("Re(z)")
        ax.set_ylabel("Im(z)")
    axs[0].set_title("Lugar das raízes de $D(z)G_p(z)$ (K variável)")
    axs[1].set_title("Detalhe próximo de z = 1")
    axs[1].legend(fontsize=7, loc="lower left")
    fig.tight_layout()
    fig.savefig(FIG / nome, dpi=150)
    plt.close(fig)


def figura_bode(proj, nome):
    L = proj["L"]
    gm, pm, wcg, wcp = ct.margin(L)
    w = np.logspace(-2, np.log10(np.pi / TS), 600)
    mag, fase, w = ct.frequency_response(L, w)
    magD, faseD, _ = ct.frequency_response(proj["Dz"], w)
    fase = np.unwrap(fase)
    fig, axs = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True)
    axs[0].semilogx(w, 20 * np.log10(mag), label="$L(e^{j\\omega T_s}) = D G_p$")
    axs[0].semilogx(w, 20 * np.log10(magD), "--", label="$D(e^{j\\omega T_s})$")
    axs[0].axhline(0, c="k", lw=0.7)
    axs[0].axvline(wcp, c="tab:red", ls=":", lw=1)
    axs[0].set_ylabel("Magnitude [dB]")
    axs[0].legend()
    axs[0].grid(True, which="both", alpha=0.3)
    axs[1].semilogx(w, np.degrees(fase), label="L")
    axs[1].semilogx(w, np.degrees(np.unwrap(faseD)), "--", label="D")
    axs[1].axhline(-180, c="k", lw=0.7)
    axs[1].axvline(wcp, c="tab:red", ls=":", lw=1)
    axs[1].set_ylabel("Fase [graus]")
    axs[1].set_xlabel("ω [rad/s]  (limite de Nyquist π/Ts = %.0f rad/s)" % (np.pi / TS))
    axs[1].grid(True, which="both", alpha=0.3)
    axs[1].legend()
    axs[0].set_title(f"Resposta em frequência — MF = {pm:.1f}° em {wcp:.2f} rad/s, "
                     f"MG = {20*np.log10(gm):.1f} dB em {wcg:.1f} rad/s")
    fig.tight_layout()
    fig.savefig(FIG / nome, dpi=150)
    plt.close(fig)
    return gm, pm, wcg, wcp


def figura_degrau(proj, nome, tfim=3.0):
    n = int(round(tfim / TS)) + 1
    k = np.arange(n)
    t = k * TS
    r = np.ones(n)
    resp = ct.forced_response(proj["T"], T=t, U=r)
    y = np.asarray(resp.outputs).ravel()
    u = np.asarray(ct.forced_response(proj["Tu"], T=t, U=r).outputs).ravel()
    yh, uh, tfino, yfino = simular_hibrido(proj, r)
    m = metricas_degrau(t, y, r_final=1.0)

    fig, axs = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True)
    axs[0].plot(tfino, yfino, c="tab:gray", lw=1, label="y(t) planta contínua (híbrida)")
    axs[0].step(t, r, where="post", c="k", ls="--", lw=1, label="r[k]")
    axs[0].plot(t, y, ".", c="tab:blue", ms=4, label="y[k] — T(z) com $G_p(z)$ (ZOH)")
    axs[0].axhspan(0.98, 1.02, color="tab:green", alpha=0.12, label="faixa ±2 %")
    axs[0].axvline(m["t_acom"], c="tab:green", ls=":", lw=1)
    axs[0].set_ylabel("saída")
    axs[0].legend(fontsize=8, loc="lower right")
    axs[0].grid(alpha=0.3)
    axs[0].set_title(f"Resposta ao degrau unitário — Mp = {m['sobressinal_pct']:.2f} %, "
                     f"Tacom = {m['t_acom']:.2f} s, tr = {m['t_subida']:.2f} s, "
                     f"ess = {m['erro_regime']:.1e}")
    axs[1].step(t, u, where="post", c="tab:red", label="u[k]")
    axs[1].set_ylabel("controle u[k]")
    axs[1].set_xlabel("tempo [s]")
    axs[1].grid(alpha=0.3)
    axs[1].legend()
    fig.tight_layout()
    fig.savefig(FIG / nome, dpi=150)
    plt.close(fig)
    return m, float(np.max(np.abs(y - yh)))


def main():
    warnings.filterwarnings("ignore", module="control")
    FIG.mkdir(exist_ok=True)
    RES.mkdir(exist_ok=True)
    proj = projetar()

    print("=" * 70)
    print("PROJETO G7 — Gp(s) = 1/((s+1)(s+10)), Ts = %.3f s" % TS)
    print("=" * 70)
    print("Gp(z) (ZOH):", proj["Gz"])
    print(f"sigma = {proj['sigma']:.4f} 1/s, wn = {proj['wn']:.4f} rad/s, wd = {proj['wd']:.4f} rad/s")
    print(f"polo desejado z = {proj['zd']:.6f}  (|z| = {abs(proj['zd']):.6f}, "
          f"ang = {np.angle(proj['zd']):.6f} rad)")
    print(f"K = {proj['K']:.6f}, p = {proj['p']:.6f}")
    print("D(z) =", proj["Dz"])
    print("polos de malha fechada:", np.round(proj["T"].poles(), 6))
    b, a = proj["num_d"], proj["den_d"]
    eq = (f"u[k] = {-a[1]:+.6f} u[k-1] {-a[2]:+.6f} u[k-2] "
          f"{b[0]:+.6f} e[k] {b[1]:+.6f} e[k-1] {b[2]:+.6f} e[k-2]")
    print("Equação a diferenças:\n  " + eq)

    figura_polos_zeros(proj, "polos_zeros.png")
    figura_lugar_raizes(proj, "lugar_raizes.png")
    gm, pm, wcg, wcp = figura_bode(proj, "bode.png")
    m, desvio_hib = figura_degrau(proj, "degrau_simulado.png")
    print(formatar(m, "Métricas (simulação com Gp(z)):"))
    print(f"Margens: MG = {20*np.log10(gm):.2f} dB, MF = {pm:.2f} graus")
    print(f"Máx. |y_discreto - y_híbrido| nas amostras = {desvio_hib:.2e}")

    estab = bool(np.all(np.abs(proj["T"].poles()) < 1))
    dados = {
        "Ts": TS, "zeta": ZETA, "Tacom_desejado": TACOM, "u_max": U_MAX,
        "sigma": proj["sigma"], "wn": proj["wn"], "wd": proj["wd"],
        "z_desejado": [proj["zd"].real, proj["zd"].imag],
        "Gz_num": list(map(float, proj["Gz"].num[0][0])),
        "Gz_den": list(map(float, proj["Gz"].den[0][0])),
        "K": proj["K"], "p": proj["p"], "zeros_D": [proj["pa"], proj["pb"]],
        "D_num": list(map(float, b)), "D_den": list(map(float, a)),
        "polos_mf": [[float(z.real), float(z.imag)] for z in proj["T"].poles()],
        "estavel": estab, "metricas": m, "equacao": eq,
        "MG_dB": float(20 * np.log10(gm)), "MF_graus": float(pm),
        "w_cg": float(wcg), "w_cp": float(wcp),
    }
    (RES / "projeto.json").write_text(json.dumps(dados, indent=2, ensure_ascii=False))
    (RAIZ / "firmware" / "src" / "coeficientes.h").write_text(coeficientes_c(proj))
    print("Gerados: figuras/*.png, resultados/projeto.json, firmware/src/coeficientes.h")


if __name__ == "__main__":
    main()
