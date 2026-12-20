"""Etapa 3 — Planta simulada no PC (HIL via serial) + monitor em tempo real.

O controlador D(z) roda no Raspberry Pi Pico. Este script contém APENAS a
planta Gp(s) = 1/((s+1)(s+10)), integrada em tempo contínuo (RK4, u mantido
constante durante Ts = ZOH), e o monitor gráfico (matplotlib + pyserial).

Ciclo de cada amostra (o relógio é o timer do Pico):
    Pico: timer -> lê y[k] -> calcula u[k] -> envia "U k u" -> atualiza -> "T ..."
    PC  : recebe "U k u" -> integra a planta por Ts com u[k] + d[k]
          -> (se houver) envia "R r[k+1]" -> envia "Y k+1 y[k+1]"

Uso (na raiz do projeto):
    .venv/bin/python python/planta_hil.py                 # porta detectada
    .venv/bin/python python/planta_hil.py --porta /dev/ttyACM0 --cenario completo
    .venv/bin/python python/planta_hil.py --sem-grafico --duracao 6 --cenario degrau

Durante o ensaio (janela do gráfico em foco):
    teclas 0-9   -> referência r = 0,0 ... 0,9 ; tecla 'u' -> r = 1,0
    tecla 'd'    -> liga/desliga perturbação de +2 na entrada da planta
"""
import argparse
import csv
import json
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import serial
from serial.tools import list_ports

sys.path.insert(0, str(Path(__file__).resolve().parent))
from modelo_planta import TS, PlantaContinua   # noqa: E402

RAIZ = Path(__file__).resolve().parents[1]
VID_RPI = 0x2E8A   # Raspberry Pi (RP2040)


# ------------------------------------------------------------------ cenários
def cenario(nome: str, duracao: float):
    """Retorna funções r(k) e d(k) (referência e perturbação na entrada)."""
    if nome == "degrau":
        return (lambda k: 1.0), (lambda k: 0.0)
    if nome == "completo":
        def r(k):
            t = k * TS
            if t < 5.0:
                return 1.0
            if t < 10.0:
                return 0.5          # mudança de setpoint
            return 1.0
        def d(k):
            t = k * TS
            return 5.0 if 13.0 <= t < 17.0 else 0.0   # perturbação de carga
        return r, d
    if nome == "manual":
        return None, None
    raise ValueError(f"cenário desconhecido: {nome}")


def achar_porta():
    for p in list_ports.comports():
        if p.vid == VID_RPI:
            return p.device
    for p in list_ports.comports():
        if "ACM" in p.device or "usbmodem" in p.device:
            return p.device
    raise SystemExit("Pico não encontrado: informe --porta")


# ---------------------------------------------------------------- laço HIL
class EnsaioHIL:
    COLUNAS = ["k", "t", "r", "y", "u", "d", "texec_us", "atrasos", "overruns",
               "y_planta", "lat_pc_ms"]

    def __init__(self, porta, nome_cenario="completo", duracao=20.0, baud=115200):
        self.ser = serial.Serial(porta, baud, timeout=1.0)
        self.duracao = duracao
        self.n_total = int(round(duracao / TS))
        self.r_fun, self.d_fun = cenario(nome_cenario, duracao)
        self.manual = self.r_fun is None
        self.r_manual = 1.0
        self.d_manual = 0.0
        self.planta = PlantaContinua(n_sub=20)
        self.linhas = []                       # registros completos (CSV)
        self.buf = {c: deque(maxlen=self.n_total + 10) for c in ("t", "r", "y", "u")}
        self.lock = threading.Lock()
        self.fim = threading.Event()
        self.erro = None
        self._d = {}                           # d[k] aplicado (para o CSV)
        self._y = {0: 0.0}                     # y[k] da planta (para conferência)
        self._lat = {}
        self.ultimo_k = -1

    def r(self, k):
        return self.r_manual if self.manual else self.r_fun(k)

    def d(self, k):
        return self.d_manual if self.manual else self.d_fun(k)

    def _enviar(self, txt):
        self.ser.write(txt.encode("ascii"))

    def executar(self):
        try:
            self._executar()
        except Exception as exc:     # repassa ao thread principal
            self.erro = exc
        finally:
            try:
                self._enviar("P\n")
            except Exception:
                pass
            self.fim.set()

    def _executar(self):
        self._enviar("P\n")
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.planta.reset()
        self.r_enviado = self.r(0)
        self._enviar(f"R {self.r_enviado:.9g}\n")
        self._enviar("S\n")
        while not self.fim.is_set():
            bruto = self.ser.readline()
            if not bruto:
                raise RuntimeError("tempo esgotado esperando o microcontrolador")
            t_rx = time.perf_counter()
            partes = bruto.decode("ascii", "replace").split()
            if not partes:
                continue
            tipo = partes[0]
            if tipo == "U":
                k, u = int(partes[1]), float(partes[2])
                dk = self.d(k)
                self._d[k] = dk
                y_novo = self.planta.passo(u + dk, TS)      # planta contínua
                self._y[k + 1] = y_novo
                r_prox = self.r(k + 1)
                if r_prox != self.r_enviado:            # vale a partir de k+1
                    self._enviar(f"R {r_prox:.9g}\n")
                    self.r_enviado = r_prox
                self._enviar(f"Y {k + 1} {y_novo:.9g}\n")
                self._lat[k] = (time.perf_counter() - t_rx) * 1e3
            elif tipo == "T":
                k = int(partes[1])
                r, y, u = map(float, partes[2:5])
                texec, atr, ovr = map(int, partes[5:8])
                reg = [k, k * TS, r, y, u, self._d.pop(k, 0.0), texec, atr, ovr,
                       self._y.pop(k, np.nan), self._lat.pop(k, np.nan)]
                with self.lock:
                    self.linhas.append(reg)
                    for c, v in zip(("t", "r", "y", "u"), (k * TS, r, y, u)):
                        self.buf[c].append(v)
                self.ultimo_k = k
                if k + 1 >= self.n_total:
                    break
            elif tipo == "I":
                print("[pico]", " ".join(partes[1:]))

    def salvar(self, caminho: Path):
        caminho.parent.mkdir(parents=True, exist_ok=True)
        with open(caminho, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(self.COLUNAS)
            w.writerows(self.linhas)

    def resumo(self):
        if not self.linhas:
            return "nenhuma amostra registrada"
        a = np.array(self.linhas, float)
        lat = a[:, 10][~np.isnan(a[:, 10])]
        return (f"amostras: {len(a)} | atrasos de y: {int(a[-1, 7])} | "
                f"estouros de Ts: {int(a[-1, 8])} | t_exec no Pico: "
                f"média {a[:, 6].mean():.0f} us, máx {a[:, 6].max():.0f} us | "
                f"latência da planta no PC: média {lat.mean():.2f} ms, máx {lat.max():.2f} ms")


# ---------------------------------------------------------- monitor gráfico
def monitor(ensaio: EnsaioHIL, u_max: float, arquivo_fig: Path):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.canvas.manager.set_window_title("G7 — HIL Raspberry Pi Pico — tempo real")
    lr, = ax1.step([], [], where="post", c="k", ls="--", label="r[k]")
    ly, = ax1.plot([], [], c="tab:blue", label="y[k] (planta no PC)")
    lu, = ax2.step([], [], where="post", c="tab:red", label="u[k] (Pico)")
    for s in (+1, -1):
        ax2.axhline(s * u_max, c="tab:red", ls=":", lw=1)
    ax2.text(0.01, 0.93, f"saturação ±{u_max:g}", transform=ax2.transAxes,
             fontsize=8, color="tab:red", va="top")
    for ax in (ax1, ax2):
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right")
        ax.set_xlim(0, ensaio.duracao)
    ax1.set_ylabel("r, y")
    ax2.set_ylabel("u")
    ax2.set_xlabel("tempo [s]")
    titulo = ax1.set_title("aguardando o Pico...")
    sat_txt = ax2.text(0.99, 0.05, "", transform=ax2.transAxes, ha="right",
                       color="tab:red", fontweight="bold")

    def atualizar(_):
        with ensaio.lock:
            t = np.fromiter(ensaio.buf["t"], float)
            r = np.fromiter(ensaio.buf["r"], float)
            y = np.fromiter(ensaio.buf["y"], float)
            u = np.fromiter(ensaio.buf["u"], float)
        if len(t):
            lr.set_data(t, r)
            ly.set_data(t, y)
            lu.set_data(t, u)
            ax1.set_ylim(min(-0.1, y.min() - 0.1), max(1.2, y.max() + 0.1, r.max() + 0.1))
            ax2.set_ylim(min(-1, u.min() * 1.1), max(1, u.max() * 1.1))
            pert = ensaio.d(ensaio.ultimo_k) if ensaio.ultimo_k >= 0 else 0.0
            titulo.set_text(f"t = {t[-1]:5.2f} s   r = {r[-1]:.3f}   y = {y[-1]:.4f}   "
                            f"u = {u[-1]:.3f}   d = {pert:g}")
            sat_txt.set_text("SATURADO" if abs(u[-1]) >= u_max - 1e-9 else "")
        if ensaio.fim.is_set():
            if ani.event_source is not None:
                ani.event_source.stop()
            titulo.set_text(titulo.get_text() + "   [fim]")
        return lr, ly, lu, titulo, sat_txt

    def tecla(ev):
        if not ensaio.manual or ev.key is None:
            return
        if ev.key.isdigit():
            ensaio.r_manual = int(ev.key) / 10
        elif ev.key == "u":
            ensaio.r_manual = 1.0
        elif ev.key == "d":
            ensaio.d_manual = 0.0 if ensaio.d_manual else 2.0

    fig.canvas.mpl_connect("key_press_event", tecla)
    fig.canvas.mpl_connect("close_event", lambda _ev: ensaio.fim.set())   # fechar = parar
    ani = FuncAnimation(fig, atualizar, interval=100, blit=False, cache_frame_data=False)
    fig.tight_layout()
    plt.show()
    ensaio.fim.wait()
    atualizar(None)
    fig.savefig(arquivo_fig, dpi=150)
    ensaio.fim.set()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--porta", help="porta serial do Pico (padrão: detecção automática)")
    ap.add_argument("--cenario", default="completo", choices=["degrau", "completo", "manual"])
    ap.add_argument("--duracao", type=float, default=None, help="segundos (padrão: 6 ou 20)")
    ap.add_argument("--sem-grafico", action="store_true", help="não abre a janela de tempo real")
    ap.add_argument("--saida", help="CSV de saída (padrão: dados/hil_<cenario>.csv)")
    a = ap.parse_args(argv)

    duracao = a.duracao or (6.0 if a.cenario == "degrau" else 20.0)
    porta = a.porta or achar_porta()
    saida = Path(a.saida) if a.saida else RAIZ / "dados" / f"hil_{a.cenario}.csv"
    proj = RAIZ / "resultados" / "projeto.json"
    u_max = json.loads(proj.read_text())["u_max"] if proj.exists() else 100.0

    print(f"Porta {porta} | cenário {a.cenario} | {duracao:g} s | Ts = {TS} s")
    try:
        ensaio = EnsaioHIL(porta, a.cenario, duracao)
    except serial.SerialException as exc:
        raise SystemExit(
            f"Não foi possível abrir/configurar a porta {porta}. "
            "Feche os monitores seriais, desconecte e reconecte o cabo USB da Pico "
            "e confira a porta antes de tentar novamente.\n"
            f"Detalhe: {exc}"
        ) from None
    th = threading.Thread(target=ensaio.executar, daemon=True)
    th.start()
    try:
        if a.sem_grafico:
            while not ensaio.fim.wait(1.0):
                print(f"\r k = {ensaio.ultimo_k}", end="", flush=True)
            print()
        else:
            (RAIZ / "figuras").mkdir(exist_ok=True)
            monitor(ensaio, u_max, RAIZ / "figuras" / f"hil_tempo_real_{a.cenario}.png")
    except KeyboardInterrupt:
        print("\nEnsaio interrompido.")
    finally:
        ensaio.fim.set()
        try:
            th.join(timeout=2.0)
        finally:
            ensaio.ser.close()
    ensaio.salvar(saida)
    print(ensaio.resumo())
    print(f"Dados salvos em {saida}")
    if ensaio.erro:
        raise SystemExit(f"Erro: {ensaio.erro}")


if __name__ == "__main__":
    main()
