"""Extração automática de métricas de desempenho de uma resposta ao degrau."""
import numpy as np


def metricas_degrau(t, y, r_final, y0=0.0, t0=None, faixa=0.02):
    """Calcula as métricas de um degrau de y0 -> r_final aplicado em t0.

    Retorna dicionário com:
      sobressinal_pct  (relativo à amplitude do degrau, em torno do valor final medido)
      t_pico           (tempo de pico, relativo a t0)
      t_subida         (10% a 90% da amplitude, relativo)
      t_acom           (critério de ±faixa da amplitude, relativo)
      y_final          (média dos últimos 5% das amostras)
      erro_regime      (r_final - y_final)
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    if t0 is None:
        t0 = t[0]
    m = t >= t0 - 1e-12
    t = t[m] - t0
    y = y[m]

    n_fim = max(3, len(y) // 20)
    y_final = float(np.mean(y[-n_fim:]))
    amp = y_final - y0
    if abs(amp) < 1e-12:
        raise ValueError("amplitude do degrau nula")
    s = np.sign(amp)
    yn = (y - y0) / amp            # resposta normalizada: 0 -> 1

    i_pico = int(np.argmax(s * (y - y0)))
    sobressinal = max(0.0, (yn[i_pico] - 1.0) * 100.0)

    def primeiro_cruzamento(nivel):
        idx = np.nonzero(yn >= nivel)[0]
        if len(idx) == 0:
            return np.nan
        i = idx[0]
        if i == 0:
            return t[0]
        # interpolação linear entre amostras
        return t[i - 1] + (nivel - yn[i - 1]) * (t[i] - t[i - 1]) / (yn[i] - yn[i - 1])

    t_subida = primeiro_cruzamento(0.9) - primeiro_cruzamento(0.1)

    fora = np.nonzero(np.abs(yn - 1.0) > faixa)[0]
    if len(fora) == 0:
        t_acom = 0.0
    elif fora[-1] == len(yn) - 1:
        t_acom = np.nan            # não acomodou dentro da janela
    else:
        t_acom = float(t[fora[-1] + 1])

    return {
        "sobressinal_pct": float(sobressinal),
        "t_pico": float(t[i_pico]),
        "t_subida": float(t_subida),
        "t_acom": t_acom,
        "y_final": y_final,
        "erro_regime": float(r_final - y_final),
    }


def formatar(m, titulo=""):
    linhas = [titulo] if titulo else []
    linhas += [
        f"  Sobressinal        : {m['sobressinal_pct']:.2f} %",
        f"  Tempo de pico      : {m['t_pico']:.3f} s",
        f"  Tempo de subida    : {m['t_subida']:.3f} s (10%-90%)",
        f"  Tempo de acomodação: {m['t_acom']:.3f} s (±2%)",
        f"  Valor final        : {m['y_final']:.5f}",
        f"  Erro em regime     : {m['erro_regime']:.2e}",
    ]
    return "\n".join(linhas)
