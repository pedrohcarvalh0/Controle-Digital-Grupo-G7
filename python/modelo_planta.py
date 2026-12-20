"""Modelo da planta do Grupo G7 e parâmetros comuns do projeto.

Planta contínua:  Gp(s) = 1 / ((s + 1)(s + 10)) = 1 / (s^2 + 11 s + 10)
Período de amostragem: Ts = 0,02 s
"""
import numpy as np

TS = 0.02                      # período de amostragem [s]
NUM_S = [1.0]                  # numerador de Gp(s)
DEN_S = [1.0, 11.0, 10.0]      # denominador de Gp(s) = (s+1)(s+10)
POLOS_S = (-1.0, -10.0)

# Espaço de estados na forma canônica controlável:  y'' + 11 y' + 10 y = u
#   x1 = y, x2 = y'
A = np.array([[0.0, 1.0], [-10.0, -11.0]])
B = np.array([0.0, 1.0])
C = np.array([1.0, 0.0])


class PlantaContinua:
    """Simula a planta contínua com entrada mantida constante (ZOH) em cada Ts.

    A integração é feita por Runge-Kutta de 4ª ordem com `n_sub` subpassos por
    período de amostragem, ou seja, a planta é tratada como sistema contínuo
    (não se usa o modelo discreto Gp(z) para gerar a saída do ensaio HIL).
    """

    def __init__(self, n_sub: int = 20, x0=None):
        self.n_sub = n_sub
        self.x = np.zeros(2) if x0 is None else np.asarray(x0, float).copy()

    def _f(self, x, u):
        return A @ x + B * u

    def saida(self) -> float:
        return float(C @ self.x)

    def passo(self, u: float, dt: float = TS) -> float:
        """Aplica u constante durante dt e devolve y no final do intervalo."""
        h = dt / self.n_sub
        x = self.x
        for _ in range(self.n_sub):
            k1 = self._f(x, u)
            k2 = self._f(x + 0.5 * h * k1, u)
            k3 = self._f(x + 0.5 * h * k2, u)
            k4 = self._f(x + h * k3, u)
            x = x + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
        self.x = x
        return self.saida()

    def reset(self):
        self.x = np.zeros(2)
