"""Equação a diferenças do controlador D(z) — espelho em Python do firmware.

Este módulo NÃO é usado para controlar a planta no ensaio HIL (o controlador
roda obrigatoriamente no RP2040). Ele serve apenas para:
  * gerar a resposta ideal de referência (Etapa 2);
  * verificar, nos testes, que o código C do firmware produz os mesmos u[k].

Forma direta I:
    u[k] = -a1 u[k-1] - a2 u[k-2] + b0 e[k] + b1 e[k-1] + b2 e[k-2]
com saturação |u| <= u_max. O valor JÁ SATURADO é guardado no histórico de u,
o que impede o acúmulo (windup) do polo integrador em z = 1.
"""
from dataclasses import dataclass, field


@dataclass
class ControladorDif:
    b0: float
    b1: float
    b2: float
    a1: float
    a2: float
    u_max: float = float("inf")
    e1: float = 0.0
    e2: float = 0.0
    u1: float = 0.0
    u2: float = 0.0
    _e: float = field(default=0.0, repr=False)

    def calcular(self, e: float) -> float:
        """Passo (3): calcula u[k] a partir de e[k] e dos estados passados."""
        self._e = e
        u = (-self.a1 * self.u1 - self.a2 * self.u2
             + self.b0 * e + self.b1 * self.e1 + self.b2 * self.e2)
        if u > self.u_max:
            u = self.u_max
        elif u < -self.u_max:
            u = -self.u_max
        return u

    def atualizar(self, u: float) -> None:
        """Passo (5): desloca os estados depois de o atuador ter recebido u[k]."""
        self.e2, self.e1 = self.e1, self._e
        self.u2, self.u1 = self.u1, u

    def passo(self, e: float) -> float:
        u = self.calcular(e)
        self.atualizar(u)
        return u

    def reset(self) -> None:
        self.e1 = self.e2 = self.u1 = self.u2 = self._e = 0.0
