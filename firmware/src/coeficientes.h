/* ARQUIVO GERADO por python/projeto_controlador.py — não editar à mão. */
#ifndef COEFICIENTES_H
#define COEFICIENTES_H

/* Grupo G7 — Gp(s) = 1/((s+1)(s+10)), Ts = 0.02 s
 * D(z) = K (z - 0.9801986733)(z - 0.8187307531) / ((z - 1)(z - 0.8371892844))
 * K = 37.7087695624
 * u[k] = -A1 u[k-1] - A2 u[k-2] + B0 e[k] + B1 e[k-1] + B2 e[k-2]
 */
#define TS_US   20000u
#define CTRL_B0 (3.770876956239923e+01)
#define CTRL_B1 (-6.783541519856107e+01)
#define CTRL_B2 (3.026199642186072e+01)
#define CTRL_A1 (-1.837189284428322e+00)
#define CTRL_A2 (8.371892844283220e-01)
#define CTRL_UMAX (100.000000)

#endif
