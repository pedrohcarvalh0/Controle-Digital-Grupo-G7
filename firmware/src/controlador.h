/* Controlador discreto D(z) do Grupo G7 — equação a diferenças (forma direta I).
 *
 *   u[k] = -A1 u[k-1] - A2 u[k-2] + B0 e[k] + B1 e[k-1] + B2 e[k-2]
 *
 * O cálculo é dividido em duas funções para respeitar a ordem exigida:
 *   ctrl_calcular()  -> passo (3): calcula u[k] (já saturado);
 *   ctrl_atualizar() -> passo (5): desloca os estados SÓ DEPOIS de atuar.
 * O histórico de u guarda o valor saturado (anti-windup do integrador z = 1).
 */
#ifndef CONTROLADOR_H
#define CONTROLADOR_H

typedef struct {
    double b0, b1, b2, a1, a2, u_max;
    double e1, e2, u1, u2;   /* estados e[k-1], e[k-2], u[k-1], u[k-2] */
    double e_atual;          /* e[k] guardado entre calcular e atualizar */
} controlador_t;

void   ctrl_init(controlador_t *c);   /* coeficientes de coeficientes.h */
void   ctrl_reset(controlador_t *c);
double ctrl_calcular(controlador_t *c, double e);
void   ctrl_atualizar(controlador_t *c, double u);

#endif
