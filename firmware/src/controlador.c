#include "controlador.h"
#include "coeficientes.h"

void ctrl_reset(controlador_t *c)
{
    c->e1 = c->e2 = c->u1 = c->u2 = c->e_atual = 0.0;
}

void ctrl_init(controlador_t *c)
{
    c->b0 = CTRL_B0;
    c->b1 = CTRL_B1;
    c->b2 = CTRL_B2;
    c->a1 = CTRL_A1;
    c->a2 = CTRL_A2;
    c->u_max = CTRL_UMAX;
    ctrl_reset(c);
}

double ctrl_calcular(controlador_t *c, double e)
{
    double u = -c->a1 * c->u1 - c->a2 * c->u2
               + c->b0 * e + c->b1 * c->e1 + c->b2 * c->e2;
    if (u > c->u_max)
        u = c->u_max;
    else if (u < -c->u_max)
        u = -c->u_max;
    c->e_atual = e;
    return u;
}

void ctrl_atualizar(controlador_t *c, double u)
{
    c->e2 = c->e1;
    c->e1 = c->e_atual;
    c->u2 = c->u1;
    c->u1 = u;
}
