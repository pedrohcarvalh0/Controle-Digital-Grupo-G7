/* Driver de teste: lê e[k] (um por linha) da entrada padrão e imprime u[k]
 * calculado pelo MESMO controlador.c do firmware. argv[1] opcional = u_max. */
#include <stdio.h>
#include <stdlib.h>
#include "controlador.h"

int main(int argc, char **argv)
{
    controlador_t c;
    ctrl_init(&c);
    if (argc > 1)
        c.u_max = atof(argv[1]);
    double e;
    while (scanf("%lf", &e) == 1) {
        double u = ctrl_calcular(&c, e);
        ctrl_atualizar(&c, u);
        printf("%.17g\n", u);
    }
    return 0;
}
