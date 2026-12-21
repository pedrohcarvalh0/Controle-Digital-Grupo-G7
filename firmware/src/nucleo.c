#include "nucleo.h"
#include "controlador.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAM_LINHA 64

static const plataforma_t *plat;
static controlador_t ctrl;

static volatile int rodando;
static uint32_t k;            /* índice da amostra atual */
static double r_ref;          /* referência em uso */
static double r_nova;         /* referência recebida, aplicada na próxima amostra */
static double y_med;          /* última medida recebida */
static uint32_t y_idx;        /* índice k da última medida recebida */
static uint32_t atrasos;      /* amostras em que y[k] não chegou a tempo */
static uint32_t overruns;     /* estouros de Ts */

static char linha[TAM_LINHA];
static unsigned n_linha;

static void enviar(const char *fmt_linha)
{
    plat->escrever(fmt_linha);
}

static void iniciar(void)
{
    ctrl_reset(&ctrl);
    k = 0;
    y_med = 0.0;
    y_idx = 0;
    atrasos = 0;
    overruns = 0;
    r_ref = r_nova;
    rodando = 1;
    enviar("I inicio\n");
}

static void parar(void)
{
    rodando = 0;
    if (plat->atuar)
        plat->atuar(0.0);
    enviar("I parado\n");
}

static void processar_linha(char *s)
{
    char *fim;
    switch (s[0]) {
    case 'S':
        iniciar();
        break;
    case 'P':
        parar();
        break;
    case 'R': {
        double r = strtod(s + 1, &fim);
        if (fim != s + 1)
            r_nova = r;
        break;
    }
    case 'Y': {
        unsigned long idx = strtoul(s + 1, &fim, 10);
        char *p = fim;
        double y = strtod(p, &fim);
        if (fim != p) {
            y_med = y;
            y_idx = (uint32_t)idx;
        }
        break;
    }
    default:
        break;   /* linha desconhecida é ignorada */
    }
}

void nucleo_init(const plataforma_t *p)
{
    plat = p;
    ctrl_init(&ctrl);
    rodando = 0;
    r_nova = r_ref = 0.0;
    n_linha = 0;
}

void nucleo_receber_byte(char ch)
{
    if (ch == '\r')
        return;
    if (ch == '\n') {
        linha[n_linha] = '\0';
        if (n_linha > 0)
            processar_linha(linha);
        n_linha = 0;
        return;
    }
    if (n_linha < TAM_LINHA - 1)
        linha[n_linha++] = ch;
    else
        n_linha = 0;     /* linha longa demais: descarta */
}

int nucleo_rodando(void)
{
    return rodando;
}

void nucleo_overrun(void)
{
    overruns++;
}

/* Sequência obrigatória, executada a cada interrupção do timer:
 * (1) timer já disparou  (2) lê o "sensor"  (3) calcula u[k]
 * (4) envia u[k] ao atuador  (5) atualiza estados e envia telemetria. */
void nucleo_amostra(void)
{
    char buf[128];
    if (!rodando)
        return;
    uint32_t t0 = plat->agora_us();

    /* (2) leitura do sensor: y[k] recebido da planta virtual */
    r_ref = r_nova;

    double y = y_med;
    
    if (y_idx != k)
        atrasos++;     /* y[k] não chegou: usa a última medida disponível */

    /* (3) cálculo da lei de controle */
    double u = ctrl_calcular(&ctrl, r_ref - y);

    /* (4) atuação imediata */
    snprintf(buf, sizeof buf, "U %lu %.9g\n", (unsigned long)k, u);
    enviar(buf);
    if (plat->atuar)
        plat->atuar(u);

    /* (5) somente após atuar: atualiza estados e envia telemetria */
    ctrl_atualizar(&ctrl, u);
    uint32_t texec = plat->agora_us() - t0;
    snprintf(buf, sizeof buf, "T %lu %.9g %.9g %.9g %lu %lu %lu\n",
             (unsigned long)k, r_ref, y, u, (unsigned long)texec,
             (unsigned long)atrasos, (unsigned long)overruns);
    enviar(buf);
    k++;
}
