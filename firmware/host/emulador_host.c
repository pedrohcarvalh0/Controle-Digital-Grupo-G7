/* SOMENTE PARA TESTES no PC (não é entregável do controle).
 *
 * Compila o MESMO núcleo do firmware (nucleo.c + controlador.c) para Linux e o
 * expõe num pseudo-terminal (/dev/pts/N), com um temporizador absoluto de Ts.
 * Permite testar planta_hil.py de ponta a ponta sem o Pico conectado.
 *
 *   gcc -O2 -Isrc host/emulador_host.c src/nucleo.c src/controlador.c -o emulador
 *   ./emulador            -> imprime "PTY /dev/pts/N" e roda até ser encerrado
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "coeficientes.h"
#include "nucleo.h"

static int mestre = -1;

static void escrever(const char *s)
{
    size_t n = strlen(s);
    while (n > 0) {
        ssize_t w = write(mestre, s, n);
        if (w < 0) {
            if (errno == EAGAIN || errno == EINTR)
                continue;
            return;
        }
        s += w;
        n -= (size_t)w;
    }
}

static uint32_t agora_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000000ull + ts.tv_nsec / 1000);
}

static const plataforma_t plataforma = {.escrever = escrever, .atuar = NULL, .agora_us = agora_us};

static long long ns(const struct timespec *t)
{
    return t->tv_sec * 1000000000ll + t->tv_nsec;
}

int main(void)
{
    mestre = posix_openpt(O_RDWR | O_NOCTTY);
    if (mestre < 0 || grantpt(mestre) || unlockpt(mestre)) {
        perror("pty");
        return 1;
    }
    /* modo bruto no lado escravo (sem eco, sem tradução de fim de linha) */
    int escravo = open(ptsname(mestre), O_RDWR | O_NOCTTY);
    struct termios tio;
    tcgetattr(escravo, &tio);
    cfmakeraw(&tio);
    tcsetattr(escravo, TCSANOW, &tio);

    printf("PTY %s\n", ptsname(mestre));
    fflush(stdout);

    nucleo_init(&plataforma);
    struct timespec prox;
    clock_gettime(CLOCK_MONOTONIC, &prox);
    const long long periodo = (long long)TS_US * 1000ll;

    for (;;) {
        long long alvo = ns(&prox) + periodo;
        prox.tv_sec = alvo / 1000000000ll;
        prox.tv_nsec = alvo % 1000000000ll;
        /* entre amostras: atende a serial até o próximo instante */
        for (;;) {
            struct timespec agora;
            clock_gettime(CLOCK_MONOTONIC, &agora);
            long long resta = alvo - ns(&agora);
            if (resta <= 0)
                break;
            struct pollfd pfd = {.fd = mestre, .events = POLLIN};
            int t_ms = (int)(resta / 1000000ll);
            if (poll(&pfd, 1, t_ms) > 0 && (pfd.revents & POLLIN)) {
                char b[256];
                ssize_t n = read(mestre, b, sizeof b);
                for (ssize_t i = 0; i < n; i++)
                    nucleo_receber_byte(b[i]);
            } else if (t_ms == 0) {
                clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &prox, NULL);
            }
        }
        nucleo_amostra();
    }
    (void)escravo;
}
