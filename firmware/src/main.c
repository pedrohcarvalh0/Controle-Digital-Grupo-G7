/* Firmware do controlador digital — Grupo G7 — Raspberry Pi Pico (RP2040).
 *
 * Planta (simulada no PC, HIL via USB-CDC): Gp(s) = 1/((s+1)(s+10)), Ts = 20 ms.
 *
 * Temporização determinística: um timer de hardware (repeating_timer, período
 * negativo = medido entre disparos) gera a interrupção a cada Ts. A ISR apenas
 * sinaliza a amostra; o laço principal, que não faz nada além de ler a serial,
 * executa imediatamente a sequência ler -> calcular -> atuar -> atualizar ->
 * telemetria (nucleo_amostra). Se o timer disparar com uma amostra ainda
 * pendente, o estouro é contado e informado na telemetria.
 *
 * Atuador físico de demonstração: PWM no GP15 e no LED da placa (GP25),
 * com ciclo de trabalho proporcional a |u|/UMAX.
 */
#include <stdio.h>

#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"

#include "coeficientes.h"
#include "nucleo.h"

#define PINO_PWM     15
#ifdef PICO_DEFAULT_LED_PIN               /* GP25 no Pico; ausente no Pico W */
#define PINO_LED     PICO_DEFAULT_LED_PIN
#endif
#define PWM_TOPO     9999u                   /* 125 MHz / 10000 = 12,5 kHz */

static volatile bool amostra_pendente = false;

static bool cb_timer(repeating_timer_t *rt)
{
    (void)rt;
    if (amostra_pendente)
        nucleo_overrun();
    amostra_pendente = true;
    return true;
}

static void escrever(const char *s)
{
    fputs(s, stdout);
    stdio_flush();
}

static void configurar_pwm(uint pino)
{
    gpio_set_function(pino, GPIO_FUNC_PWM);
    uint fatia = pwm_gpio_to_slice_num(pino);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, PWM_TOPO);
    pwm_init(fatia, &cfg, true);
    pwm_set_gpio_level(pino, 0);
}

static void atuar(double u)
{
    double d = u < 0 ? -u : u;
    d /= CTRL_UMAX;
    if (d > 1.0)
        d = 1.0;
    uint16_t nivel = (uint16_t)(d * PWM_TOPO);
    pwm_set_gpio_level(PINO_PWM, nivel);
#ifdef PINO_LED
    pwm_set_gpio_level(PINO_LED, nivel);
#endif
}

static uint32_t agora_us(void)
{
    return time_us_32();
}

static const plataforma_t plataforma = {
    .escrever = escrever,
    .atuar = atuar,
    .agora_us = agora_us,
};

int main(void)
{
    stdio_init_all();
    configurar_pwm(PINO_PWM);
#ifdef PINO_LED
    configurar_pwm(PINO_LED);
#endif
    nucleo_init(&plataforma);

    repeating_timer_t timer;
    /* período negativo: intervalo entre INÍCIOS de disparos -> sem deriva */
    add_repeating_timer_us(-(int64_t)TS_US, cb_timer, NULL, &timer);

    uint32_t ultimo_aviso = 0;
    while (true) {
        /* serial: consome todos os bytes disponíveis sem bloquear */
        int ch;
        while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT)
            nucleo_receber_byte((char)ch);

        if (amostra_pendente) {
            amostra_pendente = false;
            nucleo_amostra();
        }

        /* anúncio periódico enquanto ocioso (ajuda a achar a porta) */
        if (!nucleo_rodando() && time_us_32() - ultimo_aviso > 1000000u) {
            ultimo_aviso = time_us_32();
            escrever("I G7 RP2040 pronto Ts=20ms\n");
        }
    }
}
