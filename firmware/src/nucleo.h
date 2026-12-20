/* Núcleo da aplicação HIL, independente de hardware.
 *
 * Protocolo serial (ASCII, uma mensagem por linha terminada em '\n'):
 *
 *   PC -> MCU
 *     S             inicia o ensaio (zera estados, k = 0, y = 0)
 *     P             para o ensaio (envia u = 0)
 *     R <r>         nova referência, válida a partir da próxima amostra
 *     Y <k> <y>     medida y[k] da planta no instante k*Ts
 *
 *   MCU -> PC
 *     U <k> <u>                         atuação u[k] (enviada logo após o cálculo)
 *     T <k> <r> <y> <u> <texec> <atr> <ovr>
 *                                       telemetria (enviada depois de atuar e
 *                                       atualizar os estados); texec em us,
 *                                       atr = amostras sem y novo,
 *                                       ovr = estouros do período Ts
 *     I <texto>                         informação / eco de comando
 *
 * A temporização é feita pelo MCU (timer a cada Ts); o PC apenas reage:
 * ao receber "U k u" integra a planta por Ts e responde "Y k+1 y".
 */
#ifndef NUCLEO_H
#define NUCLEO_H

#include <stdint.h>

typedef struct {
    void (*escrever)(const char *linha);  /* envia texto pela serial */
    void (*atuar)(double u);              /* atuador físico opcional (PWM) */
    uint32_t (*agora_us)(void);           /* relógio em microssegundos */
} plataforma_t;

void nucleo_init(const plataforma_t *p);
void nucleo_receber_byte(char ch);  /* alimentar com cada byte recebido */
void nucleo_amostra(void);          /* chamar uma vez a cada Ts (após o timer) */
void nucleo_overrun(void);          /* timer disparou com amostra pendente */
int  nucleo_rodando(void);

#endif
