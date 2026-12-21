# Controle Digital · Grupo G7

Trabalho final de Sistemas de Controle II da UNIVASF. **Pedro Henrique, Gustavo Souza e Rafael Hernanni.**

Na Modalidade B, o Raspberry Pi Pico (RP2040) executa o controlador a cada **20 ms**. O computador integra a planta contínua em Python por Runge–Kutta de quarta ordem (RK4) e monitora o ensaio. Os dois trocam a atuação $u[k]$ e a saída $y[k]$ por USB serial, fechando a malha HIL (*hardware-in-the-loop*).

## Vídeo de Demonstração

[Assista ao vídeo do projeto no Google Drive](https://drive.google.com/file/d/1Czn4aKb9IwAIiB9ePbGFOMCuaKTmiD45/view?usp=sharing).

**Observação:** O vídeo ficou um pouco pesado e não foi possível anexá-lo diretamente ao repositório. Por isso, ele está disponível no Google Drive pelo link acima.

## Projeto e resposta simulada

A planta do G7 é $G_p(s)=1/[(s+1)(s+10)]$. O projeto usa discretização por retentor de ordem zero (ZOH) e aloca o par de polos desejado com amortecimento $\zeta=0{,}7$.

| Métrica do degrau unitário | Requisito | Simulação com $G_p(z)$ |
| --- | --- | --- |
| Sobressinal | < 10% | 4,60% |
| Tempo de acomodação (±2%) | ≈ 1 s | 1,00 s |
| Erro em regime permanente | Nulo | ≈ 0 |
| Tempo de subida (10–90%) | — | 0,351 s |

O controlador é $D(z)=37{,}7088(z-0{,}98020)(z-0{,}81873)/[(z-1)(z-0{,}83719)]$. Com $e[k]=r[k]-y[k]$, a equação a diferenças é

$$
\begin{aligned}
u[k] ={}& 1{,}837189\,u[k-1] - 0{,}837189\,u[k-2] \\
       &+ 37{,}708770\,e[k] - 67{,}835415\,e[k-1] + 30{,}261996\,e[k-2].
\end{aligned}
$$

![Resposta simulada da saída e do sinal de controle ao degrau unitário](figuras/degrau_simulado.png)

## Reproduzir a simulação

Execute os comandos na raiz do repositório. A versão de Python usada na verificação local foi a 3.13.

**Linux**

```bash
python3 -m venv .venv
source .venv/bin/activate
```

**Windows (PowerShell)**

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\Activate.ps1
```

Com o ambiente ativo, instale as dependências e rode o projeto.

```sh
python -m pip install "control==0.10.2" numpy scipy matplotlib pyserial pytest
python python/projeto_controlador.py
```

O script atualiza as figuras de análise em `figuras/`, as métricas em `resultados/projeto.json` e os coeficientes em `firmware/src/coeficientes.h`.

## Compilar e gravar o firmware

Tenha Git, CMake, Ninja e a toolchain ARM GNU (`arm-none-eabi-gcc`, com Newlib) disponíveis. Se o `picotool` precisar ser compilado, tenha também um compilador C/C++ para o computador. O exemplo usa o Pico SDK 2.1.1, a versão usada na verificação local.

```sh
cmake -S firmware -B firmware/build -G Ninja -DPICO_SDK_FETCH_FROM_GIT=ON -DPICO_SDK_FETCH_FROM_GIT_TAG=2.1.1
cmake --build firmware/build --parallel
```

Se o SDK 2.1.1 já estiver instalado, passe `-DPICO_SDK_PATH` com o caminho da pasta do SDK no lugar das opções de download.

1. Conecte o Pico por USB enquanto mantém **BOOTSEL** pressionado.
2. Copie `firmware/build/g7_controle.uf2` para a unidade `RPI-RP2`.
3. Após reiniciar, o Pico anuncia `I G7 RP2040 pronto Ts=20ms` pela porta USB serial.

## Rodar o ensaio no Pico

```sh
python python/planta_hil.py --cenario completo
python python/comparar_hil.py dados/hil_completo.csv
```

O primeiro comando tenta detectar a porta automaticamente e abre o gráfico de referência, saída e atuação em tempo real. Para indicar a porta, use `--porta COM3` no Windows ou `--porta /dev/ttyACM0` no Linux, ajustando o nome conforme seu sistema. Feche outros monitores seriais antes de rodar o ensaio. Se a porta estiver sem permissão no Linux, verifique o grupo `dialout`.

| Cenário | Comportamento |
| --- | --- |
| `completo` | 20 s, referência de 1 para 0,5 em 5 s e de volta a 1 em 10 s, com perturbação de +5 entre 13 e 17 s. |
| `degrau` | 6 s com degrau unitário. |
| `manual` | Com a janela em foco, `0` a `9` ajustam a referência de 0 a 0,9, `u` aplica 1 e `d` alterna a perturbação de +2. Use `--duracao` para ajustar o tempo. |

O ensaio grava `dados/hil_<cenario>.csv`. Use `--saida` para guardar uma nova captura sem sobrescrever a anterior. O script de comparação também aceita o CSV incluído no repositório. Para `hil_completo.csv`, ele gera `figuras/comparacao_hil_completo.png` e `resultados/comparacao_hil_completo.json`.

## Testes e resultados do emulador

No Linux, rode a suíte completa com `gcc` disponível.

```sh
python -m pytest -q tests
```

No Windows nativo, execute os testes compatíveis. Os testes em C também precisam de `gcc` no `PATH`.

```powershell
python -m pytest -q tests -k "not hil_ponta_a_ponta_com_emulador"
```

Para reproduzir o cenário completo no emulador, use Linux ou WSL com o ambiente `.venv` criado nesse sistema. O emulador executa o núcleo C do firmware em um pseudoterminal para verificar a comunicação e a resposta do software. A demonstração da entrega usa o controlador no Pico.

```bash
bash ferramentas/testar_sem_pico.sh --cenario completo --sem-grafico
python python/comparar_hil.py dados/emulador.csv
```

Versione `dados/emulador.csv`, `figuras/comparacao_emulador.png` e `resultados/comparacao_emulador.json` para registrar o teste. Na comparação desse CSV, os rótulos HIL se referem ao ensaio emulado no PC. A opção `--sem-grafico` evita que o emulador sobrescreva a figura do monitoramento do Pico.

## Onde encontrar os arquivos

| Caminho | Conteúdo |
| --- | --- |
| [`python/`](python/) | Projeto do controlador, modelo da planta, monitor serial e comparação com a referência ideal. |
| [`firmware/`](firmware/) | Código C para o RP2040 e emulador para testes. |
| [`tests/`](tests/) e [`ferramentas/`](ferramentas/) | Testes do projeto e do firmware, incluindo o ensaio ponta a ponta com o emulador. |
| [`dados/`](dados/), [`figuras/`](figuras/) e [`resultados/`](resultados/) | Capturas, gráficos e métricas para conferir os resultados. |

O relatório técnico em PDF será preparado separadamente e anexado à entrega junto com o link deste repositório.
"# Controle-Digital-Grupo-G7" 
