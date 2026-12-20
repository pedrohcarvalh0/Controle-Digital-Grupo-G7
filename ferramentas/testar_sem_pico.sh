#!/usr/bin/env bash
# SOMENTE PARA TESTES: roda o núcleo do firmware compilado para o PC num
# pseudo-terminal e conecta planta_hil.py a ele. Não substitui o ensaio no Pico.
# Uso: ferramentas/testar_sem_pico.sh [argumentos extras do planta_hil.py]
#   ex.: ferramentas/testar_sem_pico.sh --cenario degrau --sem-grafico
set -euo pipefail
RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
EMU="$RAIZ/firmware/build_host/emulador"
mkdir -p "$RAIZ/firmware/build_host"
gcc -O2 -I"$RAIZ/firmware/src" "$RAIZ/firmware/host/emulador_host.c" \
    "$RAIZ/firmware/src/nucleo.c" "$RAIZ/firmware/src/controlador.c" -o "$EMU"

SAIDA="$(mktemp)"
"$EMU" > "$SAIDA" &
PID=$!
trap 'kill $PID 2>/dev/null; rm -f "$SAIDA"' EXIT

PORTA=""
for _ in $(seq 50); do                      # espera até 5 s pela linha "PTY ..."
    PORTA="$(awk '/^PTY/{print $2; exit}' "$SAIDA")"
    [ -n "$PORTA" ] && break
    sleep 0.1
done
[ -n "$PORTA" ] || { echo "emulador não informou a porta" >&2; exit 1; }
echo "Emulador (núcleo do firmware) em $PORTA"

"$RAIZ/.venv/bin/python" "$RAIZ/python/planta_hil.py" --porta "$PORTA" \
    --saida "$RAIZ/dados/emulador.csv" "$@"
