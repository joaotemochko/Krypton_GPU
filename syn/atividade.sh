#!/bin/bash
# Mede a atividade de chaveamento num quadro do jogo de teste: janelas espalhadas pelo quadro,
# simuladas em paralelo. Uso: syn/atividade.sh saida.json [largura altura ciclos_do_quadro]
set -e
R=$(cd "$(dirname "$0")/.." && pwd); OUT=$(realpath -m "$1"); W=${2:-320}; H=${3:-180}; CIC=${4:-150000}
N=${JANELAS:-12}; LEN=${CICLOS_JANELA:-600}; B=$R/build/gpu_saif; T=$(mktemp -d); trap 'rm -r "$T"' EXIT
make -C "$R/tb/gpu" kernels all OUT="$B" \
    EXTRA_VFLAGS='--trace-saif --trace-max-array 128 --trace-max-width 4096 -CFLAGS -DKR_SAIF' > "$T/build.log" 2>&1 || { tail -20 "$T/build.log"; exit 1; }
for i in $(seq 0 $((N - 1))); do
    a=$((3000 + i * (CIC - 3000) / N))
    KR_SAIF_WIN=$a,$((a + LEN)) KR_SAIF_FILE=$T/w$i.saif KR_MAX_CYCLES=$((a + LEN + 10)) \
        "$B/Vkrypton_gpu" game "$R/build/gpu_kernels" "$T/g$i" "$W" "$H" 1 > "$T/l$i" 2>&1 &
done
wait
python3 "$R/syn/saif.py" "$OUT" "$T"/w*.saif
