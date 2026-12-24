#!/usr/bin/env bash
# Levanta en tmux: compilación continua, servidor del PDF y sincronización con Overleaf.
# Uso: tools/start_reporte.sh [archivo.env]     (reconectar: tmux attach -t <SESSION>)
set -euo pipefail

TOOLS="$(cd "$(dirname "$0")" && pwd)"
ENVF="${1:-$TOOLS/overleaf.env}"
[[ -f "$ENVF" ]] && set -a && source "$ENVF" && set +a

REPORTE="${REPORTE_DIR:-$TOOLS/../documentacion/docs/Reporte_Cientifica}"
MAIN="${MAIN_TEX:-Reporte_Cientifica.tex}"
SESSION="${SESSION:-reporte}"
export REPORTE_DIR="$REPORTE" REPORTE_PDF="${MAIN%.tex}.pdf"

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "Ya existe la sesión '$SESSION'. Conéctate con: tmux attach -t $SESSION"
  exit 0
fi

# tmux hereda el entorno de su servidor, no el de este shell: se pasa todo explícito a cada ventana
ENV="env REPORTE_DIR='$REPORTE' REPORTE_PDF='$REPORTE_PDF' PDF_PORT='${PDF_PORT:-8000}' OVERLEAF_GIT_URL='${OVERLEAF_GIT_URL:-}' OVERLEAF_MIRROR='${OVERLEAF_MIRROR:-$HOME/.cache/overleaf_mirror}' OVERLEAF_POLL='${OVERLEAF_POLL:-30}' OVERLEAF_DEBOUNCE='${OVERLEAF_DEBOUNCE:-10}'"

tmux new-session -d -s "$SESSION" -n latexmk "cd '$REPORTE' && latexmk ${LATEX_FLAG:--pdf} -pvc -interaction=nonstopmode -view=none '$MAIN'; read"
tmux new-window -t "$SESSION" -n pdf "$ENV python3 '$TOOLS/pdf_server.py'; read"
tmux new-window -t "$SESSION" -n sync "$ENV python3 '$TOOLS/overleaf_autosync.py'; read"
echo "Sesión '$SESSION' lista (ventanas: latexmk, pdf, sync). Conéctate con: tmux attach -t $SESSION"
