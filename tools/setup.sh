#!/usr/bin/env bash
# Configura y arranca la sincronización Overleaf <-> carpeta local para UN proyecto LaTeX.
# Uso: tools/setup.sh [archivo.env]     (por defecto tools/overleaf.env; usa otro .env por cada proyecto)
set -euo pipefail

TOOLS="$(cd "$(dirname "$0")" && pwd)"
ENVF="${1:-$TOOLS/overleaf.env}"

# 1) Datos del proyecto (solo si el .env no existe)
if [[ ! -f "$ENVF" ]]; then
  read -rp "ID del proyecto de Overleaf (o la URL git.overleaf.com/...): " ID
  ID="${ID##*/}"
  read -rp "Carpeta local del proyecto (ruta absoluta): " DIR
  read -rp "Archivo principal [main.tex]: " MAIN; MAIN="${MAIN:-main.tex}"
  read -rp "Nombre de la sesión tmux [${ID:0:6}]: " SES; SES="${SES:-${ID:0:6}}"
  read -rp "Puerto del servidor del PDF [8000]: " PORT; PORT="${PORT:-8000}"
  cat > "$ENVF" <<EOF
OVERLEAF_GIT_URL=https://git.overleaf.com/$ID
REPORTE_DIR=$DIR
MAIN_TEX=$MAIN
SESSION=$SES
PDF_PORT=$PORT
OVERLEAF_MIRROR=$HOME/.cache/overleaf_mirrors/$ID
EOF
fi
set -a; source "$ENVF"; set +a

# 2) Token (uno por cuenta; se guarda solo en ~/.git-credentials, permisos 600)
if ! grep -q "git.overleaf.com" "$HOME/.git-credentials" 2>/dev/null; then
  read -rsp "Token de Overleaf (Account Settings > Git Integration; no se muestra): " TOKEN; echo
  git config --global credential.helper store
  umask 077
  printf 'https://git:%s@git.overleaf.com\n' "$TOKEN" >> "$HOME/.git-credentials"
  chmod 600 "$HOME/.git-credentials"
fi

# 3) Comprobar acceso antes de sincronizar nada
git ls-remote "$OVERLEAF_GIT_URL" >/dev/null || { echo "No se pudo acceder a Overleaf: revisa ID y token."; exit 1; }

# 4) Primera sincronización interactiva (pregunta quién gana) y luego todo en tmux
python3 "$TOOLS/overleaf_autosync.py" --once
"$TOOLS/start_reporte.sh" "$ENVF"

command -v tailscale >/dev/null || echo "Para verlo desde otros dispositivos: curl -fsSL https://tailscale.com/install.sh | sh && sudo tailscale up"
echo "Listo. PDF en http://localhost:${PDF_PORT:-8000}/"
