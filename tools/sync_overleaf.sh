#!/usr/bin/env bash
# Sincroniza documentacion/docs/Reporte_Cientifica con el proyecto de Overleaf (git subtree).
# Uso: tools/sync_overleaf.sh [pull|push|both]   (por defecto: both)
set -euo pipefail

PREFIX="documentacion/docs/Reporte_Cientifica"
REMOTE="overleaf"
BRANCH="master"
MODE="${1:-both}"

cd "$(git rev-parse --show-toplevel)"

if ! git remote get-url "$REMOTE" >/dev/null 2>&1; then
  echo "Falta el remote '$REMOTE'. Agrégalo con:"
  echo "  git remote add $REMOTE https://git.overleaf.com/<ID_DEL_PROYECTO>"
  exit 1
fi

# subtree pull/push exigen árbol limpio: commitear cambios locales del reporte primero
if [[ -n "$(git status --porcelain -- "$PREFIX")" ]]; then
  git add -A -- "$PREFIX"
  git commit -m "docs: cambios locales del reporte antes de sincronizar con Overleaf"
fi

if [[ "$MODE" == "pull" || "$MODE" == "both" ]]; then
  git subtree pull --prefix="$PREFIX" "$REMOTE" "$BRANCH" -m "docs: trae cambios de Overleaf"
fi
if [[ "$MODE" == "push" || "$MODE" == "both" ]]; then
  git subtree push --prefix="$PREFIX" "$REMOTE" "$BRANCH"
fi
echo "Sincronización con Overleaf ($MODE) lista."
