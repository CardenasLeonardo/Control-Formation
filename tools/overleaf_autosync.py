#!/usr/bin/env python3
"""Sincroniza en ambos sentidos la carpeta del reporte con un proyecto de Overleaf (Git de Overleaf Premium).

Usa un clon espejo del Git de Overleaf (~/.cache/overleaf_mirror) cuyo árbol de trabajo es la carpeta
del reporte, así que no toca el índice ni el historial de Control-Formation, y respeta el .gitignore
de la carpeta (sin GIF, videos ni archivos de compilación).

Variables de entorno:
  OVERLEAF_GIT_URL   https://git.overleaf.com/<ID_PROYECTO>   (obligatoria la primera vez)
  REPORTE_DIR        carpeta del reporte (por defecto documentacion/docs/Reporte_Cientifica)
  OVERLEAF_MIRROR    dónde guardar el clon espejo
"""
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOCAL = Path(os.environ.get("REPORTE_DIR", ROOT / "documentacion/docs/Reporte_Cientifica")).resolve()
MIRROR = Path(os.environ.get("OVERLEAF_MIRROR", Path.home() / ".cache/overleaf_mirror"))
URL = os.environ.get("OVERLEAF_GIT_URL", "")
POLL = int(os.environ.get("OVERLEAF_POLL", "30"))          # s entre fetch a Overleaf
DEBOUNCE = int(os.environ.get("OVERLEAF_DEBOUNCE", "10"))  # s sin cambios locales antes de subir
TICK = 3
INIT_MARK = MIRROR / ".git" / "autosync_initialized"


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def git(*args, check=True, cwd=None):
    cmd = ["git", f"--git-dir={MIRROR / '.git'}", f"--work-tree={LOCAL}",
           "-c", "user.name=overleaf-autosync", "-c", "user.email=autosync@localhost", *args]
    r = subprocess.run(cmd, cwd=cwd or LOCAL, capture_output=True, text=True,
                       env={**os.environ, "GIT_TERMINAL_PROMPT": "0"})
    if check and r.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)} falló:\n{r.stderr.strip() or r.stdout.strip()}")
    return r


def ensure_clone():
    if (MIRROR / ".git").exists():
        return
    if not URL:
        sys.exit("Define OVERLEAF_GIT_URL=https://git.overleaf.com/<ID> (ver tools/overleaf.env.example)")
    MIRROR.parent.mkdir(parents=True, exist_ok=True)
    log(f"Clonando {URL} en {MIRROR}")
    subprocess.run(["git", "clone", URL, str(MIRROR)], check=True)


def branch():
    return git("rev-parse", "--abbrev-ref", "HEAD").stdout.strip()


def stage_local():
    """Pone en el índice el estado actual de la carpeta; devuelve la firma de diferencias contra HEAD."""
    git("add", "-A")
    return git("diff", "--cached", "--raw", "HEAD").stdout


def first_run():
    """Primera ejecución: pregunta quién gana para no pisar contenido por accidente."""
    if INIT_MARK.exists():
        return
    git("fetch", "origin")
    sig = stage_local()
    if sig:
        print("\nDiferencias entre tu carpeta local y Overleaf:\n")
        print(git("diff", "--cached", "--stat", "HEAD").stdout)
        ans = input("¿Quién gana? [l]ocal sobrescribe Overleaf / [r]emoto sobrescribe la carpeta / [a]bortar: ").strip().lower()
        if ans == "r":
            git("reset", "--hard", f"origin/{branch()}")
        elif ans != "l":
            sys.exit("Abortado, no se cambió nada.")
    INIT_MARK.touch()


def _env_recompile():
    """OVERLEAF_RECOMPILE=1 en tools/overleaf.env (por defecto apagado)."""
    f = Path(__file__).with_name("overleaf.env")
    try:
        for ln in f.read_text().splitlines():
            if ln.strip().replace(" ", "") == "OVERLEAF_RECOMPILE=1":
                return True
    except OSError:
        pass
    return False


def push():
    b = branch()
    r = git("push", "origin", f"HEAD:{b}", check=False)
    if r.returncode != 0:
        log(f"push rechazado (Overleaf tiene cambios nuevos), se reintenta tras integrar:\n{r.stderr.strip()}")
        return False
    log("Subido a Overleaf.")
    if os.environ.get("OVERLEAF_RECOMPILE") == "1" or _env_recompile():
        try:
            r2 = subprocess.run([sys.executable, str(Path(__file__).with_name("overleaf_recompilar.py"))],
                                capture_output=True, text=True, timeout=240)
            log("Recompilar Overleaf: " + (r2.stdout.strip() or "sin salida"))
        except Exception as e:
            log(f"Recompilar Overleaf falló: {type(e).__name__}")
    if os.environ.get("OVERLEAF_BOTON") == "1":
        try:
            r3 = subprocess.run([sys.executable, str(Path(__file__).with_name("overleaf_boton.py"))],
                                capture_output=True, text=True, timeout=150)
            log("Botón Recompilar: " + (r3.stdout.strip() or "sin salida"))
        except Exception as e:
            log(f"Botón Recompilar falló: {type(e).__name__}")
    return True


def sync_cycle(local_sig):
    """Una pasada completa. Devuelve True si hay que detenerse por conflicto."""
    b = branch()
    git("fetch", "origin")
    remote = git("rev-parse", f"origin/{b}").stdout.strip()
    head = git("rev-parse", "HEAD").stdout.strip()
    remote_changed = remote != head and git("merge-base", "--is-ancestor", remote, head, check=False).returncode != 0

    if local_sig:
        git("commit", "-m", "auto: cambios locales")
    if remote_changed:
        if git("merge", "--no-edit", f"origin/{b}", check=False).returncode != 0:
            git("merge", "--abort", check=False)
            log("CONFLICTO entre tu carpeta y Overleaf. Se detiene la sincronización.\n"
                f"  Para resolver: git --git-dir={MIRROR / '.git'} --work-tree={LOCAL} merge origin/{b}\n"
                "  edita los archivos, `add` y `commit`, y reinicia el daemon (o pídeme que lo resuelva).")
            return True
        log("Cambios de Overleaf integrados en la carpeta local.")
    if local_sig or remote_changed:
        push()
    return False


def main():
    if not LOCAL.is_dir():
        sys.exit(f"No existe {LOCAL}")
    ensure_clone()
    first_run()
    if "--once" in sys.argv:
        if sync_cycle(stage_local()):
            return 1
        log("Primera sincronización lista.")
        return 0
    log(f"Sincronizando {LOCAL} <-> Overleaf (fetch cada {POLL}s, subida tras {DEBOUNCE}s sin cambios)")

    last_sig, stable_since, last_fetch = "", time.time(), 0.0
    while True:
        try:
            sig = stage_local()
            now = time.time()
            if sig != last_sig:
                last_sig, stable_since = sig, now
            local_ready = bool(sig) and now - stable_since >= DEBOUNCE
            fetch_due = now - last_fetch >= POLL
            if local_ready or (fetch_due and not sig):
                if sync_cycle(sig if local_ready else ""):
                    return 1
                last_fetch, last_sig = time.time(), ""
            elif fetch_due and sig:
                last_fetch = now  # hay edición local en curso: se pospone la integración
        except RuntimeError as e:
            log(f"Error (se reintenta): {e}")
            time.sleep(POLL)
        time.sleep(TICK)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
