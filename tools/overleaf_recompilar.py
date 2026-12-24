#!/usr/bin/env python3
"""Recompila un proyecto de Overleaf web sin abrir el navegador (sin inferencia).

Uso:  python3 tools/overleaf_recompilar.py [ID_PROYECTO]
Lee tools/overleaf.env:
  OVERLEAF_COOKIE=<valor de la cookie overleaf_session2, o la cabecera Cookie completa>
  OVERLEAF_PROJECT=<id>   (opcional; por defecto el proyecto de la tesis)
  OVERLEAF_HOST=https://www.overleaf.com  (opcional)
La cookie NUNCA se imprime ni se registra.

Cómo lo hace el editor web (inspeccionado en el frontend de Overleaf CE/SaaS):
  1. GET /project/<id> con la cookie de sesión -> HTML con <meta name="ol-csrfToken" content="...">.
  2. POST /project/<id>/compile?auto_compile=false  con cabeceras
     X-CSRF-Token, Content-Type: application/json y cuerpo
     {"rootDoc_id": null, "draft": false, "check": "silent", "incrementalCompilesEnabled": true,
      "stopOnFirstError": false}
  3. La respuesta JSON trae "status": success | failure | error | timedout | too-recently-compiled | ...
Salida de 1 línea:  ok | errores de LaTeX | no autenticado | ...   (código 0 solo si ok)
"""
import json, os, re, sys, urllib.request, urllib.error
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PROYECTO = "6acd3a0285e713c96038c4ea"


def lee_env():
    env = dict(os.environ)
    f = ROOT / "overleaf.env"
    if f.exists():
        for ln in f.read_text().splitlines():
            ln = ln.strip()
            if ln and not ln.startswith("#") and "=" in ln:
                k, v = ln.split("=", 1)
                env.setdefault(k.strip(), v.strip().strip('"').strip("'"))
    return env


class SinRedir(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *a, **k):
        return None


def salir(codigo, msg):
    print(msg)
    sys.exit(codigo)


def main():
    env = lee_env()
    cookie = env.get("OVERLEAF_COOKIE", "")
    if not cookie:
        salir(2, "Falta OVERLEAF_COOKIE en tools/overleaf.env. Leona: en overleaf.com abre DevTools > Application > Cookies, "
                 "copia el valor de overleaf_session2 y añade en tu terminal: "
                 "echo 'OVERLEAF_COOKIE=<valor>' >> tools/overleaf.env  (no la pegues en el chat).")
    if "=" not in cookie.split(";")[0]:
        cookie = "overleaf_session2=" + cookie
    host = env.get("OVERLEAF_HOST", "https://www.overleaf.com").rstrip("/")
    pid = sys.argv[1] if len(sys.argv) > 1 else env.get("OVERLEAF_PROJECT", PROYECTO)
    op = urllib.request.build_opener(SinRedir)
    ua = "Mozilla/5.0 (X11; Linux x86_64) overleaf_recompilar"
    try:
        r = op.open(urllib.request.Request(f"{host}/project/{pid}", headers={"Cookie": cookie, "User-Agent": ua}), timeout=30)
        html = r.read().decode("utf-8", "replace")
    except urllib.error.HTTPError as e:
        if e.code in (301, 302, 303, 401, 403):
            salir(3, f"no autenticado (HTTP {e.code} al abrir el proyecto): la cookie expiró o es inválida; renueva OVERLEAF_COOKIE")
        salir(4, f"error HTTP {e.code} al abrir el proyecto")
    except Exception as e:
        salir(4, f"error de red: {type(e).__name__}")
    m = re.search(r'name="ol-csrfToken"\s+content="([^"]+)"', html) or re.search(r'content="([^"]+)"\s+name="ol-csrfToken"', html)
    if not m:
        salir(3, "no autenticado o página inesperada: no hay token CSRF (¿cookie expirada o captcha?)")
    body = json.dumps({"rootDoc_id": None, "draft": False, "check": "silent",
                       "incrementalCompilesEnabled": True, "stopOnFirstError": False}).encode()
    req = urllib.request.Request(f"{host}/project/{pid}/compile?auto_compile=false", data=body, method="POST", headers={
        "Cookie": cookie, "User-Agent": ua, "Content-Type": "application/json", "X-CSRF-Token": m.group(1),
        "Accept": "application/json", "Referer": f"{host}/project/{pid}"})
    try:
        d = json.loads(op.open(req, timeout=180).read().decode("utf-8", "replace"))
    except urllib.error.HTTPError as e:
        if e.code in (401, 403):
            salir(3, f"no autenticado o bloqueado (HTTP {e.code}) al compilar")
        if e.code == 429:
            salir(5, "Overleaf pide esperar (HTTP 429, compilación demasiado reciente)")
        salir(4, f"error HTTP {e.code} al compilar")
    except Exception as e:
        salir(4, f"error al compilar: {type(e).__name__}")
    st = d.get("status", "?")
    if st == "success":
        salir(0, "ok: compilación success en Overleaf")
    if st == "failure":
        salir(1, "errores de LaTeX: Overleaf devolvió failure (abre el log en el editor)")
    salir(1, f"compilación no exitosa: status={st}")


if __name__ == "__main__":
    main()
