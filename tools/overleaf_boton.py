#!/usr/bin/env python3
"""Pulsa 'Recompilar' en el editor web de Overleaf con un navegador sin interfaz (sin inferencia).

Uso: python3 tools/overleaf_boton.py [--visible] [ID_PROYECTO]
Requisitos: pip install --user playwright (usa el Chrome del sistema, channel="chrome"; no baja Chromium)
            OVERLEAF_COOKIE en tools/overleaf.env (la cookie NUNCA se imprime ni se guarda).
Salida: 1 línea ok/error; código 0 solo si ok. Tiempo máximo 120 s.
Si Overleaf pide verificación/captcha o rechaza la cookie, el script se detiene y lo dice: no intenta evadirlo.
"""
import os, re, sys, time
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


def fin(code, msg):
    print(msg)
    sys.exit(code)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    visible = "--visible" in sys.argv
    env = lee_env()
    cookie = env.get("OVERLEAF_COOKIE", "")
    if not cookie:
        fin(2, "Falta OVERLEAF_COOKIE en tools/overleaf.env (ver Capacidades/Recompilar Overleaf.md)")
    valor = cookie.split("overleaf_session2=", 1)[1].split(";")[0] if "overleaf_session2=" in cookie else cookie
    pid = args[0] if args else env.get("OVERLEAF_PROJECT", PROYECTO)
    try:
        from playwright.sync_api import sync_playwright, TimeoutError as PWTimeout
    except ImportError:
        fin(2, "Falta playwright: pip install --user playwright")
    t0 = time.time()
    with sync_playwright() as p:
        try:
            br = p.chromium.launch(channel="chrome", headless=not visible)
        except Exception:
            fin(4, "no se pudo lanzar Chrome (¿/opt/google/chrome o google-chrome instalado?)")
        ctx = br.new_context()
        ctx.add_cookies([{"name": "overleaf_session2", "value": valor, "domain": ".overleaf.com",
                          "path": "/", "secure": True, "httpOnly": True}])
        page = ctx.new_page()
        page.set_default_timeout(120000)
        try:
            page.goto(f"https://www.overleaf.com/project/{pid}", wait_until="domcontentloaded")
            if "/login" in page.url or page.get_by_text(re.compile("captcha|verify you are human", re.I)).count():
                fin(3, "no autenticado o verificación pedida por Overleaf: me detengo (renueva OVERLEAF_COOKIE)")
            boton = page.get_by_role("button", name=re.compile(r"^(Recompilar|Recompile)$", re.I)).first
            boton.wait_for(state="visible", timeout=90000)
            boton.click()
            # espera a que termine: el botón vuelve a estar habilitado y aparece el visor de PDF
            page.wait_for_timeout(3000)
            page.locator(".pdf-viewer, .pdfjs-viewer-inner, [data-testid='pdf-viewer']").first.wait_for(state="attached", timeout=max(5000, int((120 - (time.time() - t0)) * 1000)))
            err = page.get_by_text(re.compile(r"Compilation (error|timed out)|Errores? de compilaci", re.I)).count()
            if err:
                fin(1, "error: Overleaf muestra errores de compilación tras Recompilar")
            fin(0, "ok: Recompilar pulsado y visor de PDF cargado (la pestaña abierta de Leona NO se refresca sola: recargar una vez)")
        except PWTimeout:
            fin(1, "error: tiempo agotado (¿cambió el texto del botón o el editor no cargó?)")
        finally:
            br.close()


if __name__ == "__main__":
    main()
