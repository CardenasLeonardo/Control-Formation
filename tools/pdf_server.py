#!/usr/bin/env python3
"""Sirve el PDF del reporte con autorecarga: abre http://<host>:8000/ y se actualiza solo al recompilar."""
import os
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DIR = Path(os.environ.get("REPORTE_DIR", ROOT / "documentacion/docs/Reporte_Cientifica")).resolve()
PDF = os.environ.get("REPORTE_PDF", "Reporte_Cientifica.pdf")
PORT = int(os.environ.get("PDF_PORT", "8000"))

PAGE = f"""<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>{PDF}</title>
<style>html,body{{margin:0;height:100%;background:#222}}embed{{width:100%;height:100%;border:0}}
#s{{position:fixed;right:8px;bottom:8px;font:12px sans-serif;color:#fff;background:#0008;padding:4px 8px;border-radius:6px}}</style>
<embed id=v src="/{PDF}?t=0" type="application/pdf"><div id=s>cargando…</div>
<script>
let last = null;
async function tick() {{
  try {{
    const r = await fetch("/{PDF}", {{method: "HEAD", cache: "no-store"}});
    const m = r.headers.get("Last-Modified");
    if (last !== null && m !== last) document.getElementById("v").src = "/{PDF}?t=" + Date.now();
    last = m;
    document.getElementById("s").textContent = "actualizado: " + (m || "?");
  }} catch (e) {{ document.getElementById("s").textContent = "sin conexión"; }}
}}
tick(); setInterval(tick, 3000);
</script>"""


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *a, **kw):
        super().__init__(*a, directory=str(DIR), **kw)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            super().do_GET()

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


if __name__ == "__main__":
    print(f"Sirviendo {DIR / PDF} en http://0.0.0.0:{PORT}/")
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
