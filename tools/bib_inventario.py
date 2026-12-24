#!/usr/bin/env python3
"""Inventario de bibliografía de la tesis.

Cruza tres cosas:
  1. Los \\cite de los .tex que tesis.tex incluye de verdad (sigue los \\input
     no comentados, en orden, y anota en qué capítulo cae cada cita).
  2. Las entradas de protocolo.bib (clave, rol, año, título, DOI).
  3. Los PDFs de documentacion/bibliografia/pdfs/, nombrados <clave>.pdf.

Escribe documentacion/bibliografia/INVENTARIO.md y un resumen en pantalla.

Uso (desde la raíz del repo):
    python3 tools/bib_inventario.py
    python3 tools/bib_inventario.py --rol eda      # solo una categoría

El campo `rol` del .bib lo ignora BibTeX; valores usados:
    eda            trabajo comparable del estado del arte
    eda-candidato  podría entrar a la comparación
    eda-evasion    método de evasión multi-robot (ORCA y similares)
    base           base del método propio (PVA)
    survey         revisión, sirve para el alcance
    (vacío)        marco teórico, libros y fundamentos
"""
import argparse
import os
import re
import sys
from collections import OrderedDict, defaultdict

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TESIS = os.path.join(REPO, "documentacion", "docs", "Tesis_rep")
MAIN = os.path.join(TESIS, "tesis.tex")
BIB = os.path.join(TESIS, "protocolo.bib")
BIBDIR = os.path.join(REPO, "documentacion", "bibliografia")
PDFS = os.path.join(BIBDIR, "pdfs")
OUT = os.path.join(BIBDIR, "INVENTARIO.md")

CITE_RE = re.compile(r"\\[a-zA-Z]*cite[a-zA-Z]*\*?(?:\[[^\]]*\])*\{([^}]*)\}")
INPUT_RE = re.compile(r"\\(?:input|include)\{([^}]*)\}")
CHAPTER_RE = re.compile(r"\\chapter\*?\{([^}]*)\}")


def strip_comments(text):
    return "\n".join(re.sub(r"(?<!\\)%.*", "", line) for line in text.splitlines())


def walk_tex(path, state, cites):
    """Recorre un .tex y sus \\input en orden de aparición."""
    if not path.endswith(".tex"):
        path += ".tex"
    if not os.path.isfile(path):
        state["faltantes"].append(os.path.relpath(path, TESIS))
        return
    rel = os.path.relpath(path, TESIS)
    text = strip_comments(open(path, encoding="utf8", errors="ignore").read())
    tokens = []
    for rx, kind in ((CHAPTER_RE, "chapter"), (INPUT_RE, "input"), (CITE_RE, "cite")):
        for m in rx.finditer(text):
            tokens.append((m.start(), kind, m.group(1)))
    for _, kind, val in sorted(tokens):
        if kind == "chapter":
            state["capitulo"] = val.strip()
        elif kind == "input":
            walk_tex(os.path.join(TESIS, val.strip()), state, cites)
        else:
            for k in val.split(","):
                k = k.strip()
                if k:
                    cites[k].append((state["capitulo"], rel))


def parse_bib(path):
    text = open(path, encoding="utf8").read()
    entries = OrderedDict()
    for m in re.finditer(r"@(\w+)\s*\{\s*([^,\s]+)\s*,", text):
        typ, key = m.group(1).lower(), m.group(2)
        if typ in ("comment", "string", "preamble"):
            continue
        depth, j = 0, text.index("{", m.start())
        for j in range(j, len(text)):
            if text[j] == "{":
                depth += 1
            elif text[j] == "}":
                depth -= 1
                if depth == 0:
                    break
        body = text[m.end():j]

        def field(name):
            fm = re.search(r"(?im)^\s*" + name + r"\s*=\s*[{\"](.*?)[}\"]\s*,?\s*$", body)
            return re.sub(r"\s+", " ", fm.group(1)).strip() if fm else ""

        if key in entries:
            entries[key]["duplicada"] = True
        entries[key] = {
            "tipo": typ, "rol": field("rol"), "year": field("year"),
            "title": field("title").replace("{", "").replace("}", ""),
            "author": field("author"), "doi": field("doi"), "duplicada": False,
        }
    return entries


def first_author(a):
    a = re.sub(r"\\[`'^\"~]", "", a.split(" and ")[0]).replace("{", "").replace("}", "").strip()
    return a.split(",")[0] if "," in a else (a.split()[-1] if a else "")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--rol", help="filtra la tabla principal por rol (eda, survey, ...)")
    args = ap.parse_args()

    cites = defaultdict(list)
    state = {"capitulo": "(antes del primer capítulo)", "faltantes": []}
    walk_tex(MAIN, state, cites)
    bib = parse_bib(BIB)
    pdfs = {f[:-4] for f in os.listdir(PDFS) if f.lower().endswith(".pdf")} if os.path.isdir(PDFS) else set()

    rows = []
    for key, e in bib.items():
        if args.rol and e["rol"] != args.rol:
            continue
        caps = OrderedDict()
        for cap, _ in cites.get(key, []):
            caps[cap] = caps.get(cap, 0) + 1
        rows.append((key, e, caps))

    sin_entrada = sorted(k for k in cites if k not in bib)
    pdf_huerfano = sorted(p for p in pdfs if p not in bib)
    eda_keys = [k for k, e in bib.items() if e["rol"] == "eda"]
    eda_citados = [k for k in eda_keys if k in cites]
    roles = ["eda", "eda-candidato", "eda-evasion", "base", "survey", ""]

    L = ["# Inventario de bibliografía", "",
         "Generado por `tools/bib_inventario.py`; no editar a mano.", "",
         "## Resumen", "",
         f"- Entradas en `protocolo.bib`: {len(bib)}",
         f"- Claves citadas en la tesis compilada: {len(cites)}",
         f"- PDFs en `bibliografia/pdfs/`: {len(pdfs)}",
         f"- Estado del arte comparable (`rol = eda`): {len(eda_keys)} entradas, "
         f"{len(eda_citados)} ya citadas, {sum(k in pdfs for k in eda_keys)} con PDF", ""]
    if sin_entrada:
        L += ["**Citas sin entrada en el .bib** (salen como `?` en el PDF): "
              + ", ".join(f"`{k}`" for k in sin_entrada), ""]
    dups = [k for k, e in bib.items() if e["duplicada"]]
    if dups:
        L += ["**Claves duplicadas**: " + ", ".join(f"`{k}`" for k in dups), ""]
    if pdf_huerfano:
        L += ["**PDFs sin entrada** (renombrar o crear entrada): "
              + ", ".join(f"`{k}.pdf`" for k in pdf_huerfano), ""]
    if state["faltantes"]:
        L += ["**\\input que no existen**: " + ", ".join(state["faltantes"]), ""]

    titulos = {"eda": "Estado del arte comparable", "eda-candidato": "Candidatos para la comparación",
               "eda-evasion": "Evasión multi-robot", "base": "Base del método",
               "survey": "Surveys", "": "Marco teórico y fundamentos"}
    for rol in roles:
        sub = [r for r in rows if r[1]["rol"] == rol]
        if not sub:
            continue
        L += [f"## {titulos.get(rol, rol)} ({len(sub)})", "",
              "| Clave | Autor y año | Título | Citada en | PDF | DOI |",
              "|---|---|---|---|---|---|"]
        for key, e, caps in sorted(sub, key=lambda r: (not r[2], r[1]["year"])):
            donde = "; ".join(f"{c} ×{n}" for c, n in caps.items()) or "—"
            L.append(f"| `{key}` | {first_author(e['author'])} {e['year']} | {e['title'][:80]} | "
                     f"{donde} | {'sí' if key in pdfs else '**no**'} | {e['doi'] or '—'} |")
        L.append("")

    os.makedirs(BIBDIR, exist_ok=True)
    open(OUT, "w", encoding="utf8").write("\n".join(L) + "\n")

    print(f"{len(bib)} entradas, {len(cites)} citadas, {len(pdfs)} PDFs")
    print(f"Estado del arte (rol=eda): {len(eda_keys)} entradas, {len(eda_citados)} citadas")
    if sin_entrada:
        print("Citas sin entrada:", ", ".join(sin_entrada))
    if pdf_huerfano:
        print("PDFs sin entrada:", ", ".join(pdf_huerfano))
    print("Escrito:", os.path.relpath(OUT, REPO))
    return 0


if __name__ == "__main__":
    sys.exit(main())
