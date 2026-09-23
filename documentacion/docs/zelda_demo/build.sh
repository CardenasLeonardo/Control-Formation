#!/bin/bash
# Compilación completa: pdflatex x2
DIR=/home/calafaker/Control-Formation/documentacion/docs/zelda_demo
cd "$DIR"
pdflatex -interaction=nonstopmode main.tex > /dev/null
pdflatex -interaction=nonstopmode main.tex 2>&1 | grep -E "Output written|! LaTeX Error"
echo "PDF: $DIR/main.pdf"
