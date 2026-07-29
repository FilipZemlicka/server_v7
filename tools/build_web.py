#!/usr/bin/env python3
"""Concatenate ordered browser source chunks into static/app.js."""
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
src = ROOT / "pc_server" / "web" / "src"
out = ROOT / "pc_server" / "web" / "static" / "app.js"
parts = [p.read_text(encoding="utf-8") for p in sorted(src.glob("*.js"))]
out.write_text("\n\n".join(parts), encoding="utf-8")
print(out)
