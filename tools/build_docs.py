"""Convert the Markdown documentation into self-contained HTML files (figures embedded).

    python tools/build_docs.py

Open docs/Micronavigator_Documentation.html in a browser and use
"Print -> Save as PDF" to get a PDF for the submission.
"""
import base64
import re
from pathlib import Path

import markdown

DOCS = Path(__file__).resolve().parents[1] / "docs"
CSS = """
body { font-family: -apple-system, 'Segoe UI', Helvetica, Arial, sans-serif; max-width: 980px;
       margin: 2em auto; padding: 0 1.5em; line-height: 1.5; color: #1a1a1a; font-size: 15px; }
h1, h2, h3 { color: #0b3d6b; } h2 { border-bottom: 2px solid #0b3d6b; padding-bottom: .2em; margin-top: 1.8em; }
table { border-collapse: collapse; margin: 1em 0; font-size: 13.5px; width: 100%; }
th, td { border: 1px solid #c8d0da; padding: 5px 8px; vertical-align: top; }
th { background: #e8eef5; } tr:nth-child(even) td { background: #f7f9fb; }
code { background: #f1f3f5; padding: 1px 4px; border-radius: 3px; font-size: 90%; }
pre { background: #f6f8fa; border: 1px solid #dde3ea; padding: 10px; overflow-x: auto; font-size: 12.5px; line-height: 1.35; }
pre code { background: none; padding: 0; }
img { max-width: 100%; display: block; margin: 1em auto; border: 1px solid #e0e0e0; }
blockquote { border-left: 4px solid #0b3d6b; margin: 1em 0; padding: .3em 1em; background: #f3f7fb; }
@media print { body { max-width: none; font-size: 11pt; } h2 { page-break-before: auto; }
  img, table, pre { page-break-inside: avoid; } }
"""


def embed_images(html: str, base: Path) -> str:
    def repl(m):
        src = m.group(1)
        p = (base / src).resolve()
        if not p.is_file():
            return m.group(0)
        data = base64.b64encode(p.read_bytes()).decode()
        return f'src="data:image/png;base64,{data}"'
    return re.sub(r'src="([^"]+\.png)"', repl, html)


def build(md_file: Path) -> Path:
    text = md_file.read_text(encoding="utf-8")
    body = markdown.markdown(text, extensions=["tables", "fenced_code", "toc", "sane_lists"])
    body = embed_images(body, md_file.parent)
    title = md_file.stem.replace("_", " ")
    html = (f"<!doctype html><html><head><meta charset='utf-8'><title>{title}</title>"
            f"<style>{CSS}</style></head><body>{body}</body></html>")
    out = md_file.with_suffix(".html")
    out.write_text(html, encoding="utf-8")
    return out


if __name__ == "__main__":
    for f in ("Micronavigator_Documentation.md", "DEMO_GUIDE.md"):
        if (DOCS / f).is_file():  # DEMO_GUIDE.md is a private, untracked file
            print("written:", build(DOCS / f))
