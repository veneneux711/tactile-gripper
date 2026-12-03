"""Dong goi bao cao de upload len Overleaf: main.tex + toan bo thu muc hinh/.

Chay: python3 mkzip.py   (tu thu muc bao_cao)
Kiem tra truoc moi file hinh ma main.tex goi toi deu co mat.
"""
import re, sys, zipfile
from pathlib import Path

root = Path(__file__).resolve().parent
tex = (root / 'main.tex').read_text(encoding='utf-8')
used = set(re.findall(r'\\(?:hinhanh|includegraphics)(?:\[[^\]]*\])?\{([^}#]+)\}', tex)) - {'tên file'}
missing = [u for u in sorted(used) if not (root / 'hinh' / u).exists() and not (root / u).exists()]
if missing:
    print('THIEU HINH:', missing); sys.exit(1)

out = root.parent / 'bao_cao_overleaf.zip'      # ~/do_an/bao_cao_overleaf.zip
files = [root / 'main.tex'] + sorted(p for p in (root / 'hinh').iterdir() if p.is_file())
with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as z:
    for p in files:
        z.write(p, p.relative_to(root).as_posix())
unused = [p.name for p in files[1:] if p.name not in used]
print('%s: %d file, %d B' % (out.name, len(files), out.stat().st_size))
if unused:
    print('hinh khong duoc main.tex dung:', unused)
# don file tam cua pdflatex ra khoi thu muc do an (giu main.pdf)
for ext in ('aux', 'fdb_latexmk', 'fls', 'lof', 'log', 'lot', 'out', 'toc', 'synctex.gz'):
    for f in root.glob('*.' + ext):
        f.unlink()
