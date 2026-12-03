"""Publica solo docs e incorpora los videos del repositorio, sin ejecutar código del robot."""
from pathlib import Path
import html
import shutil
import subprocess
import re

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / '_site'
if OUT.exists():
    shutil.rmtree(OUT)
shutil.copytree(ROOT / 'docs', OUT)
assets = OUT / 'assets'
# El reporte publica exclusivamente los dos programas principales.
for old_view in (OUT / 'fuentes').glob('*.html'):
    if old_view.name not in {'modelo_final_final.m.html', 'chelo_real_final.py.html'}:
        old_view.unlink()
# Descargar siempre los scripts principales de esta revisión del repositorio.
(OUT / 'descargas').mkdir(exist_ok=True)
for filename in ('modelo_final_final.m', 'chelo_real_final.py'):
    original = ROOT / filename
    if not original.is_file():
        raise RuntimeError('Falta el código principal: ' + filename)
    shutil.copy2(original, OUT / 'descargas' / filename)
    # El visor y la descarga comparten exactamente la misma fuente.
    lines = original.read_text(encoding='utf-8').splitlines()
    numbered = '\n'.join(f'<span class="line" id="L{i}"><a href="#L{i}">{i:04}</a> {html.escape(line)}</span>' for i, line in enumerate(lines, 1))
    view = f'<!doctype html><html lang="es"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>{filename}</title><style>body{{margin:30px;background:#faf9f5;color:#263f33;font:14px monospace}}a{{color:#35604a}}pre{{line-height:1.7;overflow:auto}}.line{{display:block}}.line:target{{background:#dce6cd}}</style></head><body><a href="../index.html">← Reporte</a> · <a href="../descargas/{filename}" download="{filename}">Descargar código</a><h1>{filename}</h1><pre>{numbered}</pre></body></html>'
    (OUT / 'fuentes' / (filename + '.html')).write_text(view, encoding='utf-8')

def find_video(stem):
    # La versión del repositorio prevalece sobre la copia incluida en docs.
    candidates = [p for p in ROOT.rglob('*') if p.is_file() and p.stem.lower() == stem
                  and p.suffix.lower() in ('.mp4', '.webm', '.mov', '.m4v')
                  and not any(s in ('_site', '.git') or re.match(r'^R[0-9]', s)
                              for s in p.relative_to(ROOT).parts[:-1])]
    candidates.sort(key=lambda p: (p.is_relative_to(ROOT / 'docs'), len(p.parts), str(p)))
    if not candidates:
        return None
    # No adivinar entre varias copias externas diferentes.
    external = [p for p in candidates if not p.is_relative_to(ROOT / 'docs')]
    if len(external) > 1:
        raise RuntimeError('Hay varios videos con el mismo nombre: ' + ', '.join(map(str, external)))
    return candidates[0]

def install_video(src, stem):
    if src.suffix.lower() in ('.mov', '.m4v'):
        dest = assets / (stem + '.mp4')
        subprocess.run(['ffmpeg', '-y', '-i', str(src), '-c:v', 'libx264', '-crf', '21',
                        '-pix_fmt', 'yuv420p', '-c:a', 'aac', '-movflags', '+faststart', str(dest)], check=True)
    else:
        dest = assets / (stem + src.suffix.lower())
        shutil.copy2(src, dest)
    return dest.name, 'video/webm' if dest.suffix == '.webm' else 'video/mp4'

page = (OUT / 'index.html').read_text(encoding='utf-8')
sim = find_video('movimiento_final')
if sim is None:
    raise RuntimeError('Falta movimiento_final.mp4 (simulación).')
name, mime = install_video(sim, 'movimiento_final')
page = page.replace('src="assets/movimiento_final.mp4" type="video/mp4"', f'src="assets/{name}" type="{mime}"')
real = find_video('movimiento_real')
if real:
    name, mime = install_video(real, 'movimiento_real')
    page = re.sub(r'<div class="pending">.*?</div>',
                  f'<video controls playsinline preload="metadata"><source src="assets/{html.escape(name)}" type="{mime}"></video>', page)
    print('Video real incorporado:', real.relative_to(ROOT))
else:
    print('AVISO: movimiento_real no está en esta copia. Se muestra un aviso sin reproductor roto.')
(OUT / 'index.html').write_text(page, encoding='utf-8')
(OUT / '.nojekyll').touch()
print('Sitio generado:', OUT)
