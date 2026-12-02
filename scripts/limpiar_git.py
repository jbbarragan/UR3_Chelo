"""Quita del índice solo carpetas R<num> y CSV; conserva archivos locales e historial."""
import argparse
from pathlib import PurePosixPath
import re
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--apply', action='store_true', help='Aplicar git rm --cached a las coincidencias')
args = parser.parse_args()
root = subprocess.check_output(['git', 'rev-parse', '--show-toplevel'], text=True).strip()
raw = subprocess.check_output(['git', 'ls-files', '-z'], cwd=root)
paths = [s.decode('utf-8', 'surrogateescape') for s in raw.split(b'\0') if s]
selected = [s for s in paths if PurePosixPath(s).suffix.lower() == '.csv' or
            any(re.match(r'^R[0-9]', part) for part in PurePosixPath(s).parts[:-1])]
for s in selected:
    print(s)
print(f'{len(selected)} archivos coinciden.')
if args.apply:
    # Sin -f: si el índice tiene cambios incompatibles, Git detiene la operación.
    for s in selected:
        subprocess.run(['git', '--literal-pathspecs', 'rm', '--cached', '--', s], cwd=root, check=True)
    print('Eliminaciones preparadas en el índice. Se conservan los archivos locales. Revisa git diff --cached.')
else:
    print('Vista previa; usa --apply para retirar del seguimiento.')
