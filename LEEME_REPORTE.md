# Reporte web · UR3 Chelo

El reporte está en `docs/index.html`. El paquete conserva el código MATLAB/Python,
los MAT y modelos del ZIP original; omite las carpetas de revisiones R<num>, los
CSV y cachés Python. No modifica el control de los robots.

## Actualizar tu repositorio existente

1. Para actualizar el reporte, copia `docs`, `scripts`, `.github/workflows/reporte-pages.yml`,
   `.gitignore` y este LEEME en la raíz de tu clon. Combina las carpetas y acepta
   reemplazar esos archivos. Conserva tus scripts de robot, MAT y videos actuales.
   El paquete también incluye los originales recibidos como referencia.
2. Conserva `movimiento_final.mp4` (simulación) y `movimiento_real.mp4` (movimiento
   real). El constructor los busca en la raíz y subcarpetas del repositorio.
   Acepta MP4, WebM, MOV y M4V; los dos últimos se convierten con FFmpeg.
   Si existe `movimiento_final` fuera de `docs`, tiene prioridad sobre la copia
   de la simulación que se incluyó desde el ZIP. El video real no estaba en el
   ZIP recibido: se incorporará desde tu repositorio durante Actions.
3. Retira del índice los registros antiguos. `.gitignore` NO retira archivos
   previamente registrados. Desde la raíz del clon, ejecuta:

```powershell
python scripts/limpiar_git.py
python scripts/limpiar_git.py --apply
git add .
git diff --cached --stat
git commit -m "Agregar reporte web de cinematica UR3 y excluir revisiones y CSV"
git push
```

El script actúa únicamente sobre archivos CSV y archivos dentro de carpetas
cuyo nombre comienza con R seguido de un número (R48, R49, R51, etc.). Usa
`git rm --cached`: elimina su seguimiento en la siguiente revisión de GitHub,
pero conserva las copias locales y el historial anterior. No reescribe historia.
Si Git rechaza retirar un archivo por cambios en el índice, revisa ese archivo;
el script no fuerza la eliminación.

4. En GitHub abre **Settings → Pages → Build and deployment → Source → GitHub
   Actions**. Si ya había otro workflow que publica este mismo sitio, conserva
   un solo despliegue de Pages para evitar que otro proceso sustituya el reporte.
5. Abre **Actions → Publicar reporte UR3** y verifica el resultado. El flujo se
   activa al subir a `main` o `master`, o manualmente mediante **Run workflow**.
   Primero genera y sube `github-pages`; el despliegue depende de ese paso.
   La URL publicada aparece en el entorno `github-pages`.

## Vista previa local

```powershell
python scripts/build_site.py
python -m http.server 8000 --directory _site
```

Abre http://localhost:8000. La carpeta `_site` es temporal y está ignorada.
Si no está el video real en tu copia local, se muestra un aviso; al construir
con el video del repositorio se sustituye por su reproductor. No se ejecuta
MATLAB, RoboDK ni RTDE durante la construcción o el despliegue.

## Archivos centrales y exactitud técnica

- `modelo_final_final.m`: monta la estación y reproduce los MAT. Su función LM
  se conserva como referencia y no es llamada por los modos de reproducción.
- `chelo_real_final.py`: nombre real del archivo Python de la raíz del ZIP
  (referido como `chelo_final_real.py` en la solicitud). Se conserva sin renombrar.
  Su ejecución es secuencial por tramos, no musical simultánea.
- `pruebatocada.m`: planificador usado para explicar la resolución IK/LM.
- `UR3_Chelo_Python/cinematica.py`: implementación modular de refinamiento LM,
  identificada como variante, sin confundirla con el ejecutor de la raíz.
- `docs/fuentes/`: copias HTML del código para consultar desde el reporte.

Guía oficial de despliegue:
https://docs.github.com/en/pages/getting-started-with-github-pages/using-custom-workflows-with-github-pages

## Diseño editorial · actualización 3 de diciembre de 2026

Barra lateral verde con búsqueda de secciones, tipografía serif en títulos,
impresión de la sección visible y botones de descarga de los dos programas.
La sección «Cómo se obtiene la trayectoria» explica notas, referencias de TCP,
IK/LM, validación, HOME y los valores comprobados en los MAT.

`build_site.py` copia los scripts de la raíz a `_site/descargas/` y genera sus
visores desde esos mismos bytes. No ejecuta los programas del robot.
`docs/descargas/` contiene las copias de los archivos entregados para consulta
local; en el despliegue prevalecen los archivos de la raíz del repositorio.

Después de copiar la actualización, ejecuta desde la raíz del clon:

```powershell
git add docs scripts .github/workflows/reporte-pages.yml .gitignore LEEME_REPORTE.md
git commit -m "Actualizar reporte UR3 con diseno editorial y descargas"
git push origin master
```

Espera a que «Publicar reporte UR3» termine en verde antes de abrir la web.
