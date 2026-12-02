# Actualización por colisiones — revisión 3

Sustituye chelo_dos_ur3.m, conserva los STL y ejecuta clear functions antes de
chelo_dos_ur3. Se puede reutilizar la estación anterior.

Cambios:
- Base del arco propuesta en [480 380 260] mm para aumentar la separación entre
  su base y la zona de trabajo; aún requiere validación en RoboDK.
- RDK.Update antes de cada consulta de colisiones, para actualizar eslabones y
  geometrías hijas con el render desactivado.
- Si una rama articular choca o pierde continuidad, probar la siguiente pareja
  de configuraciones desde el inicio. Reproducir solo al completar la secuencia.
- diagnostico_chelo.txt registra cada intento y sus objetos en colisión.
- No se añaden exclusiones al mapa de colisiones de la revisión 2.

El buscador prueba ramas iniciales obtenidas con varias semillas. No es un
planificador global: agotar sus candidatos no demuestra imposibilidad geométrica.
Se mantienen las limitaciones de muestreo, dinámica y validación indicadas abajo.
No se ha podido ejecutar esta revisión con MATLAB/RoboDK en este entorno.

# Dos UR3 y un chelo — revisión 3

Corrección del montaje: se crean BASE_ARCO y BASE_DEDO y se desplazan sus
marcos, nunca se usa setPose sobre los robots para colocar sus bases.
Se comprueba la pose absoluta resultante y se actualizan los TCP con setPoseTool.
Se comprueba IK mediante FK y se eligen vueltas articulares dentro de límites.

Para actualizar, sustituye chelo_dos_ur3.m y ejecuta clear functions. Puedes
reutilizar la estación existente: los robots se reubican automáticamente.
Los marcos antiguos vacíos pueden permanecer; no afectan al cálculo.

Ruta de tu proyecto:
C:\Users\jbbar\OneDrive\Documentos\MATLAB\UR3_Chelo


El paquete contiene código MATLAB, siete STL en milímetros y una vista del chelo.
No requiere Robotics System Toolbox. Requiere RoboDK y su API oficial MATLAB.
No se adjuntó el script mencionado en el mensaje: este es un proyecto independiente.

## Qué hace y qué no

UR3_ARCO sostiene un arco simplificado; UR3_DEDO usa un único dedo rígido.
Se representa Re–Mi–Fa#–Sol–La–Sol–Fa#–Mi–Re sobre la cuerda Re3,
con desplazamiento longitudinal de un dedo (no cuatro dedos independientes).
El arco se separa durante cada cambio, y alterna recorridos de 120 mm.
Las alturas de cuerdas tienen una curvatura simplificada para aislar la cuerda objetivo.
Las posiciones nominales se calculan con L=690 mm y d=L(1-2^(-n/12)).
El dedo llega a la línea nominal de la cuerda; no se calcula su deformación hasta el diapasón.

Esto es animación cinemática coordinada de los dos robots, no síntesis acústica,
ni simulación de fuerza/fricción, ni un programa listo para controladores UR.
Usa SolveIK y setJoints para actualizar ambos brazos en cada fotograma visual.
No usa MoveL bloqueantes, que ejecutarían los brazos sucesivamente.
No genera programas URScript ni establece conexión con robots reales.

## 1. Preparar RoboDK

1. Abre una estación NUEVA, vacía, y guárdala como UR3_Chelo.rdk.
2. En Archivo > Abrir biblioteca en línea, busca Universal Robots UR3 (no UR3e).
   Modelo oficial: https://robodk.com/robot/es/Universal-Robots/UR3
3. Descarga/abre el modelo .robot dos veces en la misma estación. También puedes
   copiar y pegar el primer robot. Deben quedar dos elementos de tipo robot.
4. Renómbralos exactamente UR3_ARCO y UR3_DEDO.
5. Mantén RoboDK abierto. No pulses Conectar al robot.

El código creará un marco CELDA_CHELO y colocará las bases automáticamente:

| Base | X mm | Y mm | Z mm | Rotación |
|---|---:|---:|---:|---|
| UR3_ARCO | 480 | 380 | 260 | Identidad |
| UR3_DEDO | -280 | 300 | 800 | Identidad |

Las bases requieren soportes elevados en un montaje físico; aquí los soportes
no se modelan. +Z arriba, +Y hacia el frente del instrumento, X transversal.
El chelo está al origen, sin inclinación. Altura del modelo 1185 mm; cuerpo 720 mm.
Estas son posiciones iniciales propuestas, no una celda certificada libre de colisión.
El alcance nominal del UR3 es 500 mm; se elevan las bases para acercarlas a cada zona.

## 2. Preparar MATLAB

Obtén la API MATLAB oficial desde https://robodk.com/Matlab-API o
https://github.com/RoboDK/RoboDK-API/tree/master/Matlab .
Agrega la CARPETA COMPLETA, no únicamente Robolink.m; también se necesita RobolinkItem.m.
Ejemplo Windows (ajusta la primera ruta a tu instalación):

```matlab
addpath(genpath('C:\RoboDK\Matlab'));
cd('C:\Users\jbbar\Downloads\UR3_Chelo');
chelo_dos_ur3('montar');
```

El script importa automáticamente los STL separados, asigna colores, crea TCP y
monta arco/dedo como geometrías hijas de sus respectivas herramientas.
No es necesario importar el chelo manualmente. No importes chelo_completo.stl
además de las piezas: duplicaría la geometría y alteraría las colisiones.

## 3. Comprobar y ejecutar

En Herramientas > Mapa de colisiones, revisa las parejas de comprobación.
El script activa brazo-brazo, brazos-chelo, herramientas-cuerpo/diapasón y
herramientas-brazos. Excluye herramienta-cuerdas por contacto intencional y
cada herramienta con la brida de su propio robot. No desactives globalmente
las colisiones. Si agregas soportes, inclúyelos también en el mapa.

```matlab
chelo_dos_ur3
```

Primero se calculan todas las muestras y se verifican límites articulares,
continuidad (máximo 12 grados entre muestras) y colisiones según el mapa activo.
Busca varias configuraciones iniciales. Si falla, muestra un error y deja la
configuración problemática visible; no reproduce una secuencia parcialmente válida.
Este planificador es local: una interrupción no demuestra que no exista otra
solución. Puede requerir mover las bases, cambiar orientación/TCP o la rama inicial.
No se ejecuta una trayectoria de aproximación desde Home: el primer fotograma se
establece directamente. Tampoco se validan colisiones entre muestras ni límites
de velocidad/aceleración del controlador. No hay garantía de tiempo real: si la
API tarda más de dt, la reproducción se ralentiza en lugar de saltar muestras.

Cuando las muestras pasan, guarda trayectoria_verificada.mat y reproduce unos
13.5 segundos de movimiento. Ctrl+C detiene MATLAB. Guarda la estación .rdk desde RoboDK.
El nombre del archivo MAT significa comprobación de muestras en TU estación/mapa;
no validación física ni certificación de trayectoria continua.

## Modelo 3D

- modelos/chelo_completo.stl: chelo completo para importación manual.
- modelos/chelo_cuerpo.stl: caja de resonancia aproximada.
- modelos/chelo_diapason.stl: mástil/diapasón simplificados.
- modelos/chelo_cuerdas.stl: cuatro cuerdas geométricas.
- modelos/chelo_detalles.stl: puente, cordal, clavijas y pica simplificados.
- modelos/arco.stl y dedo.stl: herramientas expresadas respecto a su TCP.

STL no contiene unidades: importar como mm, escala 1. Es un modelo original de
referencia para visualización/alcance, no un chelo medido ni un diseño de fabricación.
Para importación manual: Archivo > Abrir > chelo_completo.stl, bajo un marco con
pose identidad. RoboDK admite STL; también puede abrirse arrastrándolo a la estación.
El generador Python es opcional: los STL ya están listos. Requiere numpy y matplotlib.

## Cambios habituales

En chelo_dos_ur3.m modifica semitonos, duracion y dt. La configuración actual es
para una sola cuerda; cambiar a otras exige ajustar la inclinación del arco y el
perfil geométrico, no solamente mover X. Las posiciones de bases están al inicio.
Los nombres creados por este proyecto deben ser únicos en la estación.

## Validación disponible

Se revisaron las firmas contra el código fuente oficial de la API y se generaron,
inspeccionaron y verificaron las mallas STL. No se ejecutó MATLAB ni RoboDK en este
entorno. La alcanzabilidad y las colisiones de la estación deben confirmarse al
correr el script; no se entrega un .rdk ya comprobado.

Para pasar después a tocar un chelo real hacen falta medición/calibración del
instrumento y los TCP, sujeción del chelo, un dedo que presione realmente contra
el diapasón y control de fuerza/compliance del arco. Esas funciones no están aquí.

Referencias oficiales consultadas:
https://robodk.com/Matlab-API
https://github.com/RoboDK/RoboDK-API/blob/master/Matlab/RobolinkItem.m
https://robodk.com/doc/es/Collision-Avoidance-Mapa-colisiones.html
https://robodk.com/doc/en/Getting-Started-Import-3D-objects.html
