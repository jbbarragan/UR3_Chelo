unction ur3_circulo(modo)
% UR3_CIRCULO Una circunferencia horizontal con un UR3 en RoboDK.
%   ur3_circulo('montar')   Crea una estacion independiente con un UR3.
%   ur3_circulo('simular')  Valida y reproduce el recorrido (por defecto).
%   ur3_circulo('real')     Valida y envia movimientos por el driver RoboDK.
%
% Basado en RoboDK_getRobot_UR3.m y RoboDK_moveRobot_UR3.m de UR3.zip.
% Requiere RoboDK abierto y su API MATLAB en el path. Todas las distancias
% son mm; articulaciones en grados. No usa DH externos ni PointerMarker.
% Colocar Estacion2UR3_IBERO.rdk junto a este archivo; se copia solo UR3.
% El archivo original no se modifica. Guardar la nueva estacion como .rdk.
%
% REAL: conectar el UR3 correcto desde el panel de conexion de RoboDK,
% comprobar Ready y Get Position. Calibrar TCP/plano y configurar carga
% util en el controlador. Probar primero en el aire. La comprobacion de
% colisiones solo contempla la geometria y pares activos de la estacion.
% No se implementa control de fuerza ni deteccion de contacto con el papel.

    if nargin < 1
        modo = 'simular';
    end
    modo = validatestring(modo, {'montar', 'simular', 'real'});
    cfg = configuracion();
    assert(exist('Robolink', 'class') == 8 || exist('Robolink', 'file') == 2, ...
        'Agrega la carpeta Matlab de la API RoboDK al path.');

    RDK = Robolink();
    RDK.setRunMode(1);               % Misma arquitectura que tus ejemplos.
    terminar = onCleanup(@() modoSeguro(RDK)); %#ok<NASGU>
    robot = obtenerRobot(RDK, cfg, strcmp(modo, 'real'));
    robot.setPoseFrame(eye(4));       % Referencia expresada en la base UR3.
    robot.setPoseTool(cfg.TCP);       % TCP expresado respecto a la brida.
    robot.setSpeed(cfg.velocidad, cfg.velArt, cfg.aceleracion, cfg.acelArt);
    robot.setRounding(0);            % Mismos segmentos en simulacion y real.
    RDK.setCollisionActive(1);

    [poses, puntos] = trayectoria(cfg);
    fprintf('\nUR3 CIRCULO - %s\n', upper(modo));
    fprintf('Centro: [%.1f %.1f %.1f] mm respecto a la base.\n', cfg.centro);
    fprintf('Radio: %.1f mm; %d segmentos; velocidad: %.1f mm/s.\n', ...
        cfg.radio, cfg.segmentos, cfg.velocidad);
    fprintf('TCP respecto a brida: [%.1f %.1f %.1f] mm.\n', cfg.TCP(1:3, 4));

    if ~strcmp(modo, 'real')
        dibujarGuia(RDK, robot, puntos);
    end
    if strcmp(modo, 'montar')
        fprintf('Montaje listo. Ejecuta ur3_circulo(''simular'').\n');
        return;
    end

    if strcmp(modo, 'real')
        comprobarConexion(robot);
        qInicio = robot.Joints();    % Driver conectado: posicion real.
    else
        qInicio = robot.SimulatorJoints();
    end
    qInicio = qInicio(:)';
    assert(numel(qInicio) == 6 && all(isfinite(qInicio)), ...
        'No se recibieron seis articulaciones validas.');

    fprintf('Verificando aproximacion, descenso, circulo y retirada...\n');
    qAproximacion = verificar(RDK, robot, poses, qInicio, cfg);
    fprintf('Recorrido comprobado contra el modelo y mapa de colisiones actuales.\n');

    if strcmp(modo, 'real')
        fprintf('\nSe enviara UNA vuelta al UR3 conectado, con descenso y retirada.\n');
        fprintf('Confirma TCP, plano, carga util y espacio libre del montaje real.\n');
        respuesta = input('Escribe EJECUTAR para iniciar, o Enter para cancelar: ', 's');
        if ~strcmp(strtrim(respuesta), 'EJECUTAR')
            fprintf('Cancelado. No se enviaron movimientos al robot real.\n');
            return;
        end
        comprobarConexion(robot);
        qAhora = robot.Joints();
        assert(numel(qAhora) == 6 && all(isfinite(qAhora(:))) && ...
            max(abs(qAhora(:)' - qInicio)) < 0.5, ...
            'El robot cambio de posicion. Repite la validacion desde su posicion actual.');
        RDK.setRunMode(6);           % RUNMODE_RUN_ROBOT: driver del UR.
    end

    try
        robot.MoveJ(qAproximacion);  % Aproximacion ya comprobada desde qInicio.
        for k = 2:size(poses, 3)
            robot.MoveL(poses(:, :, k));
        end
    catch ME
        try
            robot.Stop();
        catch
            % Conservar el error original si el driver ya no responde.
        end
        rethrow(ME);
    end
    fprintf('Vuelta terminada; TCP retirado %.1f mm sobre el plano.\n', cfg.retirada);
end

function cfg = configuracion()
    cfg.estacion = 'UR3_CIRCULO';
    cfg.robot = 'UR3_CIRCULO_ROBOT';
    cfg.centro = [280, 0, 20];       % X/Y del centro; Z sobre la base.
    cfg.radio = 30;                 % Diametro de escritura = 60 mm.
    cfg.segmentos = 72;             % Error cuerda/arco maximo: 0.029 mm.
    cfg.retirada = 40;              % Entrada/salida vertical sobre el plano.
    cfg.TCP = eye(4);               % Sin herramienta: mueve la brida final.
    % Para un lapiz alineado con +Z de brida, medir/calibrar y editar:
    % cfg.TCP(3, 4) = 100;          % EJEMPLO; no es una medida calibrada.
    cfg.velocidad = 10;             % mm/s
    cfg.velArt = 10;                % grados/s
    cfg.aceleracion = 30;           % mm/s^2
    cfg.acelArt = 20;               % grados/s^2
    cfg.pasoPrueba = 1;             % Resolucion articular de comprobacion.
    cfg.orientacion = diag([1, -1, -1]); % Z del TCP hacia abajo.
end

function robot = obtenerRobot(RDK, cfg, esReal)
    estaciones = RDK.ItemList(1);
    for k = 1:numel(estaciones)
        if strcmp(estaciones{k}.Name(), cfg.estacion)
            RDK.setActiveStation(estaciones{k});
            robot = buscarRobot(RDK, cfg.robot);
            assert(~isempty(robot), 'La estacion UR3_CIRCULO no contiene el robot esperado.');
            return;
        end
    end
    assert(~esReal, 'Primero ejecuta montar y simular, y configura el driver de esa estacion.');

    carpeta = fileparts(mfilename('fullpath'));
    archivo = fullfile(carpeta, 'Estacion2UR3_IBERO.rdk');
    if ~isfile(archivo)
        archivo = fullfile(carpeta, 'UR3', 'Estacion2UR3_IBERO.rdk');
    end
    if ~isfile(archivo)
        [nombre, ruta] = uigetfile('*.rdk', 'Selecciona Estacion2UR3_IBERO.rdk de UR3.zip');
        assert(~isequal(nombre, 0), 'Seleccion de estacion cancelada.');
        archivo = fullfile(ruta, nombre);
    end
    importada = RDK.AddFile(archivo);
    assert(importada.Valid(), 'No se pudo abrir la estacion de origen.');
    RDK.setActiveStation(importada);
    origen = buscarRobot(RDK, 'UR3');
    assert(~isempty(origen), 'La estacion seleccionada no contiene un robot llamado UR3.');
    origen.Copy();
    estacion = RDK.AddStation(cfg.estacion);
    base = RDK.AddFrame('BASE_UR3', estacion);
    base.setPose(eye(4));
    robot = base.Paste();
    robot.setName(cfg.robot);
    % El UR3 de Estacion2UR3_IBERO tiene su base local en el origen.
    assert(norm(robot.PoseAbs() - eye(4), 'fro') < 1e-6, ...
        'La base del modelo de origen no es identidad. Revisa el archivo seleccionado.');
    robot.setJoints([0, -90, -90, 0, 90, 0]); % Solo postura del simulador.
    RDK.setActiveStation(estacion);
    % La estacion original permanece abierta, sin editar, en otra pestana.
end

function robot = buscarRobot(RDK, nombre)
    robot = [];
    lista = RDK.ItemList(2);
    for k = 1:numel(lista)
        if strcmp(lista{k}.Name(), nombre)
            robot = lista{k};
            return;
        end
    end
end

function [poses, puntos] = trayectoria(cfg)
    angulos = linspace(0, 2*pi, cfg.segmentos + 1);
    puntos = [cfg.centro(1) + cfg.radio*cos(angulos); ...
              cfg.centro(2) + cfg.radio*sin(angulos); ...
              cfg.centro(3)*ones(size(angulos))];
    puntos(:, end) = puntos(:, 1);   % Cierre exacto de la polilinea.
    arriba = puntos(:, 1) + [0; 0; cfg.retirada];
    posiciones = [arriba, puntos, arriba];
    poses = repmat(eye(4), 1, 1, size(posiciones, 2));
    for k = 1:size(posiciones, 2)
        poses(1:3, 1:3, k) = cfg.orientacion;
        poses(1:3, 4, k) = posiciones(:, k);
    end
end

function dibujarGuia(RDK, robot, puntos)
    objetos = RDK.ItemList(5);
    for k = 1:numel(objetos)
        if strcmp(objetos{k}.Name(), 'CIRCULO_GUIA')
            objetos{k}.Delete();
        end
    end
    % Curva sin superficie: guia visual, no sustituye un modelo de mesa.
    guia = RDK.AddCurve(puntos, robot.Parent(), false, 0);
    guia.setName('CIRCULO_GUIA');
end

function qAprox = verificar(RDK, robot, poses, qInicio, cfg)
    restaurar = onCleanup(@() restaurarSimulador(RDK, robot, qInicio)); %#ok<NASGU>
    RDK.Render(false);
    robot.setJoints(qInicio);
    Hbrida = poses(:, :, 1) / cfg.TCP;
    qAprox = robot.SolveIK(Hbrida, qInicio);
    assert(numel(qAprox) == 6 && all(isfinite(qAprox(:))), ...
        'Aproximacion inalcanzable: ajusta centro, radio, altura o TCP.');
    qAprox = qAprox(:)';
    comprobarResultado(robot.MoveJ_Test(qInicio, qAprox, cfg.pasoPrueba), 1);
    q = robot.SimulatorJoints();
    for k = 2:size(poses, 3)
        resultado = robot.MoveL_Test(q, poses(:, :, k), cfg.pasoPrueba);
        comprobarResultado(resultado, k);
        q = robot.SimulatorJoints();
    end
end

function comprobarResultado(resultado, indice)
    if resultado ~= 0
        error('UR3Circulo:Trayectoria', ...
            ['Tramo %d rechazado (codigo %d). Positivo: colision; ' ...
             '-1: movimiento lineal imposible; -2: objetivo inalcanzable. ' ...
             'No se ha iniciado el recorrido.'], indice, resultado);
    end
end

function comprobarConexion(robot)
    [estado, mensaje] = robot.ConnectedState();
    assert(estado == 0, ...
        'El driver no esta Ready: %s. Conecta el UR3 desde RoboDK y usa Get Position.', mensaje);
end

function restaurarSimulador(RDK, robot, q)
    try
        robot.setJoints(q);          % No ordena un movimiento al UR real.
        RDK.Render(true);
    catch
    end
end

function modoSeguro(RDK)
    try
        RDK.setRunMode(1);           % No dejar activa la ejecucion real.
        RDK.Render(true);
    catch
    end
end
