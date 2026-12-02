function ur3_circulo(modo)

    if nargin < 1
        modo = 'simular';
    end
    modo = validatestring(modo, {'montar', 'simular', 'real'});
    cfg = configuracion();
    assert(exist('Robolink', 'class') == 8 || exist('Robolink', 'file') == 2, ...
        'Agrega la carpeta Matlab de la API RoboDK al path.');

    RDK = Robolink();
    RDK.setRunMode(1);               % Misma arquitectura que tus ejemplos.
    terminar = onCleanup(@() modoSeguro(RDK)); 
    robot = obtenerRobot(RDK, cfg, strcmp(modo, 'real'));
    robot.setPoseFrame(eye(4));       % Referencia expresada en la base UR3.
    robot.setPoseTool(cfg.TCP);       % TCP expresado respecto a la brida.
    robot.setSpeed(cfg.velocidad, cfg.velArt, cfg.aceleracion, cfg.acelArt);
    robot.setRounding(0);            % Mismos segmentos en simulacion y real.
    RDK.setCollisionActive(1);

    [poses, puntos] = trayectoria(cfg);
    fprintf(' %s\n', upper(modo));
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
        conectarReal(robot, cfg);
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
        robot.setSpeed(cfg.velocidad, cfg.velArt, cfg.aceleracion, cfg.acelArt);
        robot.setRounding(0);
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
    cfg.ipRobot = '192.168.3.76';    % Destino del driver: controlador UR3.
    cfg.ipAntena = '192.168.3.176';  % Informativo: enlace, no destino robot.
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
    % AddCurve recibe una referencia de objeto, no un frame de robot.
    % Crear primero sin referencia y despues situar la curva en la base.
    puntos = double(puntos);
    assert(size(puntos, 1) == 3 && size(puntos, 2) >= 2 && ...
        all(isfinite(puntos(:))), 'La guia requiere puntos XYZ de tamano 3xN.');
    normales = repmat([0; 0; 1], 1, size(puntos, 2));
    curva = [puntos; normales];      % 6xN: XYZ y normal, sin proyeccion.
    guia = [];
    try
        objetos = RDK.ItemList(5);
        for k = 1:numel(objetos)
            if strcmp(objetos{k}.Name(), 'CIRCULO_GUIA')
                objetos{k}.Delete();
            end
        end
        guia = RDK.AddCurve(curva, 0, false, 0);
        if ~guia.Valid()
            warning('UR3Circulo:GuiaVisual', ...
                ['RoboDK no pudo crear la guia visual. Se continua con ' ...
                 'la comprobacion de trayectoria y colisiones.']);
            return;
        end
        padre = robot.Parent();
        guia.setParent(padre);
        guia.setPose(padre.PoseAbs() \ robot.PoseAbs());
        guia.setName('CIRCULO_GUIA');
    catch ME
        % Solo la guia es opcional. Los errores de trayectoria NO se omiten.
        try
            if ~isempty(guia) && guia.Valid()
                guia.Delete();
            end
        catch
        end
        warning('UR3Circulo:GuiaVisual', ...
            'Guia visual omitida: %s. La validacion del recorrido sigue activa.', ME.message);
    end
end

function qAprox = verificar(RDK, robot, poses, qInicio, cfg)
    restaurar = onCleanup(@() restaurarSimulador(RDK, robot, qInicio)); %#ok<NASGU>
    RDK.Render(false);
    Hbrida = poses(:, :, 1) / cfg.TCP;
    % Una sola semilla puede elegir una rama que no permita cerrar el circulo.
    semillas = qInicio;
    for hombro = [-180, -90, 0, 90, 180]
        for codo = [-110, 110]
            for muneca = [-90, 90]
                semillas(end + 1, :) = [hombro, -70, codo, -90, muneca, 0]; %#ok<AGROW>
            end
        end
    end
    candidatas = zeros(0, 6);
    for i = 1:size(semillas, 1)
        q = robot.SolveIK(Hbrida, semillas(i, :));
        if numel(q) ~= 6 || any(~isfinite(q(:)))
            continue;
        end
        q = q(:)';
        if ~poseCoincide(robot, q, Hbrida)
            continue;
        end
        if isempty(candidatas) || all(max(abs(candidatas - q), [], 2) > 0.1)
            candidatas(end + 1, :) = q; %#ok<AGROW>
        end
    end
    assert(~isempty(candidatas), ...
        'Aproximacion inalcanzable: ajusta centro, radio, altura o TCP.');
    [~, orden] = sort(sum((candidatas - qInicio).^2, 2));
    candidatas = candidatas(orden, :);
    diagnostico = fullfile(tempdir, 'diagnostico_ur3_circulo.txt');
    fid = fopen(diagnostico, 'w');
    cerrar = onCleanup(@() cerrarInforme(fid)); 
    for i = 1:size(candidatas, 1)
        qAprox = candidatas(i, :);
        robot.setJoints(qInicio);
        tramo = 1;
        resultado = robot.MoveJ_Test(qInicio, qAprox, cfg.pasoPrueba);
        q = qAprox; % Destino explicito; no depender del estado visual del test.
        if resultado == 0
            for k = 2:size(poses, 3)
                tramo = k;
                robot.setJoints(q);
                resultado = robot.MoveL_Test(q, poses(:, :, k), cfg.pasoPrueba);
                if resultado ~= 0
                    break;
                end
                Hfin = poses(:, :, k) / cfg.TCP;
                qFin = robot.SimulatorJoints();
                % Comprobar que la API dejo realmente el robot en el destino.
                % Si no lo hizo, resolver explicitamente desde la rama actual.
                if ~poseCoincide(robot, qFin, Hfin)
                    qFin = robot.SolveIK(Hfin, q);
                end
                if ~poseCoincide(robot, qFin, Hfin)
                    resultado = -10;
                    break;
                end
                qFin = qFin(:)';
                if max(abs(qFin - q)) > 30
                    resultado = -11; % Salto articular: descartar esta rama.
                    break;
                end
                q = qFin;
            end
        end
        fprintf('Configuracion %d/%d: tramo %d, codigo %d.\n', ...
            i, size(candidatas, 1), tramo, resultado);
        if fid >= 0
            fprintf(fid, 'Configuracion %d: qAprox=%s; tramo=%d; codigo=%d\n', ...
                i, mat2str(qAprox, 6), tramo, resultado);
        end
        if resultado == 0
            fprintf('Configuracion aceptada para el recorrido completo.\n');
            return;
        end
    end
    error('UR3Circulo:Trayectoria', ...
        ['Ninguna de las %d configuraciones probo el recorrido completo. ' ...
         'No se enviaron movimientos. Diagnostico: %s. ' ...
         'Codigos: positivo=colision; -1=lineal imposible; -2=inalcanzable; ' ...
         '-10=destino inconsistente; -11=salto articular.'], ...
         size(candidatas, 1), diagnostico);
end

function coincide = poseCoincide(robot, q, H)
    coincide = false;
    if numel(q) ~= 6 || any(~isfinite(q(:)))
        return;
    end
    F = robot.SolveFK(q(:)');
    coincide = norm(F(1:3, 4) - H(1:3, 4)) < 0.1 && ...
        norm(F(1:3, 1:3) - H(1:3, 1:3), 'fro') < 1e-3;
end

function cerrarInforme(fid)
    if fid >= 0
        fclose(fid);
    end
end

function conectarReal(robot, cfg)
    fprintf('UR3: %s; enlace inalambrico/antena: %s.\n', cfg.ipRobot, cfg.ipAntena);
    [ipActual, puerto, ruta, usuario, clave] = robot.ConnectionParams();
    [estado, ~] = robot.ConnectedState();
    if estado == 0 && ~strcmp(strtrim(ipActual), cfg.ipRobot)
        error('UR3Circulo:OtroRobot', ...
            ['Hay un driver Ready configurado para otra IP (%s). ' ...
             'Desconectalo en RoboDK antes de conectar a %s.'], ipActual, cfg.ipRobot);
    end
    if estado ~= 0
        % Conservar puerto, driver y demas ajustes de RoboDK.
        % La IP de la antena no se usa como gateway ni destino TCP.
        robot.setConnectionParams(cfg.ipRobot, puerto, ruta, usuario, clave);
        fprintf('Conectando al controlador %s mediante RoboDK...\n', cfg.ipRobot);
        conectado = robot.Connect(cfg.ipRobot);
        [estado, mensaje] = robot.ConnectedState();
        if conectado ~= 1 || estado ~= 0
            error('UR3Circulo:Conexion', ...
                ['No se logro Ready con %s: %s. Revisa el enlace Wi-Fi, ' ...
                 'el driver en RoboDK y la conexion de retorno UR3 -> PC. ' ...
                 'No se han enviado movimientos.'], cfg.ipRobot, mensaje);
        end
    end
    comprobarConexion(robot);
    fprintf('Driver Ready. Leyendo articulaciones del UR3 real.\n');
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

