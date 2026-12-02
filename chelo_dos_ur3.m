function chelo_dos_ur3(modo)
% CHELO_DOS_UR3 - revision 8. Estacion IBERO original, sin marcador.
%   chelo_dos_ur3('montar'): colocar chelo vertical sin mover los robots.
%   chelo_dos_ur3('analizar'): consultar bases y asignacion de tareas.
%   chelo_dos_ur3('simular'): comprobar IK/colisiones y ejecutar MoveJ/Busy.
%
% Se carga una copia NUEVA del RDK original al abrir la conexion persistente.
% Se conservan orientaciones y altura; separacion configurable de 1100 mm.
% UR3 = arco, delante de la cara de cuerdas. UR3_2 = capotrasto.
% El chelo queda vertical, centrado entre las bases, sin escala ni inclinacion.
% La altura del chelo es un parametro propuesto, no una medida del laboratorio.
% Sin PointerMarker. Capotrasto en U con mordaza movil, generado por codigo.
% Es un concepto cinematico: no se simula fuerza ni deformacion de cuerdas.
%
% Archivos: Estacion2UR3_IBERO.rdk y carpeta modelos del proyecto anterior,
% con las cuatro piezas del chelo y arco.stl. No requiere dedo.stl.
% Conexion persistente / Joints / MoveJ / Busy basados en las guias IBERO.
% Se utiliza la cinematica del modelo cargado: SolveIK + comprobacion SolveFK.
% No se impone la igualdad con un DH externo de convenciones no verificadas.
% La estacion original no contiene mesas: no se valida ese entorno fisico.
% SOLO SIMULACION. Unidades RoboDK: mm y grados. No habilita modo real.

    if nargin < 1
        modo = 'simular';
    end
    assert(any(strcmp(modo, {'analizar', 'montar', 'simular'})), ...
        'Usa analizar, montar o simular.');

    cfg = configuracion();
    carpeta = fileparts(mfilename('fullpath'));
    [RDK, estacion, arco, dedo] = conectar(carpeta);
    RDK.setRunMode(1);
    fprintf('\nCHELO IBERO - revision 8 - SIMULACION\n');
    fprintf('Robots: %s / %s\n', arco.Name(), dedo.Name());

    if strcmp(modo, 'analizar')
        analizar(estacion, arco, dedo);
        return;
    end

    baseArco = arco.Parent();
    baseDedo = dedo.Parent();
    assert(baseArco.Type() == 3 && baseDedo.Type() == 3, ...
        'Cada robot debe permanecer unido al marco de su mesa.');

    % Separar simetricamente los marcos, sin cambiar su altura ni rotacion.
    assert(cfg.distanciaBases > 0, 'La separacion debe ser positiva.');
    BA = arco.PoseAbs();
    BD = dedo.PoseAbs();
    assert(abs(BA(3, 4) - BD(3, 4)) < 1, ...
        'Las bases del archivo no estan a la misma altura. No se modifican.');
    centro = (BA(1:3, 4) + BD(1:3, 4)) / 2;
    eje = BA(1:3, 4) - BD(1:3, 4);
    eje(3) = 0;
    eje = eje / norm(eje);
    nuevaA = BA;
    nuevaD = BD;
    nuevaA(1:2, 4) = centro(1:2) + cfg.distanciaBases * eje(1:2) / 2;
    nuevaD(1:2, 4) = centro(1:2) - cfg.distanciaBases * eje(1:2) / 2;
    baseArco.setPoseAbs(nuevaA / (baseArco.PoseAbs() \ BA));
    baseDedo.setPoseAbs(nuevaD / (baseDedo.PoseAbs() \ BD));
    BA = arco.PoseAbs();
    BD = dedo.PoseAbs();
    frente = BA(1:3, 4) - BD(1:3, 4);
    frente(3) = 0;
    assert(norm(frente) > 1, 'Las bases coinciden. Revisa la estacion original.');
    frente = frente / norm(frente);
    vertical = [0; 0; 1];
    transversal = cross(frente, vertical);
    cfg.separacion = norm(BA(1:2, 4) - BD(1:2, 4));
    cfg.zBases = centro(3);

    % setPoseFrame requiere ITEM_TYPE_FRAME (3), no ITEM_TYPE_STATION (1).
    % Marco absoluto comun; no modifica las bases ni la referencia del chelo.
    marcoMundo = buscar(estacion, 'IBERO_MUNDO', 3);
    if isempty(marcoMundo)
        marcoMundo = RDK.AddFrame('IBERO_MUNDO', estacion);
    end
    assert(marcoMundo.Valid() && marcoMundo.Type() == 3, ...
        'No se pudo crear el marco comun IBERO_MUNDO.');
    marcoMundo.setPoseAbs(eye(4));
    arco.setPoseFrame(marcoMundo);
    dedo.setPoseFrame(marcoMundo);

    marcoChelo = buscar(estacion, 'CHELO_REFERENCIA', 3);
    if isempty(marcoChelo)
        marcoChelo = RDK.AddFrame('CHELO_REFERENCIA', estacion);
    end
    % +Y del chelo apunta al brazo del arco; +Z permanece vertical.
    % El origen transversal del instrumento coincide con el punto medio.
    Hchelo = eye(4);
    Hchelo(1:3, 1:3) = [transversal, frente, vertical];
    Hchelo(1:3, 4) = centro + [0; 0; cfg.zOrigenChelo];
    marcoChelo.setPoseAbs(Hchelo);

    nombres = {'chelo_cuerpo.stl', 'chelo_diapason.stl', ...
        'chelo_cuerdas.stl', 'chelo_detalles.stl'};
    colores = {[0.55, 0.22, 0.06, 1], [0.08, 0.08, 0.08, 1], ...
        [0.8, 0.8, 0.8, 1], [0.3, 0.15, 0.05, 1]};
    piezas = cell(1, 4);
    for i = 1:4
        nombre = ['IBERO_', nombres{i}(1:end-4)];
        piezas{i} = buscar(marcoChelo, nombre, 5);
        if isempty(piezas{i})
            piezas{i} = RDK.AddFile(localizar(carpeta, nombres{i}), marcoChelo);
            piezas{i}.setName(nombre);
        end
        piezas{i}.setPose(eye(4));
        piezas{i}.setColor(colores{i});
    end

    % AddFile bajo robot importa una herramienta, con geometria en la brida.
    % arco.stl fue definido en TCP: se traslada su malla UNA vez a la brida.
    tcpArco = trasl([0, 0, 100]);
    tcpDedo = trasl([0, 0, 100]);
    herramientaArco = herramienta(RDK, arco, carpeta, 'arco.stl', ...
        'IBERO_ARCO', tcpArco, tcpArco);
    [herramientaDedo, mordaza] = crearCapotrasto(RDK, dedo, tcpDedo);
    actualizarMordaza(dedo, tcpDedo, mordaza, 65);
    mesas = {}; % El RDK original no contiene geometria de mesas.
    configurarColisiones(RDK, arco, dedo, herramientaArco, ...
        herramientaDedo, piezas, mesas);
    colisionesMordaza(RDK, mordaza, herramientaDedo, arco, dedo, herramientaArco, piezas);
    [objetivoArco, objetivoCapo] = objetivos(Hchelo, cfg);
    crearObjetivo(RDK, marcoChelo, arco, 'OBJ_ARCO_PUENTE', Hchelo \ objetivoArco(:, :, 1));
    crearObjetivo(RDK, marcoChelo, dedo, 'OBJ_CAPO_MASTIL', Hchelo \ objetivoCapo(:, :, 1));
    RDK.Update();
    RDK.Render(true);

    fprintf('Bases a Z=%.1f mm; separacion entre ejes=%.1f mm.\n', ...
        cfg.zBases, cfg.separacion);
    fprintf('Chelo VERTICAL, centrado en X=%.1f Y=%.1f mm.\n', centro(1), centro(2));
    fprintf('Frente/cuerdas hacia %s (arco). %s lleva el capotrasto con mordaza movil.\n', ...
        arco.Name(), dedo.Name());
    if isempty(mesas)
        fprintf(['ATENCION: sin mesas modeladas. La comprobacion no incluye\n', ...
            'tableros, patas, ruedas ni accesorios reales.\n']);
    end
    if strcmp(modo, 'montar')
        fprintf(['Montaje: las herramientas siguen unidas a sus bridas actuales.\n', ...
            'El arco llega a la zona del puente solo al ejecutar una trayectoria valida.\n', ...
            'Objetivo arco: z local=440 mm; capotrasto: mastil por encima del cuerpo.\n']);
        return;
    end

    % Comprobacion interna FK -> IK -> FK del modelo que realmente se cargo.
    validarModelo(arco);
    validarModelo(dedo);
    qInicialA = arco.Joints();
    qInicialD = dedo.Joints();
    qInicialA = qInicialA(:);
    qInicialD = qInicialD(:);
    [HA, HD, dt, aperturas] = objetivos(Hchelo, cfg);
    B1 = arco.PoseAbs();
    B2 = dedo.PoseAbs();
    for k = 1:size(HA, 3)
        HA(:, :, k) = B1 \ HA(:, :, k) / tcpArco;
        HD(:, :, k) = B2 \ HD(:, :, k) / tcpDedo;
    end

    fid = fopen(fullfile(carpeta, 'diagnostico_chelo_ibero.txt'), 'w');
    assert(fid >= 0, 'No se pudo abrir el archivo de diagnostico.');
    cerrarLog = onCleanup(@() fclose(fid)); %#ok<NASGU>
    restaurarVista = onCleanup(@() RDK.Render(true)); %#ok<NASGU>
    fprintf(fid, 'Bases: misma cota %.3f, separacion %.3f mm.\n', ...
        cfg.zBases, cfg.separacion);
    fprintf(fid, 'Tableros proxy modelados: %d; no hay modelo de patas/ruedas.\n', ...
        numel(mesas));
    RDK.Render(false);
    semillasA = candidatos(arco, HA(:, :, 1), qInicialA);
    semillasD = candidatos(dedo, HD(:, :, 1), qInicialD);
    n = size(HA, 3);
    QA = zeros(6, n);
    QD = zeros(6, n);
    encontrada = false;
    intento = 0;

    for ia = 1:size(semillasA, 2)
        for id = 1:size(semillasD, 2)
            intento = intento + 1;
            fprintf('Probando configuracion %d/%d...\n', intento, ...
                size(semillasA, 2) * size(semillasD, 2));
            anteriorA = qInicialA;
            anteriorD = qInicialD;
            correcta = true;
            aperturaAnterior = 65;
            for k = 1:n
                if k == 1
                    qa = semillasA(:, ia);
                    qd = semillasD(:, id);
                else
                    qa = resolver(arco, HA(:, :, k), anteriorA);
                    qd = resolver(dedo, HD(:, :, k), anteriorD);
                    if isempty(qa) || isempty(qd)
                        fprintf(fid, 'Intento %d: IK/continuidad falla en %d.\n', intento, k);
                        correcta = false;
                        break;
                    end
                end
                % Incluye aproximacion desde la postura actual al primer punto.
                if ~comprobarTramo(RDK, arco, dedo, anteriorA, anteriorD, ...
                        qa, qd, cfg.pasoColision, fid, intento, k, ...
                        mordaza, tcpDedo, aperturaAnterior, aperturas(k))
                    correcta = false;
                    break;
                end
                QA(:, k) = qa;
                QD(:, k) = qd;
                anteriorA = qa;
                anteriorD = qd;
                aperturaAnterior = aperturas(k);
                if mod(k, cfg.muestrasNota) == 0
                    fprintf('  Nota %d/%d comprobada.\n', ...
                        k / cfg.muestrasNota, numel(cfg.semitonos));
                end
            end
            if correcta
                encontrada = true;
                break;
            end
        end
        if encontrada
            break;
        end
    end

    if ~encontrada
        RDK.Render(true);
        error('Chelo:SinTrayectoria', ['No se encontro una trayectoria sin colision. ', ...
            'La postura problematica queda visible. Revisa diagnostico_chelo_ibero.txt.']);
    end
    save(fullfile(carpeta, 'trayectoria_chelo_ibero.mat'), 'QA', 'QD', 'dt', 'cfg', 'aperturas');
    fprintf(fid, 'Aceptada configuracion %d; %d objetivos.\n', intento, n);
    arco.setJoints(qInicialA);
    dedo.setJoints(qInicialD);
    actualizarMordaza(dedo, tcpDedo, mordaza, 65);
    RDK.Update();
    RDK.Render(true);

    % Arquitectura de las guias: lectura -> MoveJ no bloqueante -> Busy.
    % Es coordinacion por barreras, no sincronizacion exacta de controladores.
    arco.setSpeed(30, cfg.velocidadArticular, 100, 30);
    dedo.setSpeed(30, cfg.velocidadArticular, 100, 30);
    for k = 1:n
        actualizarMordaza(dedo, tcpDedo, mordaza, aperturas(k));
        arco.MoveJ(QA(:, k), false);
        dedo.MoveJ(QD(:, k), false);
        reloj = tic;
        while true
            actualizarMordaza(dedo, tcpDedo, mordaza, aperturas(k));
            ocupadoA = arco.Busy();
            ocupadoD = dedo.Busy();
            if ~(ocupadoA || ocupadoD)
                break;
            end
            if RDK.Collisions() > 0 || toc(reloj) > cfg.timeoutMovimiento
                arco.Stop();
                dedo.Stop();
                error('Colision durante MoveJ o tiempo de espera excedido.');
            end
            pause(0.02);
        end
        actualizarMordaza(dedo, tcpDedo, mordaza, aperturas(k));
        pause(max(0, dt - toc(reloj)));
    end
    fprintf('Fin de simulacion. Guarda la copia CHELO_IBERO_R8 desde RoboDK.\n');
end

function cfg = configuracion()
    cfg.distanciaBases = 1100; % +100 mm total: 50 mm hacia fuera por mesa.
    cfg.zOrigenChelo = -580; % mm respecto a la cota comun de las bases.
    % Ajusta solo la altura del instrumento; su eje siempre queda vertical.
    % Este valor NO es la altura medida del suelo o de un soporte real.
    cfg.semitonos = [0, 2, 4, 5, 7, 5, 4, 2, 0];
    cfg.duracionNota = 1.5;           % Minimo nominal; MoveJ puede tardar mas.
    cfg.muestrasNota = 38;
    cfg.pasoColision = 2;             % Muestreo articular por tramo, grados.
    cfg.velocidadArticular = 15;      % Grados/s para simulacion.
    cfg.timeoutMovimiento = 60;

end

function [RDK, estacion, arco, dedo] = conectar(carpeta)
    persistent enlace copia robot1 robot2

    if isempty(enlace)
        assert(exist('Robolink', 'class') == 8, 'Agrega la API MATLAB al path.');
        enlace = Robolink();
        enlace.setRunMode(1);
        % Mismo patron que Conexion_RoboDK_Matlab.m, sin usar path como variable.
        biblioteca = enlace.getParam('PATH_LIBRARY'); %#ok<NASGU>
        enlace.ItemList();
    end
    if isempty(copia) || ~copia.Valid()
        % No reutilizar el montaje inclinado de revisiones anteriores.
        % AddFile carga del original: no se escribe ni se modifica ese archivo.
        copia = enlace.AddFile(localizar(carpeta, 'Estacion2UR3_IBERO.rdk'));
        copia.setName('CHELO_IBERO_R8');
        robot1 = buscar(copia, 'UR3', 2);
        robot2 = buscar(copia, 'UR3_2', 2);
    end
    assert(~isempty(robot1) && ~isempty(robot2), 'Faltan UR3 o UR3_2 en la copia IBERO.');
    assert(robot1.Valid() && robot2.Valid(), 'Robots no validos: ejecuta clear functions.');
    enlace.setActiveStation(copia);
    RDK = enlace;
    estacion = copia;
    arco = robot1;
    dedo = robot2;
end

function item = buscar(padre, nombre, tipo)
    item = [];
    hijos = padre.Childs();
    for i = 1:numel(hijos)
        if hijos{i}.Type() == tipo && strcmp(hijos{i}.Name(), nombre)
            item = hijos{i};
            return;
        end
        encontrado = buscar(hijos{i}, nombre, tipo);
        if ~isempty(encontrado)
            item = encontrado;
            return;
        end
    end
end

function archivo = localizar(carpeta, nombre)
    opciones = {fullfile(carpeta, nombre), fullfile(carpeta, 'UR3', nombre), ...
        fullfile(carpeta, 'UR3', 'UR3', nombre), fullfile(carpeta, 'modelos', nombre)};
    for i = 1:numel(opciones)
        if exist(opciones{i}, 'file') == 2
            archivo = opciones{i};
            return;
        end
    end
    error('Falta %s junto al .m, en UR3 o en modelos.', nombre);
end

function analizar(estacion, arco, dedo)
    A = arco.PoseAbs();
    B = dedo.PoseAbs();
    fprintf('Estacion de trabajo: %s\n', estacion.Name());
    fprintf('Base arco (%s): [%.3f %.3f %.3f] mm\n', arco.Name(), A(1:3, 4));
    fprintf('Base dedo (%s): [%.3f %.3f %.3f] mm\n', dedo.Name(), B(1:3, 4));
    fprintf('Separacion horizontal: %.3f mm; desnivel: %.3f mm.\n', ...
        norm(A(1:2, 4) - B(1:2, 4)), B(3, 4) - A(3, 4));
    fprintf(['El archivo original contiene solo 2 marcos y 2 robots, sin mesas.\n', ...
        'Sus bases originales son [0,0,0] y [1000,0,0], ambas sin giro.\n', ...
        'Si ya montaste la propuesta, las poses arriba son las de la copia.\n']);
end

function tool = herramienta(RDK, robot, carpeta, archivo, nombre, tcp, geometria)
    tool = buscar(robot, nombre, 4);
    if isempty(tool)
        tool = RDK.AddFile(localizar(carpeta, archivo), robot);
        assert(tool.Type() == 4, 'El archivo no fue importado como herramienta.');
        tool.setName(nombre);
        tool.setGeometryPose(geometria);
    end
    tool.setPoseTool(tcp);
    robot.setPoseTool(tool);
end

function crearObjetivo(RDK, marco, robot, nombre, pose)
    target = buscar(marco, nombre, 6);
    if isempty(target)
        target = RDK.AddTarget(nombre, marco, robot);
    end
    target.setAsCartesianTarget();
    target.setPose(pose);
end

function [tool, pad] = crearCapotrasto(RDK, robot, tcp)
    tool = buscar(robot, 'IBERO_CAPOTRASTO', 4);
    if isempty(tool)
        tool = robot.AddTool(tcp, 'IBERO_CAPOTRASTO');
        % Bastidor U: luz interior 64 mm, profundidad 95 mm, alto 20 mm.
        % Malla en TCP, trasladada a brida (TCP Z=100 mm).
        V = [caja([-42, -10, -8], [-32, 10, 95]), ...
            caja([32, -10, -8], [42, 10, 95]), ...
            caja([-42, -10, -8], [42, 10, 0]), ...
            caja([-7, -7, -100], [7, 7, -8])];
        V = V + tcp(1:3, 4);
        RDK.AddShape(V, tool, false);
        tool.setColor([0.18, 0.25, 0.32, 1]);
    end
    robot.setPoseTool(tool);
    pad = buscar(tool, 'CAPO_MORDAZA', 5);
    if isempty(pad)
        pad = RDK.AddShape(caja([-31, -8, 0], [31, 8, 6]));
        pad.setName('CAPO_MORDAZA');
        pad.setParent(tool);
        pad.setColor([0.15, 0.55, 0.85, 1]);
    end
end

function actualizarMordaza(robot, tcp, pad, apertura)
    % Pose mundial explicita: independiente de la convencion de hijos de tool.
    H = robot.PoseAbs() * robot.SolveFK(robot.Joints()) * tcp;
    pad.setPoseAbs(H * trasl([0, 0, apertura]));
end

function colisionesMordaza(RDK, pad, cap, arco, dedo, toolArco, piezas)
    % Contacto con guias laterales y cuerdas previsto; NO excluir mastil/cuerpo.
    RDK.setCollisionActivePair(0, pad, cap);
    RDK.setCollisionActivePair(1, pad, toolArco);
    for j = 0:6
        RDK.setCollisionActivePair(1, pad, arco, 0, j);
        RDK.setCollisionActivePair(1, pad, dedo, 0, j);
    end
    for j = 1:numel(piezas)
        RDK.setCollisionActivePair(double(j ~= 3), pad, piezas{j});
    end
end

function V = caja(lo, hi)
    v = [lo(1),lo(2),lo(3); hi(1),lo(2),lo(3); hi(1),hi(2),lo(3); ...
        lo(1),hi(2),lo(3); lo(1),lo(2),hi(3); hi(1),lo(2),hi(3); ...
        hi(1),hi(2),hi(3); lo(1),hi(2),hi(3)];
    f = [1,3,2;1,4,3;5,6,7;5,7,8;1,2,6;1,6,5;2,3,7;2,7,6; ...
        3,4,8;3,8,7;4,1,5;4,5,8];
    V = v(reshape(f', [], 1), :)';
end

function configurarColisiones(RDK, a, b, ta, tb, piezas, mesas)
    RDK.setCollisionActive(1);
    RDK.setCollisionActivePair(1, ta, tb);
    for k = 0:6
        for j = 0:6
            RDK.setCollisionActivePair(1, a, b, k, j);
        end
        RDK.setCollisionActivePair(double(k ~= 6), ta, a, 0, k);
        RDK.setCollisionActivePair(double(k ~= 6), tb, b, 0, k);
        RDK.setCollisionActivePair(1, ta, b, 0, k);
        RDK.setCollisionActivePair(1, tb, a, 0, k);
        for i = 1:numel(piezas)
            RDK.setCollisionActivePair(1, a, piezas{i}, k, 0);
            RDK.setCollisionActivePair(1, b, piezas{i}, k, 0);
        end
        for i = 1:numel(mesas)
            % Solo se excluye la base atornillada a SU tablero (contacto).
            RDK.setCollisionActivePair(double(~(i == 1 && k == 0)), a, mesas{i}, k, 0);
            RDK.setCollisionActivePair(double(~(i == 2 && k == 0)), b, mesas{i}, k, 0);
        end
    end
    for i = 1:numel(piezas)
        RDK.setCollisionActivePair(double(i ~= 3), ta, piezas{i});
        RDK.setCollisionActivePair(double(i ~= 3), tb, piezas{i});
    end
    for i = 1:numel(mesas)
        RDK.setCollisionActivePair(1, ta, mesas{i});
        RDK.setCollisionActivePair(1, tb, mesas{i});
        for j = 1:numel(piezas)
            RDK.setCollisionActivePair(1, mesas{i}, piezas{j});
        end
    end
    if numel(mesas) == 2
        RDK.setCollisionActivePair(1, mesas{1}, mesas{2});
    end
end

function [HA, HD, dt, aperturas] = objetivos(C, cfg)
    N = cfg.muestrasNota;
    dt = cfg.duracionNota / N;
    HA = zeros(4, 4, N * numel(cfg.semitonos));
    HD = HA;
    aperturas = zeros(1, size(HA, 3));
    anterior = 1100 - 690 * (1 - 2 ^ (-2 / 12));
    k = 0;
    for n = 1:numel(cfg.semitonos)
        semitono = cfg.semitonos(n);
        nuevo = 1100 - 690 * (1 - 2 ^ (-max(semitono, 2) / 12));
        for j = 1:N
            k = k + 1;
            u = (j - 1) / (N - 1);
            f = min(u / 0.30, 1);
            mov = max(0, min((f - 0.2) / 0.6, 1));
            z = anterior + (nuevo - anterior) * suave(mov);
            % Capotrasto por detras: TCP a y=40, bastidor alrededor del mastil.
            % Se abre la mordaza antes de desplazar; se cierra al terminar.
            pf = [0, 40, z];
            gap = 15;
            if f >= 0.8 && semitono ~= 0
                gap = 15 * (1 - suave((f - 0.8) / 0.2));
            elseif f < 0.2 && n > 1 && cfg.semitonos(n - 1) ~= 0
                gap = 15 * suave(f / 0.2);
            end
            aperturas(k) = 115 - 30 * (z - 410) / 690 - 40 + gap;
            v = max(0, min((u - 0.30) / 0.70, 1));
            x = 120 + (-1) ^ (n - 1) * (-40 + 80 * suave(v));
            pa = [x, 115 - 30 * 30 / 690 + 8 * (1 - suave(f)), 440];
            HA(:, :, k) = C * trasl(pa) * rotX(pi / 2);
            HD(:, :, k) = C * trasl(pf) * rotX(-pi / 2);
        end
        anterior = nuevo;
    end
end

function Q = candidatos(robot, H, actual)
    semillas = actual;
    for q1 = [-180, -90, 0, 90, 180]
        for q3 = [-110, 110]
            for q5 = [-90, 90]
                semillas(:, end + 1) = [q1; -90; q3; -90; q5; 0]; %#ok<AGROW>
            end
        end
    end
    Q = [];
    for i = 1:size(semillas, 2)
        q = robot.SolveIK(H, semillas(:, i));
        if numel(q) < 6
            continue;
        end
        q = limitar(robot, q(1:6), actual);
        if isempty(q)
            continue;
        end
        F = robot.SolveFK(q);
        if norm(F - H, 'fro') < 0.05
            Q(:, end + 1) = q; %#ok<AGROW>
        end
    end
    assert(~isempty(Q), ['Sin alcance inicial para %s con las bases originales. ', ...
        'No se moveran las bases ni se inclinara el chelo automaticamente.'], robot.Name());
    Q = unique(round(Q' * 1e6) / 1e6, 'rows')';
    [~, orden] = sort(sum((Q - actual) .^ 2, 1));
    Q = Q(:, orden);
end

function q = resolver(robot, H, anterior)
    q = robot.SolveIK(H, anterior);
    if numel(q) < 6
        q = [];
        return;
    end
    q = limitar(robot, q(1:6), anterior);
    if isempty(q)
        return;
    end
    F = robot.SolveFK(q);
    if max(abs(q - anterior)) > 12 || norm(F - H, 'fro') > 0.05
        q = [];
    end
end

function q = limitar(robot, q, anterior)
    q = q(:);
    [inferior, superior] = robot.JointLimits();
    kmin = ceil((inferior(:) - q) / 360);
    kmax = floor((superior(:) - q) / 360);
    if any(kmin > kmax)
        q = [];
        return;
    end
    q = q + 360 * min(kmax, max(kmin, round((anterior - q) / 360)));
end

function ok = comprobarTramo(RDK, a, b, qa0, qb0, qa1, qb1, paso, fid, intento, k, ...
        mordaza, tcp, apertura0, apertura1)
    pasos = max(1, ceil(max(abs([qa1 - qa0; qb1 - qb0])) / paso));
    ok = true;
    % Muestreo de progresion conjunta. No prueba continuidad exacta ni todas
    % las combinaciones de tiempos posibles de dos controladores reales.
    for j = 0:pasos
        f = j / pasos;
        a.setJoints(qa0 + f * (qa1 - qa0));
        b.setJoints(qb0 + f * (qb1 - qb0));
        actualizarMordaza(b, tcp, mordaza, apertura0 + f * (apertura1 - apertura0));
        RDK.Update();
        if RDK.Collisions() > 0
            items = RDK.CollisionItems();
            fprintf(fid, 'Intento %d, objetivo %d, interpolacion %.4f: ', intento, k, f);
            for i = 1:numel(items)
                fprintf(fid, '%s; ', items{i}.Name());
            end
            fprintf(fid, '\n');
            ok = false;
            return;
        end
    end
end

function validarModelo(robot)
    q = robot.Joints();
    H = robot.SolveFK(q);
    assert(isequal(size(H), [4, 4]) && all(isfinite(H(:))), ...
        'SolveFK no devolvio una pose valida para %s.', robot.Name());
    qi = robot.SolveIK(H, q);
    assert(numel(qi) >= 6, 'El modelo no resuelve su postura actual: %s.', robot.Name());
    F = robot.SolveFK(qi(1:6));
    assert(norm(F(1:3, 4) - H(1:3, 4)) < 0.1 && ...
        norm(F(1:3, 1:3) - H(1:3, 1:3), 'fro') < 1e-4, ...
        'Inconsistencia FK/IK del modelo cargado: %s.', robot.Name());
end

function y = suave(x)
    y = x * x * (3 - 2 * x);
end

function H = trasl(p)
    H = eye(4);
    H(1:3, 4) = p(:);
end

function H = rotX(a)
    H = [1, 0, 0, 0; 0, cos(a), -sin(a), 0; ...
        0, sin(a), cos(a), 0; 0, 0, 0, 1];
end

function H = rotZ(a)
    H = [cos(a), -sin(a), 0, 0; sin(a), cos(a), 0, 0; ...
        0, 0, 1, 0; 0, 0, 0, 1];
end
