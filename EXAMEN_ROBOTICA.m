clear;
clc;
close all;

%% 1. CONEXION CON ROBODK

assert(exist('Robolink', 'class') == 8, ...
    'Agrega la carpeta API/Matlab de RoboDK al path de MATLAB.');

RDK = Robolink;

% Cambiar si el nombre de tu robot en la estacion es diferente.
nombreRobot = 'Motoman MH6';

robot = RDK.Item(nombreRobot, 2);

if ~robot.Valid()
    robot = RDK.ItemUserPick('Selecciona el Yaskawa Motoman MH6', 2);
end

assert(robot.Valid(), 'No se selecciono un robot valido.');

fprintf('Robot seleccionado: %s\n', robot.Name());

% Lectura de la configuracion actual de la estacion.
qActual_deg = double(robot.Joints());
qActual_deg = qActual_deg(:).';

assert(numel(qActual_deg) == 6, ...
    'Este programa requiere un robot de exactamente 6 articulaciones.');
assert(all(isfinite(qActual_deg)), ...
    'La lectura articular contiene valores no validos.');

qActual_rad = deg2rad(qActual_deg);

disp('Articulaciones actuales [grados]:');
disp(qActual_deg);


[T_DH, A] = CD_MH6(qActual_rad);

% SolveFK devuelve la brida respecto a la base del robot.
T_RDK = FK_RoboDK_m(robot, qActual_deg);

disp('CD original DH: matriz T06 [traslacion en metros]:');
disp(T_DH);

disp('CD de RoboDK [traslacion en metros]:');
disp(T_RDK);



deltaZ = T_RDK(3,4) - T_DH(3,4);

T_compensacion = eye(4);
T_compensacion(3,4) = deltaZ;

fprintf('\nDesfase firmado z_RoboDK - z_DH: %.6f mm\n', ...
    deltaZ * 1000);
fprintf('Magnitud del desfase: %.6f mm\n', abs(deltaZ) * 1000);

pasoPrueba_deg = 10;

Qprueba_deg = [
    qActual_deg
    repmat(qActual_deg, 6, 1) + pasoPrueba_deg * eye(6)
    repmat(qActual_deg, 6, 1) - pasoPrueba_deg * eye(6)
];

nPruebas = size(Qprueba_deg, 1);

diferencias_mm = zeros(nPruebas, 3);
errorPos_mm = zeros(nPruebas, 1);
errorOri_deg = zeros(nPruebas, 1);

for k = 1:nPruebas
    TDH_k = CD_MH6(deg2rad(Qprueba_deg(k,:)));
    TRDK_k = FK_RoboDK_m(robot, Qprueba_deg(k,:));

    diferencias_mm(k,:) = ...
        1000 * (TRDK_k(1:3,4) - TDH_k(1:3,4)).';

    Tcorr_k = T_compensacion * TDH_k;

    errorPos_mm(k) = ...
        1000 * norm(TRDK_k(1:3,4) - Tcorr_k(1:3,4));

    errorOri_deg(k) = errorRotacionGrados( ...
        Tcorr_k(1:3,1:3), TRDK_k(1:3,1:3));
end

resultados = table( ...
    (1:nPruebas).', ...
    diferencias_mm(:,1), ...
    diferencias_mm(:,2), ...
    diferencias_mm(:,3), ...
    errorPos_mm, ...
    errorOri_deg, ...
    'VariableNames', { ...
        'Prueba', 'DeltaX_mm', 'DeltaY_mm', 'DeltaZ_mm', ...
        'ErrorCompensado_mm', 'ErrorOrientacion_deg'});

disp(' ');
disp('Verificacion de la compensacion:');
disp(resultados);

% Tolerancias para comparar modelos geometricos nominales.
tolPos_mm = 5;
tolOri_deg = 25;

maxErrorPos = max(errorPos_mm);
maxErrorOri = max(errorOri_deg);

fprintf('Error maximo de posicion compensada: %.9f mm\n', ...
    maxErrorPos);
fprintf('Error maximo de orientacion: %.9f grados\n', ...
    maxErrorOri);

if maxErrorPos > tolPos_mm || maxErrorOri > tolOri_deg
    error(['No se verifica una compensacion.']);
end

fprintf('\nCompensacion constante en Z verificada en %d poses.\n', ...
    nPruebas);


T06 = T_compensacion * T_DH;

x = T06(1,4);
y = T06(2,4);
z = T06(3,4);

R = T06(1:3,1:3);

rpy_deg = rotacionARPY(R);

rx = rpy_deg(1);  
ry = rpy_deg(2);  
rz = rpy_deg(3);  

quat = rotacionACuaternion(R);  % [w x y z]


disp('Matriz T06 compensada [traslacion en metros]:');
disp(T06);

fprintf('Posicion [m]:  X = %.9f, Y = %.9f, Z = %.9f\n', x, y, z);
fprintf('Posicion [mm]: X = %.6f, Y = %.6f, Z = %.6f\n', ...
    x*1000, y*1000, z*1000);

fprintf('RPY [grados]: roll = %.6f, pitch = %.6f, yaw = %.6f\n', ...
    rx, ry, rz);

disp('Matriz de rotacion:');
disp(R);

disp('Cuaternion [w x y z]:');
disp(quat);

comparacion = table( ...
    1000*T_DH(1:3,4), ...
    1000*T06(1:3,4), ...
    1000*T_RDK(1:3,4), ...
    'VariableNames', {'DH_original_mm', 'DH_compensada_mm', 'RoboDK_mm'}, ...
    'RowNames', {'X', 'Y', 'Z'});

disp('Comparacion de posicion para las articulaciones actuales:');
disp(comparacion);

fprintf('Compensacion aplicada: z_corregida = z_DH + (%.9f) m\n', ...
    deltaZ);
fprintf('Forma equivalente: d1_corregido = %.9f m\n', ...
    0.450 + deltaZ);


T_base_marco = double(robot.PoseFrame());
T_brida_TCP = double(robot.PoseTool());

T_base_marco(1:3,4) = T_base_marco(1:3,4)/1000;
T_brida_TCP(1:3,4) = T_brida_TCP(1:3,4)/1000;

T_marco_TCP = T_base_marco \ (T06 * T_brida_TCP);

disp('Pose del TCP respecto al marco activo [traslacion en metros]:');
disp(T_marco_TCP);

%% FUNCIONES LOCALES

function [T06, A] = CD_MH6(q)
    q = q(:).';

    assert(numel(q) == 6 && all(isfinite(q)), ...
        'q debe contener seis valores articulares finitos.');

    theta = [
        q(1), ...
        q(2)-pi/2, ...
        q(3), ...
        q(4), ...
        q(5)-pi/2, ...
        q(6)
    ];

    a = [0.150, 0.614, 0.155, 0, 0, 0];
    d = [0.450, 0, 0, -0.640, 0, 0.095];
    alpha = [-pi/2, pi, -pi/2, pi/2, pi/2, 0];

    T06 = eye(4);
    A = zeros(4,4,6);

    for i = 1:6
        A(:,:,i) = matrizDH(theta(i), a(i), d(i), alpha(i));
        T06 = T06 * A(:,:,i);
    end
end

function A = matrizDH(theta, a, d, alpha)
    % Matriz de Denavit-Hartenberg ESTANDAR.

    ct = cos(theta);
    st = sin(theta);
    ca = cos(alpha);
    sa = sin(alpha);

    A = [
        ct, -st*ca,  st*sa, a*ct
        st,  ct*ca, -ct*sa, a*st
         0,     sa,     ca,    d
         0,      0,      0,    1
    ];
end

function T = FK_RoboDK_m(robot, q_deg)

    T = double(robot.SolveFK(q_deg));

    assert(isequal(size(T), [4 4]) && all(isfinite(T(:))), ...
        'RoboDK no devolvio una matriz de pose valida.');

    T(1:3,4) = T(1:3,4)/1000;
end

function err_deg = errorRotacionGrados(R1, R2)
    % Distancia angular entre dos orientaciones.
    Re = R1.' * R2;

    s = 0.5 * norm([
        Re(3,2)-Re(2,3)
        Re(1,3)-Re(3,1)
        Re(2,1)-Re(1,2)
    ]);

    c = (trace(Re)-1)/2;
    c = max(-1, min(1, c));

    err_deg = rad2deg(atan2(s, c));
end

function rpy_deg = rotacionARPY(R)
    % R = Rz(yaw)*Ry(pitch)*Rx(roll).

    cPitch = hypot(R(1,1), R(2,1));
    pitch = atan2(-R(3,1), cPitch);

    if cPitch > 1e-10
        roll = atan2(R(3,2), R(3,3));
        yaw = atan2(R(2,1), R(1,1));
    else
        % En singularidad RPY se fija roll=0.
        roll = 0;
        yaw = atan2(-R(1,2), R(2,2));
    end

    rpy_deg = rad2deg([roll, pitch, yaw]);
end

function quat = rotacionACuaternion(R)
    % Cuaternion [w x y z], sin requerir rotm2quat.

    tr = trace(R);

    if tr > 0
        s = 2*sqrt(tr+1);
        quat = [ ...
            s/4, ...
            (R(3,2)-R(2,3))/s, ...
            (R(1,3)-R(3,1))/s, ...
            (R(2,1)-R(1,2))/s];

    elseif R(1,1) >= R(2,2) && R(1,1) >= R(3,3)
        s = 2*sqrt(1+R(1,1)-R(2,2)-R(3,3));
        quat = [ ...
            (R(3,2)-R(2,3))/s, ...
            s/4, ...
            (R(1,2)+R(2,1))/s, ...
            (R(1,3)+R(3,1))/s];

    elseif R(2,2) >= R(3,3)
        s = 2*sqrt(1+R(2,2)-R(1,1)-R(3,3));
        quat = [ ...
            (R(1,3)-R(3,1))/s, ...
            (R(1,2)+R(2,1))/s, ...
            s/4, ...
            (R(2,3)+R(3,2))/s];

    else
        s = 2*sqrt(1+R(3,3)-R(1,1)-R(2,2));
        quat = [ ...
            (R(2,1)-R(1,2))/s, ...
            (R(1,3)+R(3,1))/s, ...
            (R(2,3)+R(3,2))/s, ...
            s/4];
    end

    quat = quat/norm(quat);

    if quat(1) < 0
        quat = -quat;
    end
end