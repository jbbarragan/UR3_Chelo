
clear
clc
close all

q = [-pi/2 pi -pi/2 pi/2 pi/2 0];
[x,y,z,rx,ry,rz,R]=CD_UR3(q);
X=[x,y,z];
ori=[rx,ry,rz];
quat = rotm2quat(R);

% Mostrar resultados
disp('Cinemática Directa x y z [m] = ');
disp(X);

disp('Ángulos RxRyRz [°] = ');
disp(ori);

disp('Cuaterniones [w x y z] = ');
disp(quat);


%% EJEMPLO COMPLETO
clear; clc ; close all
% Cargar modelo del UR3
robot = loadrobot('yaskawaMotomanMH5', 'DataFormat', 'row', 'Gravity', [0 0 -9.81]);

% Mostrar estructura para encontrar el nombre del efector
showdetails(robot)

% Configuración de articulaciones de ejemplo
q = [0 -pi/2 -pi/2 0 pi/2 0];

% Obtener transformación del efector (ajusta el nombre del link)
T = getTransform(robot, q, 'tool0');  

% Extraer rotación y posición
R = T(1:3,1:3);
ry = T(1:3,4);

% Representaciones alternativas
ori = tform2eul(T, 'ZYX');
quat = rotm2quat(R);

% Mostrar resultados
disp('Matriz de rotación R = ');
disp(R);
disp('Posición p = ');
disp(ry);
disp('Ángulos RPY (rad) = ');
disp(ori);
disp('Cuaterniones [w x y z] = ');
disp(quat);

show(robot, q, 'Frames', 'off', 'Visuals', 'on');
title('UR3 en configuración dada');




%% Funciones
function [xrobot,yrobot,zrobot,rx,ry,rz,R]=CD_UR3(q)
q1=q(1); q2=q(2); q3=q(3); q4=q(4); q5=q(5); q6=q(6);
d1=0.1519;      d2=0;              d3=0;
d4=0.11235;     d5=0.08535;         d6=0.0819;
     
alp1=pi/2;      alp2=0;             alp3=0;
alp4=pi/2;      alp5=-pi/2;         alp6=0;
    
a1=0;           a2=-0.24365;        a3=-0.21325;
a4=0;           a5=0;               a6=0;

%  dh=[cos(theta)	-sin(theta)*cos(alpha)	sin(theta)*sin(alpha)	a*cos(theta)
%     sin(theta)  	cos(theta)*cos(alpha)  	-cos(theta)*sin(alpha)	a*sin(theta)
%     0	sin(alpha)	cos(alpha)	d
%     0	0	0	1];

dh1=[cos(q1)	-sin(q1)*cos(alp1)	sin(q1)*sin(alp1)	a1*cos(q1)
    sin(q1)  	cos(q1)*cos(alp1)  	-cos(q1)*sin(alp1)	a1*sin(q1)
    0	sin(alp1)	cos(alp1)	d1
    0	0	0	1];

dh2=[cos(q2)	-sin(q2)*cos(alp2)	sin(q2)*sin(alp2)	a2*cos(q2)
    sin(q2)  	cos(q2)*cos(alp2)  	-cos(q2)*sin(alp2)	a2*sin(q2)
    0	sin(alp2)	cos(alp2)	d2
    0	0	0	1];

dh3=[cos(q3)	-sin(q3)*cos(alp3)	sin(q3)*sin(alp3)	a3*cos(q3)
    sin(q3)  	cos(q3)*cos(alp3)  	-cos(q3)*sin(alp3)	a3*sin(q3)
    0	sin(alp3)	cos(alp3)	d3
    0	0	0	1];

dh4=[cos(q4)	-sin(q4)*cos(alp4)	sin(q4)*sin(alp4)	a4*cos(q4)
    sin(q4)  	cos(q4)*cos(alp4)  	-cos(q4)*sin(alp4)	a4*sin(q4)
    0	sin(alp4)	cos(alp4)	d4
    0	0	0	1];

dh5=[cos(q5)	-sin(q5)*cos(alp5)	sin(q5)*sin(alp5)	a5*cos(q5)
    sin(q5)  	cos(q5)*cos(alp5)  	-cos(q5)*sin(alp5)	a5*sin(q5)
    0	sin(alp5)	cos(alp5)	d5
    0	0	0	1];

dh6=[cos(q6)	-sin(q6)*cos(alp6)	sin(q6)*sin(alp6)	a6*cos(q6)
    sin(q6)  	cos(q6)*cos(alp6)  	-cos(q6)*sin(alp6)	a6*sin(q6)
    0	sin(alp6)	cos(alp6)	d6
    0	0	0	1];

DHF=dh1*dh2*dh3*dh4*dh5*dh6;
xrobot=DHF(1,4);
yrobot=DHF(2,4);
zrobot=DHF(3,4);

% Matriz de rotacion
R = DHF(1:3, 1:3);    
ur_vector_rad = rotationToURVector(R);
ur_vector_deg = rad2deg(ur_vector_rad);
orientacion=ur_vector_deg;
X=[xrobot,yrobot,zrobot,orientacion];
rx=orientacion(1);
ry=orientacion(2);
rz=orientacion(3);
end

function ur_rotation_vector = rotationToURVector(R)
% Verificar que la matriz sea válida
    if ~isequal(size(R), [3, 3])
        error('La matriz de rotación debe ser 3x3.');
    end
    % Convertir matriz de rotación a ángulo-eje
    axang = rotm2axang(R);
    axis = axang(1:3);  % Eje de rotación
    angle = axang(4);   % Ángulo de rotación
        
    % Escalar el eje por el ángulo
    ur_rotation_vector = axis * angle;
end

