function modelo_final_final(modo, contacto)
if nargin==0, modo='montar'; end
if nargin<2, contacto='borde'; end
assert(any(strcmpi(modo,{'montar','tocar','planificar'})), 'Solo montar, planificar (visualizar HOME guardado) o tocar.');
root=fileparts(mfilename('fullpath'));
archivo=fullfile(root,'trayectoria_verificada.mat');
assert(isfile(archivo),'Falta trayectoria_verificada.mat original. No se calculara otra trayectoria.');
D=load(archivo);
assert(all(isfield(D,{'QB','QF','dt','Hcelda','beta_disco_deg'})), 'MAT incompleto.');
QB=D.QB; QF=D.QF; dt=D.dt; Hcelda=D.Hcelda;
assert(size(QB,1)==6 && isequal(size(QB),size(QF)) && size(QB,2)>=2 && all(isfinite([QB(:);QF(:)])), 'Trayectoria invalida.');
assert(isscalar(dt) && isfinite(dt) && dt>0 && isequal(size(Hcelda),[4 4]) && all(isfinite(Hcelda(:))), 'Tiempo o montaje invalido.');
if isnumeric(contacto), beta=contacto; elseif strcmpi(contacto,'borde'), beta=75; elseif strcmpi(contacto,'panza'), beta=0; else, error('Contacto invalido.'); end
assert(isequal(beta,D.beta_disco_deg),'El contacto solicitado no coincide con el guardado.');
archivoHome=fullfile(root,'trayectoria_home_verificada.mat');
assert(isfile(archivoHome),'Falta MAT HOME validado por R43.');
        datosHome=load(archivoHome);
        assert(all(isfield(datosHome,{'QBhome','QFhome','QB','QF','QBtotal','QFtotal','dt','Hcelda','beta_disco_deg'})), 'MAT HOME incompleto.');
        assert(isequal(datosHome.QB,D.QB) && isequal(datosHome.QF,D.QF) && isequal(datosHome.dt,D.dt) && ...
            isequal(datosHome.beta_disco_deg,beta) && norm(datosHome.Hcelda-D.Hcelda,'fro')<1e-6, 'HOME no corresponde a la cancion guardada.');
        assert(size(datosHome.QBhome,1)==6 && size(datosHome.QBhome,2)>=2 && isequal(size(datosHome.QBhome),size(datosHome.QFhome)) && ...
            all(isfinite([datosHome.QBhome(:);datosHome.QFhome(:)])), 'HOME invalido.');
        assert(isequal(datosHome.QBhome(:,end),D.QB(:,1)) && isequal(datosHome.QFhome(:,end),D.QF(:,1)) && ...
            isequal(datosHome.QBtotal,[datosHome.QBhome(:,1:end-1) D.QB]) && isequal(datosHome.QFtotal,[datosHome.QFhome(:,1:end-1) D.QF]), 'Union HOME/cancion invalida.');

assert(exist('Robolink','class')==8,'Agrega API/Matlab al path.');
RDK=Robolink; RDK.setRunMode(1);
station=RDK.ActiveStation();
r1=RDK.Item('UR3_ARCO',2); r2=RDK.Item('UR3_DEDO',2);
assert(r1.Valid() && r2.Valid(),'Importa los dos UR3 originales.');
if ~strcmpi(modo,'montar')
        bow=r2; finger=r1;
        world=RDK.Item('CELDA_CHELO',3);
        assert(world.Valid() && norm(world.PoseAbs()-datosHome.Hcelda,'fro')<1e-4,'Escena distinta: ejecuta montar primero.');
        assert(norm(bow.PoseAbs()-T([-400 380 800]),'fro')<1e-4 && norm(finger.PoseAbs()-T([600 380 800]),'fro')<1e-4,'Bases distintas del montaje.');
        Htcp=T([0 0 130.4]); psi=-139;
        Htcp(1:3,1:3)=[cosd(psi) -sind(psi) 0; sind(psi) cosd(psi) 0; 0 0 1];
        assert(norm(bow.PoseTool()-Htcp,'fro')<1e-4 && norm(finger.PoseTool()-T([0 0 69]),'fro')<1e-4,'TCP distintos del montaje.');
        for nombre={'CHELO_CUERPO','CHELO_DIAPASON','CHELO_CUERDAS','CHELO_DETALLES','CHELO_PICA','ARCO_GEOMETRIA','DEDO_GEOMETRIA','MESA_TABLA','SUELO_CHELO'}
            objeto=RDK.Item(nombre{1},5); assert(objeto.Valid(),'Falta %s: ejecuta montar.',nombre{1});
        end
    nHome=size(datosHome.QBhome,2);
    if strcmpi(modo,'planificar')
        reproducirHome(datosHome.QBhome,datosHome.QFhome,datosHome.dt,nHome);
    else
        reproducirHome(datosHome.QBtotal,datosHome.QFtotal,datosHome.dt,nHome);
    end
    return
end
    altura_bases_mm   = 800;      % cara superior de la tabla
    separacion_bases_mm = 1000;    % distancia entre los UR
    xMedio = 100; yBases = 380;   % punto medio de las bases en la estacion
    pR1 = [xMedio+separacion_bases_mm/2 yBases altura_bases_mm];  % UR3_ARCO  (+X)
    pR2 = [xMedio-separacion_bases_mm/2 yBases altura_bases_mm];  % UR3_DEDO  (-X)
    % Los STL son los generados por el montaje R38 original.
    % No se regeneran ni se modifican en este programa.
    archivos={'chelo_cuerpo.stl','chelo_diapason.stl','chelo_cuerdas.stl', ...
        'chelo_detalles.stl','chelo_pica.stl','arco_ensamblado_tcp.stl', ...
        'dedo_stl_tcp.stl','mesa_tabla.stl','suelo_chelo.stl'};
    for i=1:numel(archivos)
        assert(isfile(fullfile(root,'modelos',archivos{i})), ...
            'Falta el STL original: %s',archivos{i});
    end
    bow=r2; finger=r1;
    fijo=RDK.Item('BASES_IBERO_FIJAS',3);
    if ~fijo.Valid(), fijo=RDK.AddFrame('BASES_IBERO_FIJAS',station); end
    fijo.setParent(station); fijo.setPoseAbs(eye(4));

    world=RDK.Item('CELDA_CHELO',3);
    if ~world.Valid(), world=RDK.AddFrame('CELDA_CHELO',station); end
    world.setParent(station);
    world.setPoseAbs(Hcelda);

    placebase(r1,'BASE_ARCO',T(pR1));
    placebase(r2,'BASE_DEDO',T(pR2));
    verificarBases();
    bow.setPoseFrame(world); finger.setPoseFrame(world);
    tabla_ancho_mm=600; tabla_borde_mm=80; tabla_espesor_mm=40; tabla_largo_mm=2000;
    xTabla = (pR1(1)+pR2(1))/2;
    yBorde = max(pR1(2),pR2(2)) + tabla_borde_mm;
    yTabla = yBorde - tabla_ancho_mm/2;
    zTabla = altura_bases_mm - tabla_espesor_mm/2;
    stlTabla = fullfile(root,'modelos','mesa_tabla.stl');
    viejaMesa=RDK.Item('MESA_TABLA',5);
    if viejaMesa.Valid(), viejaMesa.Delete(); end
    mesa=RDK.AddFile(stlTabla);
    assert(mesa.Valid(),'No se pudo cargar la tabla.');
    mesa.setName('MESA_TABLA');
    mesa.setPoseAbs(T([xTabla yTabla zTabla]));
    mesa.setColor([0.80 0.65 0.45 1]);
    psi=-139; desfase_crines_mm=30.4;
        Rz=[cosd(psi) -sind(psi) 0; sind(psi) cosd(psi) 0; 0 0 1];
        toolPoseB=eye(4); toolPoseB(1:3,1:3)=Rz;
        toolPoseB(1:3,4)=[0;0;100+desfase_crines_mm];
    toolPoseF=T([0 0 69]); % TCP fijo en el centro del disco, no en la superficie
    tb=ensuretool(bow,'TCP_ARCO','ARCO_GEOMETRIA',toolPoseB);
    tf=ensuretool(finger,'TCP_DEDO','DEDO_GEOMETRIA',toolPoseF);
    bow.setPoseTool(tb); finger.setPoseTool(tf);
    assert(norm(bow.PoseTool()-toolPoseB,'fro')<1e-6,'TCP_ARCO incorrecto');
    assert(norm(finger.PoseTool()-toolPoseF,'fro')<1e-6,'TCP_DEDO incorrecto');

    body=loadmesh('chelo_cuerpo.stl','CHELO_CUERPO',world,[0.55 0.22 0.06 1]);
    neck=loadmesh('chelo_diapason.stl','CHELO_DIAPASON',world,[0.07 0.07 0.07 1]);
    strings=loadmesh('chelo_cuerdas.stl','CHELO_CUERDAS',world,[0.8 0.8 0.8 1]);
    details=loadmesh('chelo_detalles.stl','CHELO_DETALLES',world,[0.3 0.15 0.05 1]);
    mb=loadmesh('arco_ensamblado_tcp.stl','ARCO_GEOMETRIA',tb,[0.36 0.46 0.56 1]);
    mf=loadmesh('dedo_stl_tcp.stl','DEDO_GEOMETRIA',tf,[0.12 0.65 0.72 1]);
    % Las mallas se cargan como hijas de sus TCP con pose local identidad.
    tb.setVisible(true,false); tf.setVisible(true,false);
    anteriorApoyo=RDK.Item('APOYO_CHELO_MESA',5);
    if anteriorApoyo.Valid(), anteriorApoyo.Delete(); end
    rutaSuelo=fullfile(root,'modelos','suelo_chelo.stl');
    suelo=RDK.Item('SUELO_CHELO',5);
    if suelo.Valid(), suelo.Delete(); end
    suelo=RDK.AddFile(rutaSuelo,station);
    assert(suelo.Valid(),'No se pudo cargar el suelo.');
    suelo.setName('SUELO_CHELO');
    suelo.setPoseAbs(T([100 380 -10]));
    suelo.setColor([0.36 0.39 0.42 1]);
    cubo=RDK.Item('CUBO_APOYO_CHELO',5);
    if cubo.Valid(), cubo.Delete(); end
    RDK.setCollisionActive(1);

    RDK.setCollisionActivePair(0,mb,strings);
    RDK.setCollisionActivePair(0,mf,strings);
    RDK.setCollisionActivePair(1,mb,mf);
    for obj={body,neck}
        RDK.setCollisionActivePair(1,mb,obj{1});
        RDK.setCollisionActivePair(1,mf,obj{1});
    end
    for link=0:6
        RDK.setCollisionActivePair(double(link~=6),mb,bow,0,link);
        RDK.setCollisionActivePair(double(link~=6),mf,finger,0,link);
        RDK.setCollisionActivePair(1,mb,finger,0,link);
        RDK.setCollisionActivePair(1,mf,bow,0,link);
    end

    for a=0:6
        for b=0:6
            RDK.setCollisionActivePair(1,bow,finger,a,b);
        end
        for obj={body,neck,strings}
            RDK.setCollisionActivePair(1,bow,obj{1},a,0);
            RDK.setCollisionActivePair(1,finger,obj{1},a,0);
        end
    end

    for link=1:6
        RDK.setCollisionActivePair(1,bow,mesa,link,0);
        RDK.setCollisionActivePair(1,finger,mesa,link,0);
    end
    RDK.setCollisionActivePair(0,bow,mesa,0,0);
    RDK.setCollisionActivePair(0,finger,mesa,0,0);
    RDK.setCollisionActivePair(1,mb,mesa);
    RDK.setCollisionActivePair(1,mf,mesa);
    for obj={body,neck,strings,details}
        RDK.setCollisionActivePair(1,obj{1},mesa);
    end

    piezas={body,neck,strings,details};
    for i=1:numel(piezas)
        for j=i+1:numel(piezas)
            RDK.setCollisionActivePair(0,piezas{i},piezas{j});
        end
        if i==4
            for link=0:6
                RDK.setCollisionActivePair(1,bow,piezas{i},link,0);
                RDK.setCollisionActivePair(1,finger,piezas{i},link,0);
            end
            RDK.setCollisionActivePair(1,mb,piezas{i});
            RDK.setCollisionActivePair(1,mf,piezas{i});
        end
    end

    for link=0:6
        RDK.setCollisionActivePair(1,bow,suelo,link,0);
        RDK.setCollisionActivePair(1,finger,suelo,link,0);
    end
    for obj={body,neck,strings,mb,mf,mesa}
        RDK.setCollisionActivePair(1,obj{1},suelo);
    end
    % Solo la pica toca intencionalmente el suelo; el resto sigue comprobado.
    pica=loadmesh('chelo_pica.stl','CHELO_PICA',world,[0.35 0.35 0.35 1]);
    RDK.setCollisionActivePair(1,details,suelo);
    RDK.setCollisionActivePair(0,pica,suelo);
    RDK.setCollisionActivePair(1,pica,mesa);
    for ob={body,neck,strings,details}, RDK.setCollisionActivePair(0,pica,ob{1}); end
    for robot={bow,finger}
        for link=0:6, RDK.setCollisionActivePair(1,robot{1},pica,link,0); end
    end
    RDK.setCollisionActivePair(1,mb,pica); RDK.setCollisionActivePair(1,mf,pica);

    % Cinematica directa de CD_UR3_orientacion: lectura, sin cambiar QB/QF.
    [xb,yb,zb,~,~,~,~]=CD_UR3(deg2rad(QB(:,1)));
    [xf,yf,zf,~,~,~,~]=CD_UR3(deg2rad(QF(:,1)));
    fprintf('DH nominal, primera brida arco [m]: %.4f %.4f %.4f; disco: %.4f %.4f %.4f\n',xb,yb,zb,xf,yf,zf);
    bow.setJoints(datosHome.QBhome(:,1)); finger.setJoints(datosHome.QFhome(:,1));
    RDK.Render(true);
    assert(RDK.Collisions()==0,'HOME con colisiones segun mapa activo.');
    fprintf('R45: montaje en HOME. Ejecuta tocar o planificar (solo visual).\n');
    function reproducirHome(B,F,paso,nHome)
        % Solo visual: conservar el MAT y mostrar una de cada diez muestras HOME.
        % No Update ni consultas articulares/colisiones por fotograma.
        if nargin<4, nHome=size(B,2); end
        idx=unique([1:10:nHome nHome:size(B,2)]);
        RDK.Render(true);
        fprintf('Reproduccion visual R45: %d fotogramas de %d muestras.\n',numel(idx),size(B,2)); drawnow;
        for jj=1:numel(idx)
            kk=idx(jj); relojFrame=tic;
            bow.setJoints(B(:,kk)); finger.setJoints(F(:,kk));
            RDK.Render(true); drawnow;
            if jj==1 || mod(jj,20)==0 || jj==numel(idx)
                fprintf('Vista: muestra %d/%d\n',kk,size(B,2));
            end
            if jj<numel(idx), pause(max(0.01,(idx(jj+1)-kk)*paso-toc(relojFrame))); end
        end
        fprintf('Reproduccion visual terminada. MAT intacto.\n');
    end

    function verificarBases()
        poseBase1 = r1.PoseAbs();
        poseBase2 = r2.PoseAbs();
        delta = poseBase1(1:3,4) - poseBase2(1:3,4);
        distancia = norm(delta);
        assert(abs(distancia-1000) < 0.1, 'Chelo:Bases', ...
            'La separacion real de las bases no coincide con IBERO (1000 mm).');
        assert(abs(delta(2)) < 0.1 && abs(delta(3)) < 0.1, 'Chelo:Bases', ...
            'Las bases deben estar alineadas en X, a igual Y y Z.');
        assert(norm(poseBase1(1:3,1:3)-poseBase2(1:3,1:3),'fro') < 1e-6, 'Chelo:Bases', ...
            'Las orientaciones relativas de las bases no coinciden con IBERO.');
    end

    function placebase(robot,name,desired)
        base=RDK.Item(name,3);
        if ~base.Valid(), base=RDK.AddFrame(name,fijo); end
        base.setParent(fijo); base.setPose(eye(4));
        robot.setParent(base);
        relative=base.PoseAbs()\robot.PoseAbs();
        base.setPoseAbs(desired/relative);
        actual=robot.PoseAbs();
        assert(norm(actual-desired,'fro')<1e-5,'No se pudo colocar la base de %s.',robot.Name());
    end

    function t=ensuretool(robot,name,meshName,poseTCP)
        t=RDK.Item(name,4);
        if t.Valid() && ~strcmp(t.Parent().Name(),robot.Name())
            mm=RDK.Item(meshName,5);
            if mm.Valid(), mm.Delete(); end
            t.Delete();
            t=RDK.Item(name,4);
        end
        if ~t.Valid(), t=robot.AddTool(poseTCP,name); end
        t.setPoseTool(poseTCP);
    end

    function obj=loadmesh(file,name,parent,color)
        obj=RDK.Item(name,5);
        if obj.Valid(), obj.Delete(); end
        obj=RDK.AddFile(fullfile(root,'modelos',file),parent);
        assert(obj.Valid(),'Chelo:Modelo','No se pudo cargar modelos/%s.',file);
        obj.setGeometryPose(eye(4));
        obj.setName(name); obj.setParent(parent); obj.setPose(eye(4)); obj.setColor(color);
    end

end
function H=T(p)
    H=eye(4); H(1:3,4)=p(:);
end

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

% LMFINAL_PAPER.m: algoritmo original, encapsulado sin movimiento de robot.
% No se invoca en montar ni tocar; recalcular IK cambiaria la trayectoria.
function [q_deg,error_actual] = LM_referencia(q_start,xd,yd,zd,rvd_deg)
max_iter = 1000;
tol = 1e-8;
mu = 1e-3;
q = q_start(:);
for i = 1:max_iter
    % Llamada a la función de cinemática y error
    [error_actual, ep, ew_vec, J, xf, yf, zf, Rf] = funcionCD_UR3_IK_Engine(q, xd, yd, zd, rvd_deg);
    
    if error_actual < tol
        break;
    end
    
    % Vector de error completo (6x1)
    e_vector = [ep; ew_vec];
    
    % Cálculo de Levenberg-Marquardt
    A = J' * J + mu * eye(6);
    g = J' * e_vector;
    dq = A \ g;
    
    q_new = q + dq;
    
    % Evaluar mejora
    [error_nuevo, ~, ~, ~, ~, ~, ~, ~] = funcionCD_UR3_IK_Engine(q_new, xd, yd, zd, rvd_deg);
    
    if error_nuevo < error_actual
        q = q_new;
        mu = mu / 10; % Aceptar paso
    else
        mu = mu * 10; % Rechazar paso
    end
end

[error_actual,~,~,~,~,~,~]=funcionCD_UR3_IK_Engine(q,xd,yd,zd,rvd_deg);
q_deg=rad2deg(q);
end

function [error_f, ep, ew_vec, J, xrobot, yrobot, zrobot, R] = funcionCD_UR3_IK_Engine(var, xd, yd, zd, rvd_deg)
    q1=var(1); q2=var(2); q3=var(3); q4=var(4); q5=var(5); q6=var(6);

    % Parámetros DH - UR3 CB3
    d = [0.1519, 0, 0, 0.11235, 0.08535, 0.0819];
    a = [0, -0.24365, -0.21325, 0, 0, 0];
    alp = [pi/2, 0, 0, pi/2, -pi/2, 0];
    
    % Matrices DH
    T = eye(4); T_stack = cell(1,6);
    qs = [q1,q2,q3,q4,q5,q6];
    for j=1:6
        ct=cos(qs(j)); st=sin(qs(j)); ca=cos(alp(j)); sa=sin(alp(j));
        Aj = [ct -st*ca st*sa a(j)*ct; st ct*ca -ct*sa a(j)*st; 0 sa ca d(j); 0 0 0 1];
        T = T * Aj; T_stack{j} = T;
    end
    
    xrobot=T(1,4); yrobot=T(2,4); zrobot=T(3,4); R=T(1:3,1:3);

    % Jacobiano Geométrico 
    J = zeros(6,6); o_n = T(1:3,4);
    z_p = [0;0;1]; o_p = [0;0;0];
    J(:,1) = [cross(z_p, o_n - o_p); z_p];
    for j=2:6
        J(:,j) = [cross(T_stack{j-1}(1:3,3), o_n - T_stack{j-1}(1:3,4)); T_stack{j-1}(1:3,3)];
    end

    % Error de Posición
    ep = [xd-xrobot; yd-yrobot; zd-zrobot];
    
    % Error de Orientación (Vectorial para compatibilidad con J)
    Rd = urVectorToRotation(deg2rad(rvd_deg));
    ew_vec = 0.5 * (cross(R(:,1), Rd(:,1)) + cross(R(:,2), Rd(:,2)) + cross(R(:,3), Rd(:,3)));

    % Error escalar para control
    error_f = norm(ep) + norm(ew_vec);

    if det(J)==0
        error_f = norm(ep) + norm(ew_vec)+1000;
        disp('Singularidad')
    else
        error_f = norm(ep) + norm(ew_vec);
    end
end

function R = urVectorToRotation(rv)
    theta = norm(rv);
    if theta < eps, R = eye(3); return; end
    u = rv / theta;
    Ux = [0 -u(3) u(2); u(3) 0 -u(1); -u(2) u(1) 0];
    R = eye(3) + sin(theta) * Ux + (1 - cos(theta)) * (Ux * Ux);
end
