function pruebatocada(modo, contacto)
    % R43 HOME - SIMULACION. R38 MEDIDAS REALES. Base R37; chelo fijo con pica en suelo (distanciaPicaEsquina=390), sin
    % calibracion con el disco, y la cancion arranca desde la pose de REPOSO.
    % Unidades mm/grados. Editar medidas en el bloque MEDIDAS.
    % chequear: compara RoboDK con la pantalla del teach pendant.
    % montar: geometria + poses de la foto + diagnostico del disco; planificar: validar; tocar: reproducir cache compatible.
    if nargin==0, modo='montar'; end
    if nargin<2, contacto='borde'; end
    if isnumeric(contacto)
        beta_disco_deg=contacto;
    elseif strcmpi(contacto,'borde')
        beta_disco_deg=75;
    elseif strcmpi(contacto,'panza')
        beta_disco_deg=0;
    else
        error('Contacto: borde, panza o angulo numerico 0..85 grados.');
    end
    [~,infoDisco]=contacto_disco([0;0;0],beta_disco_deg,0,0.5); %#ok<ASGLU>
    assert(any(strcmp(modo,{'chequear','montar','planificar','simular','tocar','verificar','ajustar','diagnosticoDH','recalcular'})),'Modo: chequear, diagnosticoDH, montar, planificar, verificar, ajustar, simular o tocar');
    assert(exist('Robolink','class')==8,'Agrega la carpeta API/Matlab al path.');
    RDK=Robolink; RDK.setRunMode(1); % RUNMODE_SIMULATE: nunca conectar a hardware
    root=fileparts(mfilename('fullpath'));
    station=RDK.ActiveStation();
    archivoMontaje=fullfile(root,'montaje_chelo_disco.mat');
    r1=RDK.Item('UR3_ARCO',2); r2=RDK.Item('UR3_DEDO',2);
    assert(r1.Valid() && r2.Valid(),'Importa dos UR3 y nombrarlos UR3_ARCO y UR3_DEDO.');
    if strcmp(modo,'diagnosticoDH')
        modeloCinematicoChelo(r1,true); modeloCinematicoChelo(r2,true);
        return
    end

    archivoCache=fullfile(root,'cache_habanera_medidas_reales.mat');
    archivoCancion=fullfile(root,'trayectoria_verificada.mat');
    archivoHome=fullfile(root,'trayectoria_home_verificada.mat');
    % La cancion original nunca se sobrescribe al planificar HOME.
    usarGuardada=~strcmp(modo,'recalcular') && isfile(archivoCancion);
    if any(strcmp(modo,{'planificar','tocar','simular','ajustar'}))
        assert(usarGuardada,'Falta trayectoria_verificada.mat. Usa recalcular explicitamente si deseas generar otra cancion.');
    end
    if usarGuardada
        D=load(archivoCancion);
        assert(all(isfield(D,{'QB','QF','dt','Hcelda','beta_disco_deg'})), 'MAT incompleto.');
        assert(isequal(D.beta_disco_deg,beta_disco_deg),'Contacto distinto del guardado.');
        assert(size(D.QB,1)==6 && isequal(size(D.QB),size(D.QF)) && size(D.QB,2)>=2 && all(isfinite([D.QB(:);D.QF(:)])), 'Trayectoria invalida.');
        assert(isscalar(D.dt) && isfinite(D.dt) && D.dt>0 && isequal(size(D.Hcelda),[4 4]) && all(isfinite(D.Hcelda(:))), 'MAT invalido.');
    end

    % R43: reproduccion visual directa del MAT ya validado (sin remontar ni planificar).
    if any(strcmp(modo,{'tocar','simular'}))
        assert(isfile(archivoHome),'Falta trayectoria_home_verificada.mat. Ejecuta planificar una vez.');
        A=load(archivoHome);
        assert(all(isfield(A,{'QBhome','QFhome','QB','QF','QBtotal','QFtotal','dt','Hcelda','beta_disco_deg'})), 'MAT HOME incompleto.');
        assert(isequal(A.QB,D.QB) && isequal(A.QF,D.QF) && isequal(A.dt,D.dt) && ...
            isequal(A.beta_disco_deg,beta_disco_deg) && norm(A.Hcelda-D.Hcelda,'fro')<1e-6, 'HOME no corresponde a la cancion guardada.');
        assert(size(A.QBhome,1)==6 && size(A.QBhome,2)>=2 && isequal(size(A.QBhome),size(A.QFhome)) && ...
            all(isfinite([A.QBhome(:);A.QFhome(:)])), 'HOME invalido.');
        assert(isequal(A.QBhome(:,end),D.QB(:,1)) && isequal(A.QFhome(:,end),D.QF(:,1)) && ...
            isequal(A.QBtotal,[A.QBhome(:,1:end-1) D.QB]) && isequal(A.QFtotal,[A.QFhome(:,1:end-1) D.QF]), 'Union HOME/cancion invalida.');
        bow=r2; finger=r1;
        world=RDK.Item('CELDA_CHELO',3);
        assert(world.Valid() && norm(world.PoseAbs()-A.Hcelda,'fro')<1e-4,'Escena distinta: ejecuta montar primero.');
        assert(norm(bow.PoseAbs()-T([-400 380 800]),'fro')<1e-4 && norm(finger.PoseAbs()-T([600 380 800]),'fro')<1e-4,'Bases distintas del montaje.');
        Htcp=T([0 0 130.4]); psi=-139;
        Htcp(1:3,1:3)=[cosd(psi) -sind(psi) 0; sind(psi) cosd(psi) 0; 0 0 1];
        assert(norm(bow.PoseTool()-Htcp,'fro')<1e-4 && norm(finger.PoseTool()-T([0 0 69]),'fro')<1e-4,'TCP distintos del montaje.');
        for nombre={'CHELO_CUERPO','CHELO_DIAPASON','CHELO_CUERDAS','CHELO_DETALLES','CHELO_PICA','ARCO_GEOMETRIA','DEDO_GEOMETRIA','MESA_TABLA','SUELO_CHELO'}
            objeto=RDK.Item(nombre{1},5); assert(objeto.Valid(),'Falta %s: ejecuta montar.',nombre{1});
        end
        fprintf('R43: reproduccion visual del MAT HOME guardado, sin nueva validacion.\n');
        nHome=size(A.QBhome,2);
        reproducirHome(A.QBtotal,A.QFtotal,A.dt,nHome);
        return
    end

    altura_bases_mm   = 800;      % cara superior de la tabla
    separacion_bases_mm = 1000;    % distancia entre los UR
    xMedio = 100; yBases = 380;   % punto medio de las bases en la estacion
    pR1 = [xMedio+separacion_bases_mm/2 yBases altura_bases_mm];  % UR3_ARCO  (+X)
    pR2 = [xMedio-separacion_bases_mm/2 yBases altura_bases_mm];  % UR3_DEDO  (-X)

    % MEDIDAS: las no medidas se identifican como aproximaciones.
    m.ur3BaseATapa=730; % medida exterior, NO altera DH ni limites del UR3
    m.caja=690; m.instrumento=1050; m.pica=450;
    m.total_reportado=1570; % 1050+450=1500: no se estira artificialmente.
    m.diapason=530; m.anchoNut=30; m.anchoFin=60;
    m.cintura=230; m.anchoCaja=390; m.fondo=110;
    m.puenteAltura=90; m.finAPuente=100; m.finACordal=220;
    m.nutACordalReportado=780; % no es la longitud vibrante
    m.baseAPuente=300; % medida previa: borde inferior de caja al puente
    m.arcoPunta=550; m.arcoProximal=50; % proximal no medido: aproximado
    % Pica: 390 mm medidos en el suelo desde la proyeccion del borde de la mesa
    % hasta la punta de la pica (vista desde arriba). Chelo centrado entre los UR3
    % (xMedio).
    m.distanciaPicaEsquina=390;  % distancia medida (mm)
    m.dxPicaEsquina=0;           % desplazamiento LATERAL esquina->pica (mm): centrado.
    assert(abs(m.dxPicaEsquina)<m.distanciaPicaEsquina,'dxPicaEsquina debe ser menor que distanciaPicaEsquina.');
    m.distanciaPicaBorde=sqrt(m.distanciaPicaEsquina^2-m.dxPicaEsquina^2); % perpendicular al borde
    m.holguraMesa=5;
    m.altoDiapason=80; m.altoNut=85; % desde plano medio de caja: aproximados
    m.xPuente=[-21 -7 7 21]; m.xNut=[-9 -3 3 9];
    m.hPuente=[84 90 90 84]; % perfil aproximado: medir alturas individuales
    % Poses de las pantallas del teach pendant (fotos reales).
    % ROLES EN ESPEJO: UR3_DEDO (r2, bow) lleva el ARCO -> qFotoArco;
    %                  UR3_ARCO (r1, finger) lleva el DISCO -> qFotoDedo.
    qFotoDedo=[177.95;-139.67;-5.80;-41.69;94.66;356.97]; % disco entre cuerdas 1 y 2
    qFotoArco=[-123.99;14.15;-53.77;-1.63;245.31;284.96]; % arco sobre las cuerdas
    % Reposo de ambos brazos (como en la imagen: brazo vertical, plegado).
    % AJUSTAR con la pantalla del teach pendant si tu reposo difiere.
    qReposo=[0;-90;0;-90;0;0];
    % HOME medido por RTDE; editar si cambia la postura fisica.
    qReposoArco=[0.36;-90.17;0.20;-91.10;0.94;-0.07];
    qReposoDedo=[-0.28;-89.78;0.30;-90.08;0.01;-0.51];

    if strcmp(modo,'chequear')
        fprintf('--- Chequeo contra pantalla del teach pendant (cada pose en ambos robots) ---\n');
        chequeoFoto(r1,'dedo ',qFotoDedo,[-449.19 122.27 105.59],[2.363 2.576 -2.176]);
        chequeoFoto(r2,'dedo ',qFotoDedo,[-449.19 122.27 105.59],[2.363 2.576 -2.176]);
        chequeoFoto(r1,'arco ',qFotoArco,[159.34 376.03 -284.91],[2.037 1.002 -0.546]);
        chequeoFoto(r2,'arco ',qFotoArco,[159.34 376.03 -284.91],[2.037 1.002 -0.546]);
        fprintf(['Lectura: tool=[0 0 Z] con giro ~0 indica que ese robot coincide con esa pantalla.\n' ...
                 'Esperado en montaje espejo: pose dedo -> UR3_ARCO; pose arco -> UR3_DEDO.\n']);
        return
    end

    inclinacion_chelo_deg = atan2d(m.distanciaPicaBorde,altura_bases_mm) ...
        -asind((m.fondo/2+m.holguraMesa)/hypot(m.distanciaPicaBorde,altura_bases_mm));
    % Puede fijarse otro angulo aqui; la pica permanece a distanciaPicaBorde del borde.
    max_tiempo_plan_s=1200;
    holgura_dedo_mm = 1.5; % separacion geometrica de simulacion; herramienta rigida, no modelo de fuerza
    % --- Mano izquierda (disco) segun la pose de la foto real ---
    cuerdasPermitidas = [1 2 3 4]; % cuerdas donde puede tocar el dedo
    sminPosicion      = 4;         % semitonos MINIMOS desde la cejilla (mas cerca de la cejilla el UR3 no llega)
    transposicion     = 12;        % semitonos que se bajan de habanera()
    % Recorte de la cancion para pruebas rapidas (Inf = completa; la habanera tiene 19 elementos, 545 muestras).
    max_notas_cancion    = 9;      % primeras N notas/silencios (9 = hasta la nota larga del compas 3, ~250 muestras)
    max_muestras_cancion = Inf;    % primeras N muestras (Inf = sin recorte por muestras)
    inicio_trayectoria   = 'cancion'; % 'cancion' (directo), 'reposo' o 'foto' (solo con chelo en x=100)
    ajusteDedoLocal   = [0 0 0];   % mm [x y z] en marco del chelo: ajuste fino del disco
    calibrar_chelo_con_dedo = false;% posicion fisica fija y medida (30 cm de la mesa, 50 cm a cada UR3)
    cuerdasFoto       = [1 2];     % cuerdas (indices del codigo) entre las que esta el disco en la foto
    levantamiento_foto_mm = 0;     % separacion disco-diapason en la foto (0 = tocando casi)
    max_ajuste_chelo_mm   = 80;    % si la correccion pide mas que esto, no se aplica y se avisa
    diametro_forro_mm = 10;     % elegir el juego STL 8, 10 o 12
    desfase_crines_mm = 12;     % SUPUESTO: medir varilla -> crines del arco real
    carpetaSTL = fullfile(root,'STL');
    % Desplazamiento lateral del chelo respecto al punto medio de las bases (+X = hacia el
    % brazo del disco UR3_ARCO, -X = hacia el brazo del arco UR3_DEDO).
    % +100 mm: centro del chelo a 400 mm del brazo del disco y 600 mm del brazo del arco.
    desplazamiento_chelo_x_mm = 100;
    posicionX = xMedio + desplazamiento_chelo_x_mm;
    lado_cubo_mm = 0; % no hay cubo
    elevacion_chelo_mm = 0; % punta de la pica en suelo Z=0
    buscar_posicion_chelo = false; % montaje fisico fijo
    desplazamientos_x_mm = [0 -25 25 -50 50];
    separaciones_extra_y_mm = [0 25 50]; % desde la separacion minima al tablero
    elevaciones_busqueda_mm = lado_cubo_mm; % altura FIJA del apoyo
    tabla_espesor_mm = 40;
    tabla_ancho_mm = 600; % profundidad heredada, no medida en este mensaje
    tabla_borde_mm = 80;
    tabla_largo_mm = 2000;
    cfgApoyo.angulo = inclinacion_chelo_deg;
    assert(isfinite(cfgApoyo.angulo) && cfgApoyo.angulo>=0 && cfgApoyo.angulo<90, ...
        'Inclinacion requerida: desde 0 hasta menos de 90 grados.');
    cfgApoyo.zMesa = altura_bases_mm;
    cfgApoyo.espesor = tabla_espesor_mm;
    cfgApoyo.yBorde = yBases + tabla_borde_mm;
    cfgApoyo.xMin = xMedio-tabla_largo_mm/2;
    cfgApoyo.xMax = xMedio+tabla_largo_mm/2;
    cfgApoyo.elevacion = elevacion_chelo_mm;
    cfgApoyo.extensionPica = m.pica;
    cfgApoyo.distanciaPicaBorde=m.distanciaPicaBorde;
    cfgApoyo.margenMesa = 10; % separacion horizontal minima de la mesa
    cfgApoyo.desfaseY = 0;   % ajuste adicional hacia fuera de la mesa (mm)
    assert(elevacion_chelo_mm>=0,'La elevacion no puede ser negativa.');
    if ~usarGuardada || ~isfile(fullfile(root,'modelos','chelo_cuerpo.stl'))
        generarCheloMedido(fullfile(root,'modelos'),m);
    end
    fprintf('Mesa 800 mm; bases 1000 mm; pica 450 mm sobre suelo, sin cubo.\n');
    fprintf('Chelo en x=%.0f mm: %.0f mm del brazo del disco (UR3_ARCO) y %.0f mm del brazo del arco (UR3_DEDO).\n', ...
        posicionX,pR1(1)-posicionX,posicionX-pR2(1));
    fprintf('Pica a %.0f mm del borde (medido %.0f mm, lateral %.0f mm).\n', ...
        m.distanciaPicaBorde,m.distanciaPicaEsquina,m.dxPicaEsquina);
    fprintf('Inclinacion %.2f grados; longitud axial instrumento+pica %.0f mm.\n', ...
        inclinacion_chelo_deg,m.instrumento+m.pica);
    if calibrar_chelo_con_dedo
        % Disco de la foto (centro, TCP=69 mm) en mundo: base de UR3_ARCO + FK de la foto.
        Hdisco_foto=T(pR1)*r1.SolveFK(qFotoDedo)*T([0 0 69]);
        [posicionX,cfgApoyo]=calibrarCheloConDedo(posicionX,cfgApoyo,m,beta_disco_deg, ...
            holgura_dedo_mm,Hdisco_foto,levantamiento_foto_mm,cuerdasFoto,max_ajuste_chelo_mm,root);
    end
    [Hcelda,apoyoLocal]=poseCheloPiso(posicionX, ...
        fullfile(root,'modelos','chelo_cuerpo.stl'),cfgApoyo);

    if usarGuardada, Hcelda=D.Hcelda; end

    if strcmp(modo,'verificar')
        verificarBases();
        instrumento=RDK.Item('CELDA_CHELO',3);
        assert(instrumento.Valid(),'Primero ejecuta montar.');
        assert(exist(archivoMontaje,'file')==2,'Primero monta una trayectoria aceptada.');
        previo=load(archivoMontaje,'cfgApoyo');
        verificarApoyo(instrumento.PoseAbs(),apoyoLocal,previo.cfgApoyo);
        return
    end

    % ROLES EN ESPEJO (intencional, no cambiar): el robot UR3_DEDO (r2, -X)
    % lleva el ARCO y el robot UR3_ARCO (r1, +X) lleva el DISCO/dedo.
    bow=r2; finger=r1;
    verificarApoyo(Hcelda,apoyoLocal,cfgApoyo);
    comprobarMesaMedida(root,Hcelda,cfgApoyo);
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

    xTabla = (pR1(1)+pR2(1))/2;
    yBorde = max(pR1(2),pR2(2)) + tabla_borde_mm;
    yTabla = yBorde - tabla_ancho_mm/2;
    zTabla = altura_bases_mm - tabla_espesor_mm/2;
    stlTabla = fullfile(root,'modelos','mesa_tabla.stl');
    if ~isfolder(fileparts(stlTabla)), mkdir(fileparts(stlTabla)); end
    escribirCaja(stlTabla,tabla_largo_mm,tabla_ancho_mm,tabla_espesor_mm);
    viejaMesa=RDK.Item('MESA_TABLA',5);
    if viejaMesa.Valid(), viejaMesa.Delete(); end
    mesa=RDK.AddFile(stlTabla);
    assert(mesa.Valid(),'No se pudo cargar la tabla.');
    mesa.setName('MESA_TABLA');
    mesa.setPoseAbs(T([xTabla yTabla zTabla]));
    mesa.setColor([0.80 0.65 0.45 1]);

    toolPoseB=T([0 0 100+desfase_crines_mm]); % TCP nominal (crines sobre el eje Z de la brida)
    % true: recalcula giro/desfase/agarre del arco con qFotoArco (SOLO valido con el chelo en la
    % posicion donde se tomo la foto, x=100). false: usa los valores guardados de esa calibracion,
    % que describen el montaje FISICO del arco y no dependen de donde pongas el chelo.
    calibrar_tcp_arco=false;
    tcpArcoGuardado=struct('psi',-139.0,'desfase',30.4,'agarre',332); % calibracion con chelo en x=100
    agarre_arco_mm=400;       % punto de la varilla que contacta la cuerda (igual que en planificar)
    if calibrar_tcp_arco
        % El brazo NO se mueve: queda en qFotoArco. Montaje real (foto del soporte): la
        % varilla es PERPENDICULAR al eje de la brida, pasa por el soporte (brida Z=100)
        % y los crines estan 'desfase' mas alla, sobre el eje de la brida (Z=100+desfase).
        % Solo se calibra el giro psi del arco alrededor del eje de la brida, para que la
        % varilla apunte hacia el punto de contacto de la cuerda 1 con el brazo en la foto.
        zP0=m.pica+m.baseAPuente; zN0=zP0+m.finAPuente+m.diapason;
        NUT0=[m.xNut; m.altoNut*ones(1,4); zN0*ones(1,4)];
        BR0=[m.xPuente; m.fondo/2+m.hPuente; zP0*ones(1,4)];
        [~,~,B0l]=objetivosMedidos(1,0,NUT0,BR0,m,holgura_dedo_mm);
        B0=Hcelda(1:3,1:3)*B0l+Hcelda(1:3,4);            % contacto en cuerda 1, mundo
        Hbr=bow.PoseAbs()*bow.SolveFK(qFotoArco);        % brida en la pose de la foto
        Cf=Hbr(1:3,1:3)'*(B0-Hbr(1:3,4));                % contacto en coordenadas de la brida
        aEf=norm(Cf(1:2));                               % distancia a lo largo de la varilla
        assert(aEf>1,'Chelo:TCP','Contacto sobre el eje de la brida: revisar qFotoArco.');
        desfaseFoto=Cf(3)-100;            % varilla->crines que hace coincidir crines y cuerda 1 en la foto
        if desfaseFoto>12 && desfaseFoto<80
            desfase_crines_mm=desfaseFoto;
            fprintf('  Desfase varilla-crines calibrado con la foto: %.1f mm.\n',desfase_crines_mm);
        else
            warning('Chelo:Desfase','Desfase calculado %.0f mm fuera de 12..80: se conserva %.0f mm.', ...
                desfaseFoto,desfase_crines_mm);
        end
        psi=atan2d(-Cf(2),-Cf(1));                       % TCP X: del contacto hacia el soporte
        Rz=[cosd(psi) -sind(psi) 0; sind(psi) cosd(psi) 0; 0 0 1];
        toolPoseB=eye(4); toolPoseB(1:3,1:3)=Rz;
        toolPoseB(1:3,4)=[0;0;100+desfase_crines_mm];
        agarre_arco_mm=aEf;                              % el plan parte del mismo agarre
        falloAxial=Cf(3)-(100+desfase_crines_mm);        % cuanto falla el crin en el eje de la brida
        fprintf('TCP arco (varilla perpendicular a la brida): giro %.1f grados; contacto a %.0f mm del soporte.\n', ...
            psi,aEf);
        fprintf('  Contacto en marco de la brida: [%.0f %.0f %.0f] mm (ideal Z=%.0f).\n', ...
            Cf,100+desfase_crines_mm);
        fprintf('  Diferencia axial crines-cuerda con el brazo en la foto: %.1f mm.\n',falloAxial);
        if abs(falloAxial)>20
            warning('Chelo:Axial',['Con el brazo en la foto, los crines quedan a %.0f mm de la cuerda 1 ' ...
                'a lo largo del eje de la brida: qFotoArco y el chelo modelado no coinciden del todo.'],falloAxial);
        end
        if aEf<150 || aEf>500
            warning('Chelo:Agarre','Agarre efectivo %.0f mm fuera de 150..500: revisar qFotoArco o el chelo.',aEf);
        end
    else
        psi=tcpArcoGuardado.psi; desfase_crines_mm=tcpArcoGuardado.desfase;
        agarre_arco_mm=tcpArcoGuardado.agarre;
        Rz=[cosd(psi) -sind(psi) 0; sind(psi) cosd(psi) 0; 0 0 1];
        toolPoseB=eye(4); toolPoseB(1:3,1:3)=Rz;
        toolPoseB(1:3,4)=[0;0;100+desfase_crines_mm];
        fprintf('TCP arco con valores guardados: giro %.1f grados, desfase %.1f mm, agarre %.0f mm.\n', ...
            psi,desfase_crines_mm,agarre_arco_mm);
    end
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
    if ~usarGuardada || ~isfile(fullfile(root,'modelos','arco_ensamblado_tcp.stl')) || ~isfile(fullfile(root,'modelos','dedo_stl_tcp.stl'))
        ensamblarEfectoresSTL(carpetaSTL,fullfile(root,'modelos'), ...
            diametro_forro_mm,desfase_crines_mm,m,toolPoseB);
    end
    mb=loadmesh('arco_ensamblado_tcp.stl','ARCO_GEOMETRIA',tb,[0.36 0.46 0.56 1]);
    mf=loadmesh('dedo_stl_tcp.stl','DEDO_GEOMETRIA',tf,[0.12 0.65 0.72 1]);
    alinearGeometria(bow,mb);
    alinearGeometria(finger,mf);
    tb.setVisible(true,false); tf.setVisible(true,false);
    anteriorApoyo=RDK.Item('APOYO_CHELO_MESA',5);
    if anteriorApoyo.Valid(), anteriorApoyo.Delete(); end
    rutaSuelo=fullfile(root,'modelos','suelo_chelo.stl');
    escribirCaja(rutaSuelo,2600,2200,20);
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
    % R42: montar siempre en HOME, con todos los efectores y chelo presentes.
    bow.setJoints(qReposoArco); finger.setJoints(qReposoDedo);
    RDK.Update(); RDK.Render(true);
    nCol=RDK.Collisions();
    if nCol>0
        fprintf('HOME tiene %d colisiones: %s\n',nCol,collisionnames());
    else
        fprintf('HOME sin colisiones segun mapa activo.\n');
    end
    if strcmp(modo,'montar')
        fprintf('Montaje R43 terminado en HOME. Ejecuta planificar.\n');
        return
    end
    if usarGuardada
        assert(nCol==0,'Chelo:HomeColision','HOME ya colisiona: %s. No existe aproximacion libre desde esta postura con este mapa.',collisionnames());
        QB=D.QB; QF=D.QF; dt=D.dt;
        % Mantener las muestras originales; buscar solo el tramo HOME -> inicio.
        % Alternativas: simultanea, arco primero, disco primero y via poses de foto.
        ini=[qReposoArco;qReposoDedo]; fin=[QB(:,1);QF(:,1)];
        foto=[qFotoArco;qFotoDedo];
        rutas={ [ini fin], [ini [fin(1:6);ini(7:12)] fin], ...
            [ini [ini(1:6);fin(7:12)] fin], [ini foto fin], ...
            [ini [foto(1:6);ini(7:12)] foto fin], ...
            [ini [ini(1:6);foto(7:12)] foto fin] };
        [loB,hiB]=bow.JointLimits(); [loF,hiF]=finger.JointLimits();
        lo=[loB(:);loF(:)]; hi=[hiB(:);hiF(:)];
        aceptada=[]; restaurar=onCleanup(@() restaurarFoto(RDK,world,bow,finger,Hcelda,ini(1:6),ini(7:12)));
        RDK.Render(false);
        fprintf('Iniciando validacion de %d alternativas HOME. Ctrl+C cancela.\n',numel(rutas)); drawnow;
        for ir=1:numel(rutas)
            W=rutas{ir}; P=W(:,1);
            for j=2:size(W,2)
                delta=W(:,j)-W(:,j-1);
                % minimo 60 s repartidos; velocidad nominal max 10 grados/s.
                dur=max(60/(size(W,2)-1),1.875*max(abs(delta))/10);
                n=max(1,ceil(dur/dt));
                u=(1:n)/n;
                P=[P W(:,j-1)+delta.*quinticoChelo(u)]; %#ok<AGROW>
            end
            fprintf('Ruta HOME %d/%d: %d muestras; prefiltro...\n',ir,numel(rutas),size(P,2)); drawnow;
            % Prefiltro solo rechaza rutas; nunca sustituye la validacion completa.
            idx=unique([1:20:size(P,2) size(P,2)]);
            [ok,kfallo,detalle]=validarHome(P(:,idx),lo,hi,2,'Prefiltro');
            if ~ok
                fprintf('Ruta %d rechazada en prefiltro: %s (muestra original %d)\n',ir,detalle,idx(kfallo)); drawnow;
                continue
            end
            fprintf('Ruta %d: prefiltro correcto; validacion completa.\n',ir); drawnow;
            [ok,kfallo,detalle]=validarHome(P,lo,hi,0.5,'HOME');
            fprintf('Ruta HOME %d/%d: %s (muestra %d)\n',ir,numel(rutas),detalle,kfallo);
            if ok, aceptada=P; break; end
        end
        if isempty(aceptada)
            clear restaurar
            error('Chelo:SinHome','Ninguna aproximacion probada es libre. No se altera la cancion ni se desactivan colisiones.');
        end
        fprintf('Validando cancion original...\n'); drawnow;
        [ok,kfallo,detalle]=validarHome([QB;QF],lo,hi,0.5,'Cancion');
        assert(ok,'Chelo:Cancion','Cancion rechazada en muestra %d: %s',kfallo,detalle);
        QBhome=aceptada(1:6,:); QFhome=aceptada(7:12,:);
        QBtotal=[QBhome(:,1:end-1) QB]; QFtotal=[QFhome(:,1:end-1) QF];
        save(archivoHome,'QBhome','QFhome','QB','QF','QBtotal','QFtotal','dt','Hcelda','beta_disco_deg','-v7');
        clear restaurar
        fprintf('HOME aceptado: %.2f s. Cancion original: %d muestras.\n',(size(QBhome,2)-1)*dt,size(QB,2));
        fprintf('Guardado independiente: %s\n',archivoHome);
        % Mostrar el movimiento desde HOME; planificar termina en la primera nota.
        if any(strcmp(modo,{'planificar','ajustar'}))
            reproducirHome(QBhome,QFhome,dt);
        else
            reproducirHome(QBtotal,QFtotal,dt);
        end
        return
    end

    RB=diag([-1 1 -1]);
    azimuts_disco_deg=[0 15 -15 30 -30]; % retirada de la muneca; mantiene normal de contacto
    if any(strcmp(modo,{'tocar','montar','ajustar','planificar','simular','recalcular'}))
        bpm=66; dt=0.02;                         % tempo de la habanera
        [midi,beats]=habanera();
        isRest=(midi==0);
        midi=midi-transposicion; midi(isRest)=0;
        abiertas=[36 43 50 57];
        cuerdaNota=ones(size(midi)); semitonos=zeros(size(midi));
        for nn=1:numel(midi)
            if isRest(nn), semitonos(nn)=NaN; continue; end
            perm=cuerdasPermitidas(abiertas(cuerdasPermitidas)<=midi(nn));
            assert(~isempty(perm),'Nota por debajo de la cuerda permitida mas grave.');
            s_perm=midi(nn)-abiertas(perm);
            ok=s_perm>=sminPosicion;
            if any(ok)                       % la posicion mas cercana a la cejilla que el UR3 alcanza
                [~,ix]=min(s_perm+1e3*(~ok));
            else
                [~,ix]=max(s_perm);          % ninguna cumple: la mas baja posible
            end
            cuerdaNota(nn)=perm(ix); semitonos(nn)=s_perm(ix);
        end
        pn=find(~isRest,1);
        cuerdaNota(1:pn-1)=cuerdaNota(pn);   % el silencio inicial espera ya sobre la cuerda de la 1a nota
        fprintf('Primera nota: cuerda %d, %d semitonos.\n', ...
            cuerdaNota(find(~isRest,1)),semitonos(find(~isRest,1)));
        durs=beats*60/bpm;
    else
        semitonos=[0 2 4 5 7 5 4 2 0]; durs=1.5*ones(size(semitonos));
        dt=0.04; isRest=false(size(semitonos)); cuerdaNota=3*ones(size(semitonos));
    end
    nMax=min(numel(durs),max_notas_cancion);
    semitonos=semitonos(1:nMax); durs=durs(1:nMax); isRest=isRest(1:nMax); cuerdaNota=cuerdaNota(1:nMax);
    edges=round([0 cumsum(durs)]/dt); Ns=diff(edges); total=edges(end);
    assert(all(Ns>=2),'Alguna nota es demasiado corta para dt.');
    QB=zeros(6,total); QF=QB; HBlocal=zeros(4,4,total); HFlocal=HBlocal;
    % Planificar siempre parte de las poses de la foto real, no de lo que
    % haya en RoboDK en este momento.
    qB=qFotoArco; qF=qFotoDedo;
    bow.setJoints(qB); finger.setJoints(qF); RDK.Update();
    qOrigB=qB; qOrigF=qF;   % si falla, restaura la pose de la foto
    Hantes=world.PoseAbs();
    cleanup=onCleanup(@() restaurarFoto(RDK,world,bow,finger,Hantes,qOrigB,qOrigF));
    RDK.Render(false);

    sEff=semitonos; first=find(~isnan(sEff),1); sEff(1:first-1)=sEff(first);
    for n=first+1:numel(sEff), if isnan(sEff(n)), sEff(n)=sEff(n-1); end, end

    sm=@quinticoChelo;
    % Fraccion de cada nota que dura levantar+mover+apoyar el disco. Con 0.4 el cambio de
    % posicion ocurria en ~3 muestras (60 ms): saltos de >12 grados por muestra, imposibles
    % para el UR3. Con 0.85 el desplazamiento se reparte en ~2x mas muestras.
    fraccion_transicion=0.85;
    holguraContacto=holgura_dedo_mm;
    contactoDedo=false(1,total);
    ejesArco=zeros(3,total); marcosDedo=zeros(3,3,total);
    zPuente=m.pica+m.baseAPuente; zFin=zPuente+m.finAPuente; zNut=zFin+m.diapason; %#ok<NASGU>
    NUT=[m.xNut; m.altoNut*ones(1,4); zNut*ones(1,4)];
    BR=[m.xPuente; m.fondo/2+m.hPuente; zPuente*ones(1,4)];
    [lastP,lastA,lastB]=objetivosMedidos(cuerdaNota(1),sEff(1),NUT,BR,m,holguraContacto);
    xcur=-260; dirn=-1; k=0;
    for n=1:numel(sEff)
        if isRest(n) && n>1, cuerdaNota(n)=cuerdaNota(n-1); end
        [newP,newA,newB]=objetivosMedidos(cuerdaNota(n),sEff(n),NUT,BR,m,holguraContacto);
        Nn=Ns(n); x0=xcur; x1=xcur;
        if ~isRest(n), x1=xcur+dirn*80; end
        for j=1:Nn
            k=k+1; u=(j-1)/(Nn-1); f=min(u/fraccion_transicion,1);
            v=sm(max(0,min((f-0.2)/0.55,1)));   % desplazamiento ~1.6x mas largo que (3f-1): menos grados por muestra
            A=interpolarMarco(lastA,newA,v);
            P=lastP+(newP-lastP)*v; B=lastB+(newB-lastB)*v;
            lift=15;
            if f<1/3
                inicioLibre=n==1 || isRest(max(1,n-1)) || sEff(max(1,n-1))==0;
                lift=15*(double(inicioLibre)+(1-double(inicioLibre))*sm(3*f));
            elseif f>=2/3, lift=15*(1-sm(3*f-2)); end
            if isRest(n) || sEff(n)==0, lift=15; end
            normalTab=[0;1;-(m.altoNut-m.altoDiapason)/m.diapason];
            normalTab=normalTab/norm(normalTab); tx=[1;0;0]; tz=cross(tx,normalTab);
            HFlocal(:,:,k)=T(P+normalTab*lift+ajusteDedoLocal(:)); marcosDedo(:,:,k)=[tx normalTab tz];
            contactoDedo(k)=~isRest(n) && sEff(n)>0 && f==1;
            xb=x0+(x1-x0)*sm(max(0,min((u-.4)/.6,1)));
            retiro=25;
            if f<1/3
                inicioSilencio=n==1 || isRest(max(1,n-1));
                retiro=25*(double(inicioSilencio)+(1-double(inicioSilencio))*sm(3*f));
            elseif f>=2/3, retiro=25*(1-sm(3*f-2)); end
            if isRest(n), retiro=25; end
            HB=T(B+xb*A(:,1)+retiro*A(:,2)); HB(1:3,1:3)=A*RB;
            HBlocal(:,:,k)=HB; ejesArco(:,k)=A(:,1);
        end
        lastP=newP; lastA=newA; lastB=newB; xcur=x1;
        if ~isRest(n), dirn=-dirn; end
    end
    if isfinite(max_muestras_cancion) && total>max_muestras_cancion
        total=max_muestras_cancion;
        HBlocal=HBlocal(:,:,1:total); HFlocal=HFlocal(:,:,1:total);
        marcosDedo=marcosDedo(:,:,1:total); ejesArco=ejesArco(:,1:total);
        contactoDedo=contactoDedo(1:total); QB=QB(:,1:total); QF=QF(:,1:total);
        edges=unique([edges(edges<total) total]);
        fprintf('Cancion recortada a las primeras %d muestras (%.1f s).\n',total,total*dt);
    end

    logpath=fullfile(root,'diagnostico_chelo.txt');
    fid=fopen(logpath,'w');
    assert(fid>=0,'No se pudo escribir diagnostico_chelo.txt');
    logCleanup=onCleanup(@() fclose(fid)); %#ok<NASGU>
    relojProgreso=tic; ultimoProgreso=-5;
    report('STL: %d muestras. ARCO=%s; DEDO=%s; bases 1000 mm.\n', ...
        total,bow.Name(),finger.Name());
    % Primero el agarre de la foto (calibracion del TCP), luego los originales.
    agarres=unique([agarre_arco_mm 400 450 350 300],'stable'); % contacto durante carrera: 300..530, punta a 550
    giros=[0 -30 30 -60 60 90];
    variantesArco=zeros(numel(agarres)*numel(giros)*numel(azimuts_disco_deg),3); iv=0;
    for giroCandidato=giros
        for agarreCandidato=agarres
            for azimutCandidato=azimuts_disco_deg
                iv=iv+1;
                variantesArco(iv,:)=[agarreCandidato giroCandidato azimutCandidato];
            end
        end
    end
    modeloB=modeloCinematicoChelo(bow);
    modeloF=modeloCinematicoChelo(finger);
    fprintf('Planificando con quintico y LM; validando colisiones...\n');
    HbaseB=bow.PoseAbs(); HbaseF=finger.PoseAbs();
    found=false; sinB=0; sinF=0; fallosColision=0; fallosContinuidad=0; intentosConIK=0; fallosAlcanceTrayecto=0;
    cfgInicial=cfgApoyo;
    posiciones=[0 0 elevacion_chelo_mm];
    if buscar_posicion_chelo
        posiciones=zeros(0,3);
        for altura=elevaciones_busqueda_mm
            for extraY=separaciones_extra_y_mm
                for deltaX=desplazamientos_x_mm
                    posiciones(end+1,:)=[deltaX extraY altura]; %#ok<AGROW>
                end
            end
        end
    end
    assert(all(isfinite(posiciones(:))) && all(posiciones(:,3)>=0) && ...
        all(posiciones(:,2)>=0),'Parametros de busqueda invalidos.');
    falloArco=[NaN NaN]; % [agarre giro] sin IK de arco: no se repite con otros azimuts del disco
    cacheArco=containers.Map('KeyType','char','ValueType','any');
    cacheDedo=containers.Map('KeyType','char','ValueType','any');
    for montaje=1:size(posiciones,1)
        cfgApoyo=cfgInicial;
        cfgApoyo.elevacion=posiciones(montaje,3);
        cfgApoyo.desfaseY=cfgInicial.desfaseY+posiciones(montaje,2);
        [Hprueba,apoyoLocal]=poseCheloPiso(posicionX+posiciones(montaje,1), ...
            fullfile(root,'modelos','chelo_cuerpo.stl'),cfgApoyo);
        report('Montaje %d/%d: origen [%.1f %.1f %.1f] mm; pica Z=%.1f mm.\n', ...
            montaje,size(posiciones,1),Hprueba(1:3,4),cfgApoyo.elevacion);
        for intento=1:size(variantesArco,1)
            assert(toc(relojProgreso)<max_tiempo_plan_s,'Chelo:Tiempo', ...
                'Limite de busqueda alcanzado; no hay plan validado. Consulta diagnostico_chelo.txt.');
            agarre=variantesArco(intento,1); giro=variantesArco(intento,2);
            azimutDisco=variantesArco(intento,3);
            if isequal([agarre giro],falloArco)
                report('Variante %d/%d omitida: arco sin IK con agarre %.0f, giro %.0f.\n', ...
                    intento,size(variantesArco,1),agarre,giro);
                continue
            end
            giroX=[1 0 0;0 cosd(giro) -sind(giro);0 sind(giro) cosd(giro)];
            verificarApoyo(Hprueba,apoyoLocal,cfgApoyo);
            world.setPoseAbs(Hprueba);
            assert(norm(bow.PoseAbs()-HbaseB,'fro')<1e-6 && ...
                norm(finger.PoseAbs()-HbaseF,'fro')<1e-6, ...
                'Chelo:BasesMovidas','Mover el chelo ha alterado las bases.');
            FBpath=zeros(4,4,total); FFpath=FBpath;
            for k=1:total
                HB=HBlocal(:,:,k);
                HB(1:3,4)=HB(1:3,4)-(agarre-260)*ejesArco(:,k);
                HB(1:3,1:3)=HB(1:3,1:3)*giroX;
                FBpath(:,:,k)=HbaseB\(Hprueba*HB)/toolPoseB;
                HFcentro=contacto_disco([0;0;0],beta_disco_deg,azimutDisco);
                marco=eye(4); marco(1:3,1:3)=marcosDedo(:,:,k);
                marco(1:3,4)=HFlocal(1:3,4,k); HFcentro=marco*HFcentro;
                FFpath(:,:,k)=HbaseF\(Hprueba*HFcentro)/toolPoseF;
            end
            report('Arco %d/%d: agarre %.0f mm; giro %.0f grados. Chelo fijo con esta inclinacion.\n', ...
                intento,size(variantesArco,1),agarre,giro);
            report('  Disco beta %.1f; azimut %.1f grados.\n',beta_disco_deg,azimutDisco);
            pBrida=FBpath(1:3,4,1);
            report('  Brida arco / base [%.1f %.1f %.1f] mm; distancia %.1f mm.\n', ...
                pBrida,norm(pBrida));
            % IK inicial y prefiltro de colision en la muestra 1, con cache: las ramas del
            % arco dependen solo de (agarre,giro) y las del disco solo del azimut.
            claveA=sprintf('%d_%g_%g',montaje,agarre,giro);
            if isKey(cacheArco,claveA)
                dA=cacheArco(claveA);
            else
                dA=struct(); dA.AA=candidates(bow,FBpath(:,:,1),qFotoArco);
                dA.ok=false(1,size(dA.AA,2));
                for ia0=1:size(dA.AA,2)
                    dA.ok(ia0)=ramaLibre(bow,dA.AA(:,ia0),finger,qFotoDedo,{'UR3_ARCO','DEDO_GEOMETRIA'});
                end
                cacheArco(claveA)=dA;
            end
            claveB=sprintf('%d_%g',montaje,azimutDisco);
            if isKey(cacheDedo,claveB)
                dB=cacheDedo(claveB);
            else
                dB=struct(); dB.BB=candidates(finger,FFpath(:,:,1),qFotoDedo);
                dB.ok=false(1,size(dB.BB,2));
                for ib0=1:size(dB.BB,2)
                    dB.ok(ib0)=ramaLibre(finger,dB.BB(:,ib0),bow,qFotoArco,{'UR3_DEDO','ARCO_GEOMETRIA'});
                end
                cacheDedo(claveB)=dB;
            end
            AA=dA.AA; okA=dA.ok; BB=dB.BB; okB=dB.ok;
            sinB=sinB+isempty(AA); sinF=sinF+isempty(BB);
            if isempty(AA) || isempty(BB)
                report('  Sin IK inicial: arco=%d, dedo=%d.\n',isempty(AA),isempty(BB));
                continue
            end
            intentosConIK=intentosConIK+1;
            if ~any(okA) || ~any(okB)
                report('  Prefiltro: sin ramas libres en la muestra 1 (arco %d/%d, disco %d/%d).\n', ...
                    nnz(okA),numel(okA),nnz(okB),numel(okB));
                fallosColision=fallosColision+1; continue
            end
            sondeos=unique([1 total edges(2:end) round(linspace(1,total,19))]);
            alcanzable=true;
            for k=sondeos
                sinIKarco=isempty(bow.SolveIK(FBpath(:,:,k),AA(:,1)));
                sinIKdedo=isempty(finger.SolveIK(FFpath(:,:,k),BB(:,1)));
                if sinIKarco || sinIKdedo
                    % Distancia brida-base: el UR3 alcanza ~500 mm como maximo.
                    report('  Objetivo sin IK en muestra %d: arco=%d, dedo=%d; brida/base arco %.0f mm, dedo %.0f mm.\n', ...
                        k,sinIKarco,sinIKdedo,norm(FBpath(1:3,4,k)),norm(FFpath(1:3,4,k)));
                    if sinIKarco, falloArco=[agarre giro]; end
                    alcanzable=false; break
                end
            end
            if ~alcanzable, fallosAlcanceTrayecto=fallosAlcanceTrayecto+1; continue; end
            % Camino articular de cada rama por separado (solo matematicas, sin RoboDK), con cache.
            if ~isfield(dA,'path')
                dA.path=cell(1,numel(dA.ok));
                for ia0=find(dA.ok)
                    dA.path{ia0}=caminoCinematicoChelo(bow,FBpath,dA.AA(:,ia0),'arco');
                end
                cacheArco(claveA)=dA;
            end
            if ~isfield(dB,'path')
                dB.path=cell(1,numel(dB.ok));
                for ib0=find(dB.ok)
                    dB.path{ib0}=caminoCinematicoChelo(finger,FFpath,dB.BB(:,ib0),'disco');
                end
                cacheDedo(claveB)=dB;
            end
            okA=dA.ok & ~cellfun(@isempty,dA.path);
            okB=dB.ok & ~cellfun(@isempty,dB.path);
            report('  Ramas con camino cinematico completo: arco %d/%d, disco %d/%d.\n', ...
                nnz(okA),numel(okA),nnz(okB),numel(okB));
            if ~any(okA) || ~any(okB), continue; end
            for ia=1:size(AA,2)
                for ib=1:size(BB,2)
                    if ~okA(ia) || ~okB(ib), continue; end   % ya colisiona en la muestra 1
                    qB=AA(:,ia); qF=BB(:,ib); valid=true;
                    report('  Ramas %d/%d y %d/%d.\n',ia,size(AA,2),ib,size(BB,2));
                    % Pre-chequeo grueso de colision en ~60 muestras antes del barrido completo.
                    for kc=unique([1 edges(2:end) round(linspace(1,total,40))])
                        bow.setJoints(dA.path{ia}(:,kc)); finger.setJoints(dB.path{ib}(:,kc)); RDK.Update();
                        if RDK.Collisions()>0
                            report('    Pre-chequeo grueso: colision en muestra %d: %s\n',kc,collisionnames());
                            fallosColision=fallosColision+1; valid=false; break
                        end
                    end
                    if ~valid, continue; end
                    for k=1:total
                        assert(toc(relojProgreso)<max_tiempo_plan_s,'Chelo:Tiempo','Busqueda agotada; sin plan validado.');
                        if toc(relojProgreso)-ultimoProgreso>=5
                            report('Montaje %d/%d, variante %d/%d, ramas %d/%d: muestra %d/%d.\n', ...
                                montaje,size(posiciones,1),intento,size(variantesArco,1),ia,ib,k,total);
                        end
                        previoB=qB; previoF=qF;
                        if k>1
                            qB=dA.path{ia}(:,k); qF=dB.path{ib}(:,k);   % ya resuelto y continuo
                        end
                        nSub=max(1,ceil(max(abs([qB-previoB;qF-previoF]))/1));
                        for sub=1:nSub
                            u=sub/nSub;
                            bow.setJoints(previoB+u*(qB-previoB));
                            finger.setJoints(previoF+u*(qF-previoF));
                            RDK.Update();
                            if RDK.Collisions()>0
                                report('    Colision muestra %d, subpaso %d/%d: %s\n', ...
                                    k,sub,nSub,collisionnames());
                                if k==39 || k==1
                                    esperado=HbaseF*finger.SolveFK(finger.Joints())*toolPoseF;
                                    real=mf.PoseAbs();
                                    report('    Dedo: holgura nominal %.2f mm; error marco geometria/TCP %.3f mm.\n', ...
                                        holguraContacto,norm(real(1:3,4)-esperado(1:3,4)));
                                end
                                fallosColision=fallosColision+1;
                                valid=false; break
                            end
                        end
                        if ~valid, break; end
                        QB(:,k)=qB; QF(:,k)=qF;
                    end
                    if valid, found=true; break; end
                end
                if found, break; end
            end
            if found, Hcelda=Hprueba; break; end
        end
        if found, break; end
    end % busqueda de posicion del chelo
    if ~found
        report('Sin IK inicial arco=%d, dedo=%d; ramas con colision=%d; continuidad=%d.\n', ...
            sinB,sinF,fallosColision,fallosContinuidad);
        if intentosConIK==0
            error('Chelo:SinIKInicial', ...
                ['No hay IK inicial simultanea para las poses probadas. El rechazo es de alcance/orientacion, ' ...
                 'no de colisiones. Consulta diagnostico_chelo.txt.']);
        elseif fallosColision==0 && fallosContinuidad==0
            error('Chelo:SinIKTrayectoria', ...
                ['Hay poses iniciales alcanzables pero no se cubre todo el recorrido. ' ...
                 'Intentos rechazados por alcance del trayecto: %d.'],fallosAlcanceTrayecto);
        else
            error('Chelo:NoPlan', ...
                ['Hay IK, pero ninguna trayectoria probada supera las comprobaciones. ' ...
                 'Ramas con colision=%d; fallos de continuidad=%d. Consulta diagnostico_chelo.txt.'], ...
                 fallosColision,fallosContinuidad);
        end
    end

    % Inicio de la trayectoria (quintico en articulares hacia la primera muestra de la cancion):
    %   'cancion' : sin tramo previo; arranca directamente en la 1a muestra (no depende de la foto).
    %   'reposo'  : desde qReposo de ambos brazos.
    %   'foto'    : desde las poses de las fotos (solo valido con el chelo donde se tomaron, x=100).
    nRp=0; nAp=0; QBap=zeros(6,0); QFap=zeros(6,0); QBrp=zeros(6,0); QFrp=zeros(6,0);
    switch lower(inicio_trayectoria)
        case 'cancion'
        case 'reposo'
            qIniB=qReposo; qIniF=qReposo; nAp=round(4/dt);
        case 'foto'
            qIniB=qFotoArco; qIniF=qFotoDedo; nAp=round(3/dt); nRp=round(3/dt);
        otherwise
            error('inicio_trayectoria: cancion, reposo o foto.');
    end
    if nAp>0
        sAp=quinticoChelo((0:nAp-1)/(nAp-1));
        QBap=qIniB+(QB(:,1)-qIniB).*sAp;
        QFap=qIniF+(QF(:,1)-qIniF).*sAp;
        for kk=1:nAp
            bow.setJoints(QBap(:,kk)); finger.setJoints(QFap(:,kk)); RDK.Update();
            if RDK.Collisions()>0
                error('Chelo:Aproximacion', ...
                    'Colision en la aproximacion (inicio=%s, muestra %d): %s. Prueba inicio_trayectoria=''cancion''.', ...
                    inicio_trayectoria,kk,collisionnames());
            end
        end
    end
    if nRp>0   % salida del reposo hacia la pose de la foto
        sRp=quinticoChelo((0:nRp-1)/(nRp-1));
        QBrp=qReposoArco+(qFotoArco-qReposoArco).*sRp;
        QFrp=qReposoDedo+(qFotoDedo-qReposoDedo).*sRp;
        for kk=1:nRp
            bow.setJoints(QBrp(:,kk)); finger.setJoints(QFrp(:,kk)); RDK.Update();
            if RDK.Collisions()>0
                error('Chelo:Reposo','Colision saliendo del reposo (muestra %d): %s',kk,collisionnames());
            end
        end
    end
    QB=[QBrp QBap QB]; QF=[QFrp QFap QF];
    contactoDedo=[false(1,nRp) false(1,nAp) contactoDedo];
    total=total+nRp+nAp;
    report('Inicio ''%s'': tramo previo %d muestras (%.1f s) + cancion.\n', ...
        inicio_trayectoria,nRp+nAp,(nRp+nAp)*dt);

    versionFoto=27; Hguardada=Hcelda; %#ok<NASGU>
    save(archivoMontaje,'versionFoto','Hguardada','agarre','giro','beta_disco_deg','azimutDisco','apoyoLocal','cfgApoyo');
    save(fullfile(root,'trayectoria_recalculada.mat'),'QB','QF','dt','semitonos','Hcelda','agarre','giro','beta_disco_deg','azimutDisco');
    report('ACEPTADA: %d muestras y subpasos de hasta 1 grado, segun mapa activo.\n',total);
    report('Elevacion aceptada de la pica: %.1f mm.\n',cfgApoyo.elevacion);
    if cfgApoyo.elevacion>0
        report('Pica sobre cubo modelado de %.1f mm.\n',lado_cubo_mm);
    end
    report('Origen aceptado [%.3f %.3f %.3f] mm.\n',Hcelda(1:3,4));
    report('Inclinacion aceptada: %.1f grados desde la vertical.\n', ...
        acosd(max(-1,min(1,Hcelda(3,3)))));
    clear cleanup
    world.setPoseAbs(Hcelda);
    indiceVista = 1;
    if any(strcmp(modo,{'montar','ajustar','planificar'}))
        pisada = find(contactoDedo,1);
        if ~isempty(pisada), indiceVista = pisada; end
    end
    bow.setJoints(QB(:,indiceVista)); finger.setJoints(QF(:,indiceVista));
    RDK.Update();
    assert(RDK.Collisions()==0,'Chelo:Colision', ...
        'La postura elegida tiene colisiones: %s',collisionnames());
    RDK.Render(true);
    comprobarGeometria(bow,mb); comprobarGeometria(finger,mf);
    verificarBases();
    verificarApoyo(Hcelda,apoyoLocal,cfgApoyo);
    if any(strcmp(modo,{'montar','ajustar','tocar','planificar','simular'}))
        cache=struct('version',1,'beta',beta_disco_deg,'QB',QB,'QF',QF, ...
            'dt',dt,'bpm',bpm,'total',total);
        try
            cache.firmaArchivos=firmaArchivosChelo(root);
            cache.escena=firmaEscenaChelo(RDK,r1,r2);
            temporalCache=[tempname(root) '.mat'];
            cerrarCache=onCleanup(@() borrarTemporalCache(temporalCache));
            save(temporalCache,'cache','-v7');
            [okCache,msgCache]=movefile(temporalCache,archivoCache,'f');
            assert(okCache,'Chelo:Cache','%s',msgCache);
            clear cerrarCache
            fprintf('Trayectoria guardada: tocar podra repetirla sin buscar IK ni validar todo.\n');
        catch errCache
            warning('Chelo:Cache','Trayectoria valida, pero no se guardo cache: %s',errCache.message);
        end
    end
    if any(strcmp(modo,{'montar','ajustar','planificar'}))
        fprintf('Cancion validada segun mapa activo. Holgura disco: %.2f mm; beta: %.1f grados.\n',holguraContacto,beta_disco_deg);
        disp('Ejecuta pruebatocada(''simular'') o pruebatocada(''tocar'').');
        return
    end
    renderCleanup=onCleanup(@() RDK.Render(true)); %#ok<NASGU>
    if strcmp(modo,'tocar')
        fprintf('Tocando Habanera: %d BPM, %.1f s. Ctrl+C detiene.\n',bpm,total*dt);
        RDK.Render(false); aplicarPostura(QB(:,1),QF(:,1)); RDK.Render(true);
        t0=tic;
        while true
            k=min(total,floor(toc(t0)/dt)+1);   % fotograma segun el reloj real
            RDK.Render(false); aplicarPostura(QB(:,k),QF(:,k));
            RDK.Render(true);
            if k==total, break; end
        end
    else
        fprintf('Reproduciendo. Ctrl+C detiene MATLAB.\n');
        for k=1:total
            ticFrame=tic;
            RDK.Render(false); aplicarPostura(QB(:,k),QF(:,k));
            RDK.Render(true); pause(max(0,dt-toc(ticFrame)));
        end
    end
    disp('Finalizado. Guarda la estacion como UR3_Chelo.rdk en RoboDK.');

    function [ok,k,detalle]=validarHome(P,lo,hi,pasoMax,etiqueta)
        ok=false; k=1; detalle='limites articulares';
        k=find(any(P<lo-1e-8 | P>hi+1e-8,1),1);
        if ~isempty(k), return; end
        reloj=tic; ultimo=-5;
        for k=1:size(P,2)
            if toc(reloj)-ultimo>=5 || k==size(P,2)
                fprintf('%s: %d/%d (%.1f%%), %.1f s\n',etiqueta,k,size(P,2),100*k/size(P,2),toc(reloj));
                ultimo=toc(reloj); drawnow;
            end
            if k==1, anterior=P(:,1); else, anterior=P(:,k-1); end
            delta=P(:,k)-anterior;
            n=max(1,ceil(max(abs(delta))/pasoMax));
            for j=1:n
                q=anterior+delta*j/n;
                bow.setJoints(q(1:6)); finger.setJoints(q(7:12)); RDK.Update();
                if RDK.Collisions()>0
                    detalle=['colision: ' collisionnames()]; return
                end
            end
        end
        ok=true; detalle='sin colisiones en muestras y subpasos';
    end

    function reproducirHome(B,F,paso,nHome)
        % Solo visual: conservar el MAT y mostrar una de cada diez muestras HOME.
        % No Update ni consultas articulares/colisiones por fotograma.
        if nargin<4, nHome=size(B,2); end
        idx=unique([1:10:nHome nHome:size(B,2)]);
        RDK.Render(true);
        fprintf('Reproduccion visual R43: %d fotogramas de %d muestras.\n',numel(idx),size(B,2)); drawnow;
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

    function aplicarPostura(qb,qf)
        antesB=bow.Joints(); antesF=finger.Joints();
        bow.setJoints(qb); finger.setJoints(qf); RDK.Update();
        if RDK.Collisions()>0
            nombres=collisionnames();
            bow.setJoints(antesB); finger.setJoints(antesF); RDK.Update();
            error('Chelo:ColisionReproduccion', ...
                'Reproduccion detenida; se conserva la postura anterior: %s',nombres);
        end
    end

    function verificarBases()
        A = r1.PoseAbs();
        B = r2.PoseAbs();
        delta = A(1:3,4) - B(1:3,4);
        distancia = norm(delta);
        assert(abs(distancia-1000) < 0.1, 'Chelo:Bases', ...
            'La separacion real de las bases no coincide con IBERO (1000 mm).');
        assert(abs(delta(2)) < 0.1 && abs(delta(3)) < 0.1, 'Chelo:Bases', ...
            'Las bases deben estar alineadas en X, a igual Y y Z.');
        assert(norm(A(1:3,1:3)-B(1:3,1:3),'fro') < 1e-6, 'Chelo:Bases', ...
            'Las orientaciones relativas de las bases no coinciden con IBERO.');
    end

    function Qp=caminoCinematicoChelo(robot,Hpath,q0,etiqueta)
        % Camino articular de una rama a lo largo de TODA la trayectoria, sin colisiones.
        n=size(Hpath,3); Qp=zeros(6,n); q=q0(:);
        for kk=1:n
            if kk>1
                try
                    q=solve(robot,Hpath(:,:,kk),q);
                catch err
                    if ~strcmp(err.identifier,'Chelo:Plan'), rethrow(err); end
                    report('    Rama de %s sin camino continuo, muestra %d: %s\n',etiqueta,kk,err.message);
                    fallosContinuidad=fallosContinuidad+1; Qp=[]; return
                end
            end
            Qp(:,kk)=q;
        end
    end

    function libre=ramaLibre(robotMover,q,robotOtro,qOtro,ajenos)
        % Colision de UNA rama en la muestra 1 con el otro brazo en su pose de la foto.
        % Si el choque involucra al otro brazo no es concluyente (su rama real puede ser
        % distinta): se deja pasar. Solo se descarta si choca con mesa, chelo, suelo o si mismo.
        robotMover.setJoints(q); robotOtro.setJoints(qOtro); RDK.Update();
        libre=true;
        if RDK.Collisions()==0, return; end
        items=RDK.CollisionItems();
        for ii=1:numel(items)
            if any(strcmp(items{ii}.Name(),ajenos)), return; end
        end
        libre=false;
    end

    function report(varargin)
        fprintf(fid,varargin{:});
        if toc(relojProgreso)-ultimoProgreso>=5
            fprintf('[%.0f s] ',toc(relojProgreso));
            fprintf(varargin{:});
            ultimoProgreso=toc(relojProgreso);
            drawnow limitrate
        end
    end

    function names=collisionnames()
        items=RDK.CollisionItems(); labels=cell(1,numel(items));
        for ii=1:numel(items), labels{ii}=items{ii}.Name(); end
        names=strjoin(labels,', ');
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

    function q=wraplimits(q,prev,lo,hi)
        lo=lo(:); hi=hi(:);
        lowTurn=ceil((lo-q)/360); highTurn=floor((hi-q)/360);
        if any(lowTurn>highTurn), q(:)=NaN; return; end
        turns=min(highTurn,max(lowTurn,round((prev-q)/360)));
        q=q+360*turns;
    end

    function verifyfk(robot,H,q)
        assert(all(isfinite(q)),'Chelo:Plan','No hay solucion dentro de limites articulares.');
        actual=robot.SolveFK(q);
        assert(norm(actual(1:3,4)-H(1:3,4))<0.1 && ...
            norm(actual(1:3,1:3)-H(1:3,1:3),'fro')<1e-4, ...
            'IK/FK inconsistente para %s; revisar API/modelo/TCP.',robot.Name());
    end

    function obj=loadmesh(file,name,parent,color)
        obj=RDK.Item(name,5);
        if obj.Valid(), obj.Delete(); end
        obj=RDK.AddFile(fullfile(root,'modelos',file),parent);
        assert(obj.Valid(),'Chelo:Modelo','No se pudo cargar modelos/%s.',file);
        obj.setGeometryPose(eye(4));
        obj.setName(name); obj.setParent(parent); obj.setPose(eye(4)); obj.setColor(color);
    end

    function q=solve(robot,H,prev)
        [lo,hi]=robot.JointLimits();
        if robot.item==bow.item, modelo=modeloB; else, modelo=modeloF; end
        if modelo.usarDH
            [q,ok]=ikLMChelo(robot,modelo,H,prev,lo,hi);
        else
            q=[]; ok=false;
        end
        if ~ok
            semilla=robot.SolveIK(H,prev);
            assert(numel(semilla)>=6,'Chelo:Plan','Objetivo sin IK.');
            semilla=semilla(:); semilla=wraplimits(semilla(1:6),prev,lo,hi);
            semilla=semilla(:);
            [q,ok]=ikLMChelo(robot,modelo,H,semilla,lo,hi);
        end
        assert(ok,'Chelo:Plan','LM no converge a la tolerancia requerida.');
        q=wraplimits(q,prev,lo,hi);
        verifyfk(robot,H,q);
        assert(all(q>=lo(:)-1e-6 & q<=hi(:)+1e-6),'Chelo:Plan','Limite articular excedido.');
        [saltoMax,jMax]=max(abs(q-prev));
        assert(saltoMax<12,'Chelo:Plan', ...
            'Salto de rama/singularidad: la junta %d salta %.1f grados en una muestra.',jMax,saltoMax);
    end

    function Q=candidates(robot,H,prev)
        Q=[];
        [lo,hi]=robot.JointLimits();
        todas=robot.SolveIK_All(H);
        for j=1:size(todas,2)
            if size(todas,1)<6, break; end
            q=wraplimits(todas(1:6,j),prev,lo,hi);
            if all(isfinite(q)) && all(q>=lo(:)-1e-6 & q<=hi(:)+1e-6)
                verifyfk(robot,H,q); Q(:,end+1)=q; %#ok<AGROW>
            end
        end
        seeds=prev;
        seeds(:,end+1)=[-138;24;30;-177;-58;141];
        seeds(:,end+1)=[-31;-62;85;-23;59;-45];
        for j1=[-180 -90 0 90 180]
            for j3=[-100 100]
                for j5=[-90 90]
                    seeds(:,end+1)=[j1;-90;j3;-90;j5;0]; %#ok<AGROW>
                end
            end
        end
        [lo,hi]=robot.JointLimits();
        nSemillas=size(seeds,2);
        if ~isempty(Q), nSemillas=0; end
        for i=1:nSemillas
            q=robot.SolveIK(H,seeds(:,i)); q=q(:);
            if numel(q)<6, continue; end
            q=wraplimits(q(1:6),prev,lo,hi);
            if all(isfinite(q)) && all(q>=lo(:) & q<=hi(:))
                verifyfk(robot,H,q); Q(:,end+1)=q; %#ok<AGROW>
            end
        end
        if isempty(Q), return; end
        Q=unique(round(Q'*1e6)/1e6,'rows')';
        if robot.item==bow.item, modelo=modeloB; else, modelo=modeloF; end
        refinadas=zeros(6,0);
        for i=1:size(Q,2)
            [q,ok]=ikLMChelo(robot,modelo,H,Q(:,i),lo,hi);
            if ok
                verifyfk(robot,H,q);
                refinadas(:,end+1)=q; %#ok<AGROW>
            end
        end
        Q=refinadas;
        if isempty(Q), return; end
        [~,order]=sort(sum((Q-prev).^2,1)); Q=Q(:,order);
        cerca=max(abs(Q-prev),[],1)<=100;   % solo ramas cercanas a la pose de la foto
        if any(cerca), Q=Q(:,cerca); end
    end
end

function chequeoFoto(robot,etiqueta,q,xyz,rv)
    % Compara la pose de la pantalla del UR (TCP en base, vector de rotacion)
    % con la brida FK del robot de RoboDK. Si coincide, tool = [0 0 Z], giro ~0.
    th=norm(rv);
    if th<1e-12, R=eye(3);
    else
        k=rv(:)/th; K=[0 -k(3) k(2);k(3) 0 -k(1);-k(2) k(1) 0];
        R=eye(3)+sin(th)*K+(1-cos(th))*K^2;
    end
    Hp=eye(4); Hp(1:3,1:3)=R; Hp(1:3,4)=xyz(:);
    Hf=robot.SolveFK(q(:));
    Ttool=Hf\Hp;
    giro=acosd(max(-1,min(1,(trace(Ttool(1:3,1:3))-1)/2)));
    fprintf('Pose %s en %-9s: tool = [%7.1f %7.1f %7.1f] mm; giro %6.2f deg\n', ...
        etiqueta,robot.Name(),Ttool(1:3,4),giro);
end

function H=T(p)
    H=eye(4); H(1:3,4)=p(:);
end

function escribirCaja(ruta,lx,ly,lz)
    a=lx/2; b=ly/2; c=lz/2;
    V=[-a -b -c; a -b -c; a b -c; -a b -c; -a -b c; a -b c; a b c; -a b c];
    F=[1 4 3;1 3 2;5 6 7;5 7 8;1 2 6;1 6 5;4 8 7;4 7 3;1 5 8;1 8 4;2 3 7;2 7 6];
    fid=fopen(ruta,'w');
    assert(fid>=0,'No se pudo escribir %s',ruta);
    fprintf(fid,'solid tabla\n');
    for i=1:size(F,1)
        pts=V(F(i,:),:);
        nrm=cross(pts(2,:)-pts(1,:),pts(3,:)-pts(1,:)); nrm=nrm/norm(nrm);
        fprintf(fid,'facet normal %g %g %g\n outer loop\n',nrm);
        fprintf(fid,'  vertex %g %g %g\n',pts');
        fprintf(fid,' endloop\nendfacet\n');
    end
    fprintf(fid,'endsolid tabla\n');
    fclose(fid);
end

function [midi,beats]=habanera()
    N=[ 0 .5; 74 .5; 74 .5; 73 .5;     % c1: L'a-mour est
        72 .5; 71 .5; 70 .5; 69 .5;    % c2: un oi-seau re-
        69 1.5; 0 .5;                  % c3: belle
        0 .5; 69 .5; 69 .5; 68 .5;     % c4: que nul ne
        67 .5; 66 .5; 65 .5; 64 .5;    % c5: peut ap-pri-voi-
        64 2 ];                        % c6: ser
    midi=N(:,1)'; beats=N(:,2)';
end
function [H,apoyoLocal]=poseCheloPiso(xPica,rutaCuerpo,cfgApoyo) %#ok<INUSL>
    c=cosd(cfgApoyo.angulo); s=sind(cfgApoyo.angulo); R=[1 0 0;0 c -s;0 s c];
    H=eye(4); H(1:3,1:3)=R;
    H(1:3,4)=[xPica;cfgApoyo.yBorde+cfgApoyo.distanciaPicaBorde+cfgApoyo.desfaseY;cfgApoyo.elevacion];
    apoyoLocal=[0;0;0]; % punta exacta de pica, no centro de su cilindro
end

function P=recortarZ(P,z,mayor)
    if isempty(P), return; end
    salida=zeros(0,3);
    for i=1:size(P,1)
        a=P(i,:); b=P(mod(i,size(P,1))+1,:);
        if mayor
            dentroA=a(3)>=z; dentroB=b(3)>=z;
        else
            dentroA=a(3)<=z; dentroB=b(3)<=z;
        end
        if dentroA, salida(end+1,:)=a; end %#ok<AGROW>
        if dentroA~=dentroB
            salida(end+1,:)=a+(b-a)*(z-a(3))/(b(3)-a(3)); %#ok<AGROW>
        end
    end
    P=salida;
end

function z0=alturaPica(~)
    z0=0;
end

function verificarApoyo(H,~,cfgApoyo)
    c=cosd(cfgApoyo.angulo); s=sind(cfgApoyo.angulo);
    assert(norm(H(1:3,1:3)-[1 0 0;0 c -s;0 s c],'fro')<1e-8, ...
        'Chelo:Angulos','La inclinacion no coincide con el parametro seleccionado.');
    zContacto=H(3,4)-alturaPica(H(1:3,1:3));
    assert(abs(zContacto-cfgApoyo.elevacion)<0.01,'Chelo:Apoyo', ...
        'La altura de la pica no coincide con la elevacion seleccionada.');
end

function alinearGeometria(robot,obj)
    H=robot.PoseAbs()*robot.SolveFK(robot.Joints())*robot.PoseTool();
    obj.setPoseAbs(H);
    comprobarGeometria(robot,obj);
end

function comprobarGeometria(robot,obj)
    H=robot.PoseAbs()*robot.SolveFK(robot.Joints())*robot.PoseTool();
    assert(norm(obj.PoseAbs()-H,'fro')<1e-4,'Chelo:Geometria', ...
        'La geometria de %s no sigue al TCP de %s.',obj.Name(),robot.Name());
end

function restaurarFoto(RDK,world,bow,finger,H,qB,qF)
    try
        world.setPoseAbs(H);
        bow.setJoints(qB); finger.setJoints(qF);
        RDK.Update();
    catch err
        warning('Chelo:Restauracion','No se pudo restaurar completamente: %s',err.message);
    end
    try
        RDK.Render(true);
    catch
    end
end

function ensamblarEfectoresSTL(carpeta,destino,diametro,desfase,m,~)
    assert(isfolder(carpeta),'Chelo:STL','Falta la carpeta %s.',carpeta);
    assert(ismember(diametro,[8 10 12]),'Selecciona forro de 8, 10 o 12 mm.');
    assert(isfinite(desfase) && desfase>11.5,'Chelo:TCP', ...
        'El arco virtual requiere crines a mas de 11.5 mm de la varilla para librar la tapa.');
    base=leerMalla(fullfile(carpeta,'01_ARCO_BASE_RIGIDA.stl'));
    tapa=leerMalla(fullfile(carpeta,'02_ARCO_TAPA_RIGIDA.stl'))+[0 0 100.5];
    bajo=leerMalla(fullfile(carpeta,sprintf('03_FORRO_TPU_D%02d_INFERIOR.stl',diametro)));
    bajo=bajo*diag([1 -1 -1])+[0 0 99.5];
    alto=leerMalla(fullfile(carpeta,sprintf('03_FORRO_TPU_D%02d_SUPERIOR.stl',diametro)))+[0 0 100.5];
    soporte=[base;tapa;bajo;alto];   % en marco de la brida
    % Soporte (con su canal para la varilla) y arco forman UNA pieza rigida: solo se
    % traslada al TCP. El giro psi del TCP alrededor del eje de la brida los gira juntos,
    % asi el agujero del soporte siempre queda alineado con la varilla.
    % (toolPoseB se recibe solo por compatibilidad; su rotacion la aplica el TCP.)
    soporte=soporte-[0 0 100+desfase];
    L=m.arcoPunta; P=m.arcoProximal;
    arcoVirtual=[cajaTri([(P-L)/2 0 -desfase],[L+P 7 7]); ...
        cajaTri([-(L-15+20)/2 0 0],[L-15-20 8 1]); ...
        cajaTri([-L+5 0 -desfase/2],[10 14 desfase+2])];
    escribirMalla(fullfile(destino,'arco_ensamblado_tcp.stl'),[soporte;arcoVirtual]);
    dedo=leerMalla(fullfile(carpeta,'05_DEDO_DISCO_RIGIDO.stl'));
    assert(max(abs(min(dedo,[],1)-[-55 -55 0]))<0.3 && ...
        max(abs(max(dedo,[],1)-[55 55 84]))<0.3, ...
        'Chelo:DiscoSTL','El STL no coincide con disco 110x110x30, centro Z=69 y brida Z=0.');
    escribirMalla(fullfile(destino,'dedo_stl_tcp.stl'),dedo-[0 0 69]);
end

function tri=leerMalla(ruta)
    assert(isfile(ruta),'Chelo:STL','Falta el STL: %s',ruta);
    TR=stlread(ruta);
    if isa(TR,'triangulation')
        V=TR.Points; F=TR.ConnectivityList;
    elseif isstruct(TR) && isfield(TR,'vertices') && isfield(TR,'faces')
        V=TR.vertices; F=TR.faces;
    else
        error('Chelo:STL','No se pudo interpretar %s.',ruta);
    end
    assert(~isempty(F) && all(isfinite(V(:))),'Malla vacia o no finita: %s',ruta);
    tri=V(reshape(F.',[],1),:);
end

function tri=cajaTri(centro,tamano)
    a=tamano(1)/2; b=tamano(2)/2; c=tamano(3)/2;
    V=[-a -b -c;a -b -c;a b -c;-a b -c;-a -b c;a -b c;a b c;-a b c]+centro;
    F=[1 4 3;1 3 2;5 6 7;5 7 8;1 2 6;1 6 5;4 8 7;4 7 3;1 5 8;1 8 4;2 3 7;2 7 6];
    tri=V(reshape(F.',[],1),:);
end

function tri=cilindroTri(a,b,r)
    d=(b-a)/norm(b-a);
    if abs(d(1))<0.8, auxiliar=[1 0 0]; else, auxiliar=[0 1 0]; end
    u=cross(d,auxiliar); u=u/norm(u); v=cross(d,u);
    ang=(0:15)'*(2*pi/16);
    anillo=r*(cos(ang)*u+sin(ang)*v);
    A=anillo+a; B=anillo+b; tri=zeros(16*12,3); k=0;
    for i=1:16
        j=mod(i,16)+1;
        bloque=[A(i,:);A(j,:);B(j,:); A(i,:);B(j,:);B(i,:); ...
                a;A(j,:);A(i,:); b;B(i,:);B(j,:)];
        tri(k+(1:12),:)=bloque; k=k+12;
    end
end

function escribirMalla(ruta,tri)
    fid=fopen(ruta,'w');
    assert(fid>=0,'No se pudo escribir %s.',ruta);
    cerrar=onCleanup(@() fclose(fid)); %#ok<NASGU>
    fprintf(fid,'solid herramienta_mm\n');
    for i=1:3:size(tri,1)
        pts=tri(i:i+2,:);
        n=cross(pts(2,:)-pts(1,:),pts(3,:)-pts(1,:));
        n=n/max(norm(n),eps);
        fprintf(fid,'facet normal %.9g %.9g %.9g\n outer loop\n',n);
        fprintf(fid,'  vertex %.9g %.9g %.9g\n',pts.');
        fprintf(fid,' endloop\nendfacet\n');
    end
    fprintf(fid,'endsolid herramienta_mm\n');
end


function [Hcentro, info] = contacto_disco(pContacto, betaDeg, azimutDeg, delta)
    if nargin < 3, azimutDeg = 0; end
    if nargin < 4, delta = 0.5; end
    assert(numel(pContacto)==3 && all(isfinite(pContacto(:))), 'Punto invalido.');
    assert(isscalar(betaDeg) && isfinite(betaDeg) && betaDeg>=0 && betaDeg<=85, ...
        'betaDeg debe estar entre 0 (panza) y 85 (borde).');
    assert(isscalar(azimutDeg) && isfinite(azimutDeg), 'Azimut invalido.');
    D = diag([55 55 15].^2);
    normal = [0; -1; 0];
    tangente = [cosd(azimutDeg); 0; sind(azimutDeg)];
    ex = sind(betaDeg)*normal + cosd(betaDeg)*tangente;
    ez = cosd(betaDeg)*normal - sind(betaDeg)*tangente;
    ey = cross(ez, ex);
    R = [ex ey ez];
    n = R.'*normal;
    h = sqrt(n.'*D*n);
    pSuperficie = D*n/h;
    Hcentro = eye(4);
    Hcentro(1:3,1:3) = R;
    Hcentro(1:3,4) = pContacto(:) - R*pSuperficie;
    info.puntoCentro = pSuperficie;
    info.puntoBrida = [0;0;69] + pSuperficie;
    info.normalCentro = n;
    info.radioSoporte = h;
    info.separacionBridaNormal = h + 69*cosd(betaDeg);
    assert(isscalar(delta) && isfinite(delta) && delta>=0 && delta<h, ...
        'delta debe ser no negativo y menor que el radio de soporte.');
    Q = D - (D*n)*(D*n).'/h^2;
    [U,L] = eig((Q+Q.')/2);
    [lambda,idx] = sort(diag(L),'descend');
    ejes = U(:,idx(1:2));
    factor = max(0,1-((h-delta)/h)^2);
    radios = sqrt(max(0,lambda(1:2))*factor);
    info.semiejesSeccion = radios;
    info.areaSeccion = pi*prod(radios);
    info.centroSeccion = (1-delta/h)*pSuperficie;
    info.direccionesSeccion = ejes;
    proyX = [1 0 0]*R*ejes;
    info.anchoSeccionEntreCuerdas = 2*sqrt(sum((proyX(:).*radios).^2));
    info.deltaSeccion = delta;
end

function valido=cacheValida(c,beta)
    campos={'version','beta','QB','QF','dt','bpm','total','firmaArchivos','escena'};
    valido=isstruct(c) && isscalar(c) && all(isfield(c,campos));
    if ~valido, return; end
    valido=isequal(c.version,1) && isequal(c.beta,beta) && ...
        isnumeric(c.QB) && isnumeric(c.QF) && isreal(c.QB) && isreal(c.QF) && ...
        size(c.QB,1)==6 && isequal(size(c.QB),size(c.QF)) && ...
        isequal(c.total,size(c.QB,2)) && c.total>=2 && ...
        all(isfinite(c.QB(:))) && all(isfinite(c.QF(:))) && ...
        isnumeric(c.dt) && isscalar(c.dt) && isfinite(c.dt) && c.dt>0 && ...
        isnumeric(c.bpm) && isscalar(c.bpm) && isfinite(c.bpm) && c.bpm>0 && ...
        ischar(c.firmaArchivos);
end

function firma=firmaArchivosChelo(root)
    md=java.security.MessageDigest.getInstance('SHA-256');
    rutas={fullfile(root,'pruebatocada.m')};
    carpetas={'STL','modelos'};
    for k=1:numel(carpetas)
        archivos=dir(fullfile(root,carpetas{k},'**','*.stl'));
        for j=1:numel(archivos)
            rutas{end+1}=fullfile(archivos(j).folder,archivos(j).name); %#ok<AGROW>
        end
    end
    rutas=sort(rutas);
    for k=1:numel(rutas)
        ruta=rutas{k}; nombre=unicode2native(ruta,'UTF-8');
        fid=fopen(ruta,'rb');
        assert(fid>=0,'Chelo:Cache','No se pudo leer %s.',ruta);
        cierre=onCleanup(@() fclose(fid));
        bytes=fread(fid,Inf,'*uint8');
        clear cierre
        md.update(typecast(uint64(numel(nombre)),'int8'));
        md.update(typecast(uint8(nombre(:)),'int8'));
        md.update(typecast(uint64(numel(bytes)),'int8'));
        md.update(typecast(bytes(:),'int8'));
    end
    digest=typecast(md.digest(),'uint8');
    firma=lower(reshape(dec2hex(digest,2).',1,[]));
end

function firma=firmaEscenaChelo(RDK,r1,r2)
    items=RDK.ItemList(-1,false);
    estacion=RDK.ActiveStation();
    firma=struct('estacion',uint64(estacion.item),'elementos',{{}});
    filas={}; ids=[];
    for k=1:numel(items)
        obj=items{k}; tipo=obj.Type();
        if ~ismember(tipo,[1 2 3 4 5]), continue; end
        padre=obj.Parent(); padreId=uint64(0);
        if padre.Valid(), padreId=uint64(padre.item); end
        dato=struct('id',uint64(obj.item),'nombre',obj.Name(), ...
            'tipo',tipo,'padre',padreId,'pose',[],'extra',[]);
        switch tipo
            case 2
                dato.pose=round(obj.PoseAbs(),6); % base, no TCP movil
                [lo,hi]=obj.JointLimits();
                dato.extra={round(lo,6),round(hi,6), ...
                    round(obj.SolveFK(zeros(6,1)),6),round(obj.PoseTool(),6)};
                if obj.item~=r1.item && obj.item~=r2.item
                    dato.extra{end+1}=round(obj.Joints(),6);
                end
            case 4
                dato.pose=round(obj.PoseTool(),6);
            case {3,5}
                dato.pose=round(obj.Pose(),6); % relativo al padre: no cambia al tocar
                if tipo==5 && ismethod(obj,'GeometryPose')
                    dato.extra=round(obj.GeometryPose(),6);
                end
        end
        filas{end+1}=dato; ids(end+1)=double(obj.item); %#ok<AGROW>
    end
    [~,orden]=sort(ids);
    firma.elementos=filas(orden);
end

function reproducirCacheChelo(RDK,bow,finger,c)
    RDK.setRunMode(1);
    RDK.setCollisionActive(1);
    terminarRender=onCleanup(@() RDK.Render(true)); %#ok<NASGU>
    fprintf('REUTILIZANDO trayectoria validada: %d muestras; %.1f s; sin recalcular IK.\n', ...
        c.total,c.total*c.dt);
    colocar(1);
    reloj=tic;
    ultimo=1;
    while ultimo<c.total
        k=min(c.total,floor(toc(reloj)/c.dt)+1);
        if k>ultimo
            colocar(k);
            ultimo=k;
        else
            pause(min(c.dt/4,0.005));
        end
    end
    disp('Finalizado. Puedes ejecutar otra vez pruebatocada(''tocar'').');

    function colocar(k)
        previoB=bow.Joints(); previoF=finger.Joints();
        RDK.Render(false);
        bow.setJoints(c.QB(:,k)); finger.setJoints(c.QF(:,k));
        RDK.Update();
        if RDK.Collisions()>0
            bow.setJoints(previoB); finger.setJoints(previoF); RDK.Update();
            error('Chelo:ColisionCache', ...
                'Colision durante repeticion, muestra %d. Ejecuta montar para revalidar.',k);
        end
        RDK.Render(true);
    end
end

function borrarTemporalCache(ruta)
    if isfile(ruta), delete(ruta); end
end

function [s,sd,sdd]=quinticoChelo(u)
    u=min(1,max(0,u));
    s=u.^3.*(10+u.*(-15+6*u));
    sd=30*u.^2.*(1-u).^2;
    sdd=60*u.*(1-u).*(1-2*u);
end

function modelo=modeloCinematicoChelo(robot,verbose)
    % Identifica el modelo cinematico propio del UR3 contra SolveFK de RoboDK:
    %   H = L * DH(q;P) * C
    % L = base (rotacion+traslacion), C = giro fijo de la brida, P = a/d/offsets del DH.
    % Etapa 1: busqueda discreta de C (24 rotaciones) para tener una semilla.
    % Etapa 2: ajuste continuo (LM) de 18 parametros con 40 poses.
    % Validacion: 15 poses distintas. Si el error es pequeno se usa el modelo propio.
    if nargin<2, verbose=false; end
    flujo=RandStream('mt19937ar','Seed',37);
    qs=[zeros(1,6); 0 -90 -90 0 90 0; 25 -70 45 -30 60 15; ...
        -40 -110 -60 25 -50 80; 70 -30 80 -100 40 -35; ...
        360*rand(flujo,35,6)-180];
    qv=360*rand(flujo,15,6)-180;
    Hr=fkRealPoses(robot,qs); Hv=fkRealPoses(robot,qv);
    P0=dhParamUR3Chelo();
    n=size(qs,1); Hn=zeros(4,4,n);
    for k=1:n, Hn(:,:,k)=dhUR3Chelo(deg2rad(qs(k,:)),P0); end
    % --- Etapa 1: semilla discreta ---
    mejor=inf; Lb=eye(4); Cb=eye(4); epD=NaN; erD=NaN;
    ordenes=perms(1:3);
    for i=1:size(ordenes,1)
        for signos=0:7
            C=eye(4); S=eye(3); S=S(:,ordenes(i,:));
            C(1:3,1:3)=S*diag(2*bitget(signos,1:3)-1);
            if det(C(1:3,1:3))<0, continue; end
            L=Hr(:,:,1)/(Hn(:,:,1)*C);
            [ep,er]=errorModeloChelo(L,C,Hn,Hr);
            costo=ep+100*er;
            if costo<mejor, mejor=costo; Lb=L; Cb=C; epD=ep; erD=er; end
        end
    end
    % --- Etapa 2: ajuste continuo ---
    x0=[P0.a(2:3) P0.d(4:6) zeros(1,4) ...
        logRotacionChelo(Lb(1:3,1:3)).' Lb(1:3,4).' logRotacionChelo(Cb(1:3,1:3)).'].';
    fun=@(x) residuoModeloChelo(x,P0,qs,Hr);
    [x,~]=lmGenericoChelo(fun,x0,80);
    [P,L,C]=desempaquetarModeloChelo(x,P0);
    [epF,erF]=errorModeloPoses(L,C,P,qs,Hr);
    [epV,erV]=errorModeloPoses(L,C,P,qv,Hv);
    ok=epV<0.02 && erV<2e-5 && epF<0.02 && erF<2e-5;
    modelo=struct('usarDH',ok,'base',eye(4),'brida',eye(4),'P',P0);
    if ok
        modelo.base=L; modelo.brida=C; modelo.P=P;
    end
    fprintf('  Modelo DH de %s: %s (semilla discreta %.2f mm; ajuste %.4f mm / %.1e rad; validacion %.4f mm / %.1e rad).\n', ...
        robot.Name(),ternario(ok,'ACTIVO','NO coincide, se usa IK nativa'),epD,epF,erF,epV,erV);
    if verbose || ~ok
        fprintf('    Parametros ajustados vs nominales (mm):\n');
        fprintf('      a2 %.3f (%.2f)  a3 %.3f (%.2f)\n',x(1),P0.a(2),x(2),P0.a(3));
        fprintf('      d4 %.3f (%.2f)  d5 %.3f (%.2f)  d6 %.3f (%.2f)\n',x(3),P0.d(4),x(4),P0.d(5),x(5),P0.d(6));
        fprintf('      offsets de junta 2..5 (grados): %.4f %.4f %.4f %.4f\n',rad2deg(x(6:9)));
        fprintf('      base L: rotvec(grados) [%.2f %.2f %.2f], traslacion [%.2f %.2f %.2f] mm\n', ...
            rad2deg(x(10:12)),x(13:15));
        fprintf('      brida C: rotvec(grados) [%.2f %.2f %.2f]\n',rad2deg(x(16:18)));
    end
    if ~ok
        warning('Chelo:ModeloDH', ...
            '%s: el DH ajustado aun no reproduce RoboDK (val %.3f mm / %.1e rad); se usara IK nativa como semilla y LM acotado.', ...
            robot.Name(),epV,erV);
    end
end

function s=ternario(c,a,b)
    if c, s=a; else, s=b; end
end

function Hr=fkRealPoses(robot,Q)
    Hr=zeros(4,4,size(Q,1));
    for k=1:size(Q,1)
        H=robot.SolveFK(Q(k,:).');
        assert(isequal(size(H),[4 4]) && all(isfinite(H(:))),'Chelo:ModeloDH','SolveFK no devolvio una pose valida.');
        Hr(:,:,k)=H;
    end
end

function P=dhParamUR3Chelo()
    P=struct('a',[0 -243.65 -213.25 0 0 0], ...
        'd',[151.9 0 0 112.35 85.35 81.9], ...
        'alfa',[pi/2 0 0 pi/2 -pi/2 0],'off',zeros(1,6));
end

function [P,L,C]=desempaquetarModeloChelo(x,P0)
    P=P0;
    P.a=[0 x(1) x(2) 0 0 0];
    P.d=[P0.d(1) 0 0 x(3) x(4) x(5)];
    P.off=[0 x(6:9).' 0];
    L=eye(4); L(1:3,1:3)=rotvecChelo(x(10:12)); L(1:3,4)=x(13:15);
    C=eye(4); C(1:3,1:3)=rotvecChelo(x(16:18));
end

function R=rotvecChelo(v)
    v=v(:); th=norm(v);
    if th<1e-12, R=eye(3); return; end
    k=v/th; K=[0 -k(3) k(2);k(3) 0 -k(1);-k(2) k(1) 0];
    R=eye(3)+sin(th)*K+(1-cos(th))*(K*K);
end

function r=residuoModeloChelo(x,P0,Q,Hr)
    [P,L,C]=desempaquetarModeloChelo(x,P0);
    n=size(Q,1); r=zeros(6*n,1);
    for k=1:n
        F=L*dhUR3Chelo(deg2rad(Q(k,:)),P)*C;
        H=Hr(:,:,k);
        r(6*k-5:6*k)=[H(1:3,4)-F(1:3,4); 100*logRotacionChelo(H(1:3,1:3)*F(1:3,1:3).')];
    end
end

function [ep,er]=errorModeloChelo(L,C,Hn,Hr)
    ep=0; er=0;
    for k=1:size(Hr,3)
        F=L*Hn(:,:,k)*C; H=Hr(:,:,k);
        ep=max(ep,norm(H(1:3,4)-F(1:3,4)));
        er=max(er,norm(logRotacionChelo(H(1:3,1:3)*F(1:3,1:3).')));
    end
end

function [ep,er]=errorModeloPoses(L,C,P,Q,Hr)
    ep=0; er=0;
    for k=1:size(Q,1)
        F=L*dhUR3Chelo(deg2rad(Q(k,:)),P)*C; H=Hr(:,:,k);
        ep=max(ep,norm(H(1:3,4)-F(1:3,4)));
        er=max(er,norm(logRotacionChelo(H(1:3,1:3)*F(1:3,1:3).')));
    end
end

function [x,costo]=lmGenericoChelo(fun,x,maxIter)
    lambda=1e-2; h=1e-6;
    r=fun(x); costo=r.'*r;
    for it=1:maxIter %#ok<NASGU>
        J=zeros(numel(r),numel(x));
        for j=1:numel(x)
            xp=x; xm=x; xp(j)=xp(j)+h; xm(j)=xm(j)-h;
            J(:,j)=(fun(xp)-fun(xm))/(2*h);
        end
        A=J.'*J; g=J.'*r; mejora=false;
        for t=1:8 %#ok<NASGU>
            paso=-(A+lambda*diag(max(diag(A),1e-9)))\g;
            rn=fun(x+paso); cn=rn.'*rn;
            if cn<costo
                x=x+paso; r=rn; costo=cn; lambda=max(1e-12,lambda/5); mejora=true; break
            else
                lambda=lambda*10;
            end
        end
        if ~mejora || costo<1e-14, break; end
    end
end

function H=dhUR3Chelo(q,P)
    if nargin<2, P=dhParamUR3Chelo(); end
    H=eye(4);
    for k=1:6
        t=q(k)+P.off(k);
        c=cos(t); s=sin(t); ca=cos(P.alfa(k)); sa=sin(P.alfa(k));
        H=H*[c -s*ca s*sa P.a(k)*c; s c*ca -c*sa P.a(k)*s; ...
            0 sa ca P.d(k); 0 0 0 1];
    end
end

function H=fkLMChelo(robot,modelo,q)
    if modelo.usarDH
        H=modelo.base*dhUR3Chelo(q,modelo.P)*modelo.brida;
    else
        H=robot.SolveFK(rad2deg(q));
    end
end

function [e,ep,er]=residuoLMChelo(robot,modelo,Hd,q)
    H=fkLMChelo(robot,modelo,q);
    ep=Hd(1:3,4)-H(1:3,4);
    er=logRotacionChelo(Hd(1:3,1:3)*H(1:3,1:3)');
    e=[ep/100; er]; % Escala de longitud 100 mm; articulaciones en radianes.
end

function v=logRotacionChelo(R)
    c=max(-1,min(1,(trace(R)-1)/2)); theta=acos(c);
    w=[R(3,2)-R(2,3);R(1,3)-R(3,1);R(2,1)-R(1,2)];
    if theta<1e-7
        v=w/2;
    elseif pi-theta<1e-5
        [V,D]=eig((R+R')/2); [~,i]=max(real(diag(D)));
        eje=real(V(:,i)); eje=eje/norm(eje);
        if dot(eje,w)<0, eje=-eje; end
        v=theta*eje;
    else
        v=theta*w/(2*sin(theta));
    end
end

function [qDeg,ok]=ikLMChelo(robot,modelo,Hd,semilla,lo,hi)
    q=deg2rad(semilla(:)); lo=deg2rad(lo(:)); hi=deg2rad(hi(:));
    ok=false; qDeg=semilla(:);
    if numel(q)~=6 || any(~isfinite(q)), return; end
    q=min(hi,max(lo,q)); lambda=1e-3; h=1e-5;
    maxIter=60;
    if ~modelo.usarDH, maxIter=4; end
    for iter=1:maxIter
        drawnow limitrate
        [e,ep,er]=residuoLMChelo(robot,modelo,Hd,q);
        if norm(ep)<=1e-3 && norm(er)<=1e-6
            ok=true; break
        end
        J=zeros(6);
        for j=1:6
            qp=q; qm=q; qp(j)=qp(j)+h; qm(j)=qm(j)-h;
            J(:,j)=(residuoLMChelo(robot,modelo,Hd,qp)- ...
                residuoLMChelo(robot,modelo,Hd,qm))/(2*h);
        end
        A=J'*J; D=diag(max(diag(A),1e-8)); g=J'*e;
        paso=-(A+lambda*D)\g;
        if any(~isfinite(paso)), break; end
        paso=paso*min(1,deg2rad(5)/max(norm(paso,inf),eps));
        prueba=min(hi,max(lo,q+paso)); paso=prueba-q;
        en=residuoLMChelo(robot,modelo,Hd,prueba);
        pred=-g'*paso-0.5*paso'*A*paso;
        rho=(0.5*(e'*e-en'*en))/max(pred,eps);
        if rho>0 && norm(en)<norm(e)
            q=prueba;
            lambda=max(1e-12,lambda*max(1/3,1-(2*rho-1)^3));
        else
            lambda=min(1e12,lambda*5);
        end
    end
    [~,ep,er]=residuoLMChelo(robot,modelo,Hd,q);
    ok=norm(ep)<=1e-3 && norm(er)<=1e-6;
    qDeg=rad2deg(q);
end

function generarCheloMedido(destino,m)
    if ~isfolder(destino), mkdir(destino); end
    % Perfil aproximado, cotas medidas exactas: largo, ancho maximo y cintura.
    z=m.pica+[0 35 110 210 280 345 410 480 570 650 690];
    w=[80 145 m.anchoCaja/2 185 140 m.cintura/2 125 165 170 140 75];
    contorno=[-w(:) z(:); flipud([w(:) z(:)])];
    cuerpo=extruirPerfil(contorno,-m.fondo/2,m.fondo/2);
    escribirMalla(fullfile(destino,'chelo_cuerpo.stl'),cuerpo);
    zp=m.pica+m.baseAPuente; zf=zp+m.finAPuente; zn=zf+m.diapason;
    contorno=[-m.anchoFin/2 zf;m.anchoFin/2 zf;m.anchoNut/2 zn;-m.anchoNut/2 zn];
    diapa=extruirPerfil(contorno,m.altoDiapason-12,m.altoDiapason);
    % Plano superior sube 5 mm hacia la cejilla; mismos valores en los objetivos.
    diapa(:,2)=diapa(:,2)+(m.altoNut-m.altoDiapason)*(diapa(:,3)-zf)/m.diapason;
    escribirMalla(fullfile(destino,'chelo_diapason.stl'),diapa);
    puente=[m.xPuente;m.fondo/2+m.hPuente;zp*ones(1,4)];
    nut=[m.xNut;m.altoNut*ones(1,4);zn*ones(1,4)];
    cuerda=zeros(0,3);
    for i=1:4
        cuerda=[cuerda;cilindroTri(puente(:,i).',nut(:,i).',0.5)]; %#ok<AGROW>
    end
    escribirMalla(fullfile(destino,'chelo_cuerdas.stl'),cuerda);
    zCordal=zf-m.finACordal;
    perfilPuente=[-32 m.fondo/2;32 m.fondo/2;32 m.fondo/2+60; ...
        fliplr(m.xPuente).' m.fondo/2+fliplr(m.hPuente).';-32 m.fondo/2+60];
    puenteMalla=extruirPerfil(perfilPuente,zp-2.5,zp+2.5);
    puenteMalla=puenteMalla(:,[1 3 2]);
    detalles=[cajaTri([0 m.fondo/2+30 zCordal],[60 12 30]); ...
        puenteMalla; ...
        cajaTri([0 55 (m.pica+m.caja+zn)/2],[27 25 zn-(m.pica+m.caja)]); ...
        cajaTri([0 50 (zn+m.pica+m.instrumento)/2],[45 50 m.pica+m.instrumento-zn])];
    escribirMalla(fullfile(destino,'chelo_detalles.stl'),detalles);
    % Cilindro elevado y cono hasta Z=0: el pivote permanece exactamente en suelo.
    pica=cilindroTri([0 0 6],[0 0 m.pica],5);
    for a=0:15
        u=a*2*pi/16; v=(a+1)*2*pi/16;
        pica=[pica;0 0 0;5*cos(v) 5*sin(v) 6;5*cos(u) 5*sin(u) 6]; %#ok<AGROW>
    end
    escribirMalla(fullfile(destino,'chelo_pica.stl'),pica);
    assert(abs((zn-zCordal)-m.nutACordalReportado)<=40, ...
        'Medidas longitudinales incompatibles: revisar cejilla/cordal.');
end

function tri=extruirPerfil(P,y0,y1)
    % P=[X Z], poligono simple. Triangulacion restringida para cintura concava.
    n=size(P,1); E=[(1:n)' [2:n 1]'];
    dt=delaunayTriangulation(P,E); F=dt.ConnectivityList(isInterior(dt),:);
    A=[P(:,1) y0*ones(n,1) P(:,2)]; B=A; B(:,2)=y1;
    tri=zeros(0,3);
    for k=1:size(F,1)
        f=F(k,:);
        if cross2(P(f(2),:)-P(f(1),:),P(f(3),:)-P(f(1),:))<0, f=f([1 3 2]); end
        tri=[tri;A(f,:);B(f([1 3 2]),:)]; %#ok<AGROW>
    end
    % Orientacion exterior de las caras laterales.
    area=sum(P(:,1).*P([2:n 1],2)-P([2:n 1],1).*P(:,2));
    for i=1:n
        j=mod(i,n)+1;
        t=[A(i,:);B(j,:);A(j,:);A(i,:);B(i,:);B(j,:)];
        if area>0, t=t([1 3 2 4 6 5],:); end
        tri=[tri;t]; %#ok<AGROW>
    end
end
function z=cross2(a,b)
    z=a(1)*b(2)-a(2)*b(1);
end

function [P,A,B]=objetivosMedidos(i,s,NUT,BR,m,gap)
    t=NUT(:,i)-BR(:,i); t=t/norm(t);
    if i==1, d=BR(:,2)-BR(:,1);
    elseif i==4, d=BR(:,4)-BR(:,3);
    else
        d1=BR(:,i)-BR(:,i-1); d2=BR(:,i+1)-BR(:,i);
        d=d1/norm(d1)+d2/norm(d2);
    end
    x=d-t*dot(t,d); x=x/norm(x); y=cross(t,x); y=y/norm(y);
    A=[x y t];
    % Parada ideal sobre cuerda: longitud vibrante de los extremos, no 780 mm.
    f=1-2^(-max(s,0)/12); P=NUT(:,i)+f*(BR(:,i)-NUT(:,i));
    zf=BR(3,i)+m.finAPuente;
    assert(P(3)>=zf,'Chelo:NotaFueraDiapason','La nota excede el diapason medido.');
    yTab=m.altoDiapason+(m.altoNut-m.altoDiapason)*(P(3)-zf)/m.diapason;
    P(2)=yTab+gap;
    % A define el plano de arco por cuerda; el disco usa la normal del diapason.
    B=BR(:,i)+30*t;
end

function R=interpolarMarco(A,B,u)
    x=(1-u)*A(:,1)+u*B(:,1); z=(1-u)*A(:,3)+u*B(:,3);
    z=z/norm(z); x=x-z*dot(z,x); x=x/norm(x); y=cross(z,x);
    R=[x y z];
end

function comprobarMesaMedida(root,H,cfg)
    for nombre={'chelo_cuerpo.stl','chelo_diapason.stl','chelo_detalles.stl'}
        V=leerMalla(fullfile(root,'modelos',nombre{1}));
        V=V*H(1:3,1:3).'+H(1:3,4).';
        assert(min(V(:,3))>=0,'Chelo:Suelo','El instrumento atraviesa el suelo.');
        for j=1:3:size(V,1)
            P=recortarZ(V(j:j+2,:),cfg.zMesa-cfg.espesor,true);
            P=recortarZ(P,cfg.zMesa,false);
            if ~isempty(P)
                assert(min(P(:,2))>cfg.yBorde,'Chelo:Mesa', ...
                    'El chelo invade el tablero con este angulo: revisar inclinacion o distanciaPicaBorde.');
            end
        end
    end
end

function [xNuevo,cfg]=calibrarCheloConDedo(xActual,cfg,m,beta,gap,Hdisco,lev,cuerdas,maxAjuste,root)
    % (Desactivado por defecto en R38: calibrar_chelo_con_dedo=false.)
    % Mueve el chelo en x e y (inclinacion y pica en suelo se conservan) para que el
    % centro del disco, en la pose de la foto, quede exactamente donde lo pondria el
    % planificador al tocar el diapason entre las cuerdas indicadas. La posicion a lo
    % largo del mastil sale de la altura del disco en la foto.
    xNuevo=xActual;
    Cw=Hdisco(1:3,4);
    zp=m.pica+m.baseAPuente; zf=zp+m.finAPuente; zn=zf+m.diapason;
    xN=mean(m.xNut(cuerdas)); xP=mean(m.xPuente(cuerdas));
    nT=[0;1;-(m.altoNut-m.altoDiapason)/m.diapason]; nT=nT/norm(nT);
    Rm=[[1;0;0] nT cross([1;0;0],nT)];
    Hc=contacto_disco([0;0;0],beta,0);
    off=Rm*Hc(1:3,4);
    c=cosd(cfg.angulo); s=sind(cfg.angulo);
    cl=@(zl) centroLocalDisco(zl,xN,xP,zp,zf,zn,m,gap,lev,nT,off);
    h=@(zl) alturaMundoDisco(cl(zl),s,c)-(Cw(3)-cfg.elevacion);
    a=zf+5; b=zn-5;
    if h(a)*h(b)>0
        warning('Chelo:CalibDedo','La altura del disco en la foto (%.0f mm) cae fuera del diapason: sin calibrar.',Cw(3));
        return
    end
    zl=fzero(h,[a b]);
    q=cl(zl);
    px=Cw(1)-q(1);
    yMundo=Cw(2)-(c*q(2)-s*q(3));
    nuevo=cfg; nuevo.desfaseY=yMundo-(cfg.yBorde+cfg.distanciaPicaBorde);
    dx=px-xActual; dy=nuevo.desfaseY-cfg.desfaseY;
    sEq=-12*log2(max(1e-9,1-(zn-zl)/(zn-zp)));
    fprintf('Calibracion con el disco de la foto: contacto a %.0f mm de la base del mastil (%.1f semitonos desde la cejilla).\n',zl-zf,sEq);
    fprintf('  Correccion necesaria del chelo: dx=%.1f mm, dy=%.1f mm.\n',dx,dy);
    if hypot(dx,dy)>maxAjuste
        warning('Chelo:CalibDedo',['La correccion (%.0f mm) supera max_ajuste_chelo_mm: no se aplica. ' ...
            'Revisa yBases, distanciaPicaEsquina, altura del diapason o qFotoDedo.'],hypot(dx,dy));
        return
    end
    try
        Hn=poseCheloPiso(px,'',nuevo);
        comprobarMesaMedida(root,Hn,nuevo);
    catch err
        warning('Chelo:CalibMesa','La correccion invadiria la mesa o el suelo (%s): no se aplica.',err.message);
        return
    end
    xNuevo=px; cfg=nuevo;
    fprintf('  Correccion aplicada.\n');
end

function cl=centroLocalDisco(zl,xN,xP,zp,zf,zn,m,gap,lev,nT,off)
    f=(zn-zl)/(zn-zp);
    P=[xN+f*(xP-xN); 0; zl];
    P(2)=m.altoDiapason+(m.altoNut-m.altoDiapason)*(zl-zf)/m.diapason+gap;
    cl=P+lev*nT+off;
end

function z=alturaMundoDisco(cl,s,c)
    z=s*cl(2)+c*cl(3);
end