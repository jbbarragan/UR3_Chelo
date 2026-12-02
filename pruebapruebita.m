function chelo_dos_ur3(modo)
    % chelo_dos_ur3('montar') configura la estacion; sin argumento simula.
    % Unidades: mm, grados, segundos. SOLO animacion en RoboDK.
    if nargin==0, modo='simular'; end
    assert(any(strcmp(modo,{'montar','simular'})),'Modo: montar o simular');
    assert(exist('Robolink','class')==8,'Agrega la carpeta API/Matlab al path.');
    RDK=Robolink; RDK.setRunMode(1); % RUNMODE_SIMULATE: nunca conectar a hardware
    root=fileparts(mfilename('fullpath'));
    bow=RDK.Item('UR3_ARCO',2); finger=RDK.Item('UR3_DEDO',2);
    assert(bow.Valid() && finger.Valid(),'Importa dos UR3 y nombrarlos UR3_ARCO y UR3_DEDO.');
    world=RDK.Item('CELDA_CHELO',3);
    if ~world.Valid(), world=RDK.AddFrame('CELDA_CHELO'); end
    world.setPoseAbs(eye(4));

    % Dos bases elevadas independientes; no desplazar el mundo de trabajo.
    altura_bases_mm = 600; % Altura comun de ambas bases respecto a CELDA_CHELO
    placebase(bow,'BASE_ARCO',T([480 380 altura_bases_mm]));
    placebase(finger,'BASE_DEDO',T([-280 300 altura_bases_mm]));
    bow.setPoseFrame(world); finger.setPoseFrame(world);

    % TCP a 100 mm de la brida, eje Z herramienta hacia las cuerdas.
    toolPose=T([0 0 100]);
    tb=RDK.Item('TCP_ARCO',4); tf=RDK.Item('TCP_DEDO',4);
    if ~tb.Valid(), tb=bow.AddTool(toolPose,'TCP_ARCO'); end
    if ~tf.Valid(), tf=finger.AddTool(toolPose,'TCP_DEDO'); end
    tb.setPoseTool(toolPose); tf.setPoseTool(toolPose);
    bow.setPoseTool(tb); finger.setPoseTool(tf);
    assert(norm(bow.PoseTool()-toolPose,'fro')<1e-6,'TCP_ARCO incorrecto');
    assert(norm(finger.PoseTool()-toolPose,'fro')<1e-6,'TCP_DEDO incorrecto');
    fprintf('Revision 4: bases a igual altura y TCP comprobados.\n');

    body=loadmesh('chelo_cuerpo.stl','CHELO_CUERPO',world,[0.55 0.22 0.06 1]);
    neck=loadmesh('chelo_diapason.stl','CHELO_DIAPASON',world,[0.07 0.07 0.07 1]);
    strings=loadmesh('chelo_cuerdas.stl','CHELO_CUERDAS',world,[0.8 0.8 0.8 1]);
    loadmesh('chelo_detalles.stl','CHELO_DETALLES',world,[0.3 0.15 0.05 1]);
    mb=loadmesh('arco.stl','ARCO_GEOMETRIA',tb,[0.65 0.4 0.18 1]);
    mf=loadmesh('dedo.stl','DEDO_GEOMETRIA',tf,[0.2 0.45 0.8 1]);
    RDK.setCollisionActive(1);

    % Excepciones de contacto deliberado, solo geometria de herramientas/cuerdas.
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

    % Activar explicitamente robot-robot y robot-chelo (cada eslabon).
    for a=0:6
        for b=0:6
            RDK.setCollisionActivePair(1,bow,finger,a,b);
        end
        for obj={body,neck,strings}
            RDK.setCollisionActivePair(1,bow,obj{1},a,0);
            RDK.setCollisionActivePair(1,finger,obj{1},a,0);
        end
    end

    if strcmp(modo,'montar')
        RDK.Render(true);
        disp('Montaje listo. Revisa mapa de colisiones y guarda como .rdk.');
        return
    end

    % Cuerda Re3: x=-6 mm en este modelo. Escala corta.
    semitonos=[0 2 4 5 7 5 4 2 0]; duracion=1.5; dt=0.04;
    N=round(duracion/dt); dt=duracion/N;
    total=N*numel(semitonos); QB=zeros(6,total); QF=QB;
    FBpath=zeros(4,4,total); FFpath=FBpath;
    R=[1 0 0;0 0 -1;0 1 0]; % X arco horizontal, Y vertical, Z hacia chelo
    qB=bow.Joints(); qF=finger.Joints(); qB=qB(:); qF=qF(:);
    qOrigB=qB; qOrigF=qF;
    cleanup=onCleanup(@() RDK.Render(true)); %#ok<NASGU>
    RDK.Render(false);

    % Generar objetivos antes de elegir una configuracion articular.
    lastZ=1100-690*(1-2^(-2/12)); k=0;
    for n=1:numel(semitonos)
        s=semitonos(n); newZ=1100-690*(1-2^(-max(s,2)/12));
        for j=1:N
            k=k+1; u=(j-1)/(N-1);
            % 30%% inicial: arco separado, levantar/desplazar/bajar dedo.
            f=min(u/0.30,1); sm=@(v) v.*v.*(3-2*v);
            z=lastZ+(newZ-lastZ)*sm(f);
            lift=10*sin(pi*f)^2;
            if s==0, lift=10; end
            xString=-6; yf=115-30*(z-410)/690;
            pf=[xString yf+lift z];
            % La empunadura se mueve 120 mm; cuerda permanece dentro del arco.
            v=max(0,min((u-0.30)/0.70,1));
            xb=240+(-1)^(n-1)*(-60+120*sm(v));
            pb=[xb 115-30*(440-410)/690+8*(1-sm(f)) 440];
            HB=T(pb); HB(1:3,1:3)=R;
            HF=T(pf); HF(1:3,1:3)=R;
            FBpath(:,:,k)=bow.PoseAbs()\HB/toolPose;
            FFpath(:,:,k)=finger.PoseAbs()\HF/toolPose;
        end
        lastZ=newZ;
    end

    logpath=fullfile(root,'diagnostico_chelo.txt');
    fid=fopen(logpath,'w');
    assert(fid>=0,'No se pudo escribir diagnostico_chelo.txt');
    logCleanup=onCleanup(@() fclose(fid)); %#ok<NASGU>
    report('Revision 4. Altura comun de bases: %.1f mm. %d muestras.\n',altura_bases_mm,total);
    AA=candidates(bow,FBpath(:,:,1),qOrigB);
    BB=candidates(finger,FFpath(:,:,1),qOrigF);

    % Probar trayectorias completas: no aceptar solo la primera postura libre.
    found=false; attempt=0; bestK=0; bestB=qOrigB; bestF=qOrigF;
    for ia=1:size(AA,2)
        for ib=1:size(BB,2)
            attempt=attempt+1;
            qB=AA(:,ia); qF=BB(:,ib); valid=true;
            report('Intento %d/%d (rama arco %d, dedo %d)\n', ...
                attempt,size(AA,2)*size(BB,2),ia,ib);
            for k=1:total
                if k>1
                    try
                        qB=solve(bow,FBpath(:,:,k),qB);
                        qF=solve(finger,FFpath(:,:,k),qF);
                    catch err
                        % Los fallos de conexion/API no son fallos de planificacion.
                        if ~strcmp(err.identifier,'Chelo:Plan'), rethrow(err); end
                        report('  Descartado en muestra %d: %s\n',k,err.message);
                        valid=false; break
                    end
                end
                bow.setJoints(qB); finger.setJoints(qF);
                % Actualizar tambien geometria hija con render desactivado.
                RDK.Update();
                nc=RDK.Collisions();
                if k>=bestK, bestK=k; bestB=qB; bestF=qF; end
                if nc>0
                    names=collisionnames();
                    report('  Descartado en muestra %d: %d pares; %s\n',k,nc,names);
                    valid=false; break
                end
                QB(:,k)=qB; QF(:,k)=qF;
                if mod(k,N)==0
                    report('  Nota %d/%d comprobada.\n',k/N,numel(semitonos));
                end
            end
            if valid, found=true; break; end
        end
        if found, break; end
    end

    if ~found
        bow.setJoints(bestB); finger.setJoints(bestF); RDK.Update();
        RDK.Render(true);
        report('Sin trayectoria aceptada. Postura de diagnostico: muestra %d.\n',bestK);
        report('ARCO: %s\nDEDO: %s\n',mat2str(bestB',4),mat2str(bestF',4));
        error('Chelo:NoPlan', ...
            'Ninguna rama probada completa la secuencia. Envia diagnostico_chelo.txt.');
    end
    report('Aceptada: intento %d, %d muestras sin colision segun mapa activo.\n',attempt,total);
    save(fullfile(root,'trayectoria_verificada.mat'),'QB','QF','dt','semitonos');

    % Restaurar y situar en primer fotograma: no se simula aproximacion desde home.
    bow.setJoints(qOrigB); finger.setJoints(qOrigF);
    fprintf('Reproduciendo. Ctrl+C detiene MATLAB.\n');
    % Cada pareja se actualiza con render desactivado: mismo fotograma visual.
    % No es sincronizacion de controladores reales ni una ejecucion MoveL.
    for k=1:total
        ticFrame=tic;
        RDK.Render(false); bow.setJoints(QB(:,k)); finger.setJoints(QF(:,k));
        RDK.Render(true); pause(max(0,dt-toc(ticFrame)));
    end
    disp('Finalizado. Guarda la estacion como UR3_Chelo.rdk en RoboDK.');

    function report(varargin)
        fprintf(varargin{:}); fprintf(fid,varargin{:});
    end

    function names=collisionnames()
        items=RDK.CollisionItems(); labels=cell(1,numel(items));
        for ii=1:numel(items), labels{ii}=items{ii}.Name(); end
        names=strjoin(labels,', ');
    end

    function placebase(robot,name,desired)
        % setPose(robot) mueve el TCP. Solo se desplaza el MARCO padre.
        base=RDK.Item(name,3);
        if ~base.Valid(), base=RDK.AddFrame(name,world); end
        base.setParent(world); base.setPose(eye(4));
        robot.setParent(base);
        % Compensar cualquier offset de montaje conservado al cambiar el padre.
        relative=base.PoseAbs()\robot.PoseAbs();
        base.setPoseAbs(desired/relative);
        actual=robot.PoseAbs();
        assert(norm(actual-desired,'fro')<1e-5,'No se pudo colocar la base de %s.',robot.Name());
        fprintf('%s base: [%.1f %.1f %.1f] mm\n',robot.Name(),actual(1:3,4));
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
        if ~obj.Valid(), obj=RDK.AddFile(fullfile(root,'modelos',file),parent); end
        obj.setName(name); obj.setParent(parent); obj.setPose(eye(4)); obj.setColor(color);
    end

    function q=solve(robot,H,prev)
        q=robot.SolveIK(H,prev); q=q(:);
        assert(numel(q)>=6,'Chelo:Plan','Pose fuera del alcance; reajusta base o herramienta.');
        q=q(1:6);
        [lo,hi]=robot.JointLimits();
        q=wraplimits(q,prev,lo,hi);
        verifyfk(robot,H,q);
        assert(all(q>=lo(:)-1e-6 & q<=hi(:)+1e-6),'Chelo:Plan','Limite articular excedido.');
        assert(max(abs(q-prev))<12,'Chelo:Plan','Salto de rama/singularidad; reajusta montaje.');
    end

    function Q=candidates(robot,H,prev)
        Q=[]; seeds=prev;
        for j1=[-180 -90 0 90 180]
            for j3=[-100 100]
                for j5=[-90 90]
                    seeds(:,end+1)=[j1;-90;j3;-90;j5;0]; %#ok<AGROW>
                end
            end
        end
        [lo,hi]=robot.JointLimits();
        for i=1:size(seeds,2)
            q=robot.SolveIK(H,seeds(:,i)); q=q(:);
            if numel(q)<6, continue; end
            q=wraplimits(q(1:6),prev,lo,hi);
            if all(isfinite(q)) && all(q>=lo(:) & q<=hi(:))
                verifyfk(robot,H,q); Q(:,end+1)=q; %#ok<AGROW>
            end
        end
        assert(~isempty(Q),'Sin IK para %s. Brida respecto a base: X=%.1f Y=%.1f Z=%.1f mm.', ...
            robot.Name(),H(1,4),H(2,4),H(3,4));
        Q=unique(round(Q'*1e6)/1e6,'rows')';
        [~,order]=sort(sum((Q-prev).^2,1)); Q=Q(:,order);
    end
end

function H=T(p)
    H=eye(4); H(1:3,4)=p(:);
end