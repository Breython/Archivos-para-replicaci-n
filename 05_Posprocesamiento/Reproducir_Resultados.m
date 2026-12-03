function estado = Reproducir_Resultados(modo)
% REPRODUCIR_RESULTADOS  Posprocesamiento de registros definitivos.
% Reproducir_Resultados('todo') o 'individual', 'comparacion', 'ablacion',
% 'robustez', 'energia', 'esfuerzos', 'dinamica'. No ejecuta cosimulacion.
% Los registros originales son de solo lectura. Secciones independientes.
if nargin<1, modo='todo'; end
modo=validatestring(modo,{'todo','individual','comparacion','ablacion','robustez','energia','esfuerzos','dinamica'});
base=fileparts(mfilename('fullpath')); raiz=fileparts(base);
control=fullfile(raiz,'03_Control'); modelado=fullfile(raiz,'02_Modelado');
assert(isfolder(control)&&isfolder(modelado),'Colocar este archivo en 05_Posprocesamiento, dentro del repositorio.');
salida=fullfile(base,'resultados',datestr(now,'yyyymmdd_HHMMSSFFF'));
if ~isfolder(salida), mkdir(salida); end
I=fullfile(control,'integral','out1.mat'); N=fullfile(control,'no_integral','out1.mat');
A=fullfile(control,'ablacion_ki0','out1_ki0.mat'); R=fullfile(control,'robustez','robusto0.mat');
P=fullfile(control,'robustez','out1robusto10.mat');
archivos={I,N,A,R,P}; casos={'integral','no_integral_reajustado','ablacion_ki0','robustez_nominal','robustez_10pct'};
registro=fullfile(base,'datos_validacion','Registro_Validacion_Energetica.mat');
procesado=fullfile(base,'datos_validacion','Referencia_Validacion_Energetica.mat');
modelo=fullfile(control,'robustez','backes_int_robustez.slx');
secciones={'individual','comparacion','ablacion','robustez','energia','esfuerzos','dinamica'};
if ~strcmp(modo,'todo'), secciones={modo}; end
estado=table('Size',[0 3],'VariableTypes',{'string','string','string'},'VariableNames',{'Seccion','Estado','Detalle'});
vis=get(groot,'DefaultFigureVisible'); set(groot,'DefaultFigureVisible','off');
restaurar=onCleanup(@()set(groot,'DefaultFigureVisible',vis)); %#ok<NASGU>
fprintf('Salida: %s\n',salida);
for k=1:numel(secciones)
    sec=secciones{k}; carpeta=fullfile(salida,sec); mkdir(carpeta);
    try
        switch sec
            case 'individual'
                errores={};
                for j=1:numel(archivos)
                    try
                        c=fullfile(carpeta,casos{j}); mkdir(c);
                        graficar_individual(archivos{j},c);
                    catch ME
                        errores{end+1}=sprintf('%s: %s',casos{j},ME.message); %#ok<AGROW>
                    end
                end
                assert(isempty(errores),'%s',strjoin(errores,' | '));
            case 'comparacion'
                comparar_controladores(I,N,A,carpeta);
            case 'ablacion'
                comparar_ablacion(I,A,carpeta);
            case 'robustez'
                comparar_robustez(R,P,carpeta);
            case 'energia'
                S=load(registro,'logs','p');
                assert(isfield(S,'logs')&&isfield(S,'p'),'Se requieren logs y p del registro de validacion.');
                verificar_energia(S.logs,S.p,carpeta,procesado);
            case 'esfuerzos'
                verificar_esfuerzos(R,modelo,carpeta);
            case 'dinamica'
                verificar_dinamica(modelado,carpeta);
        end
        contrastes=dir(fullfile(carpeta,'Contraste_*.csv')); revisar=false;
        for j=1:numel(contrastes)
            C=readtable(fullfile(carpeta,contrastes(j).name),'TextType','string');
            if ismember('Estado',C.Properties.VariableNames)
                revisar=revisar||any(C.Estado=="Difiere"|C.Estado=="No disponible");
            end
        end
        if revisar
            estado(end+1,:)={string(sec),"Revisar","Existen diferencias frente a referencias publicadas"};
        else
            estado(end+1,:)={string(sec),"Ejecutado","Consultar verificaciones y CSV de la seccion"};
        end
    catch ME
        estado(end+1,:)={string(sec),"Error",string(ME.message)};
        fprintf(2,'ERROR %s: %s\n',sec,getReport(ME,'extended','hyperlinks','off'));
    end
    writetable(estado,fullfile(salida,'Estado_Ejecucion.csv'));
end
disp(estado); fprintf('Resultados en %s\n',salida);
if any(estado.Estado=="Error"), error('Hay secciones no completadas. Consultar Estado_Ejecucion.csv.'); end
end

%% Lectura de registros y analisis de cada configuracion
function [t,x]=scope_dato(o,n,k,obligatorio)
if nargin<4, obligatorio=true; end
t=[]; x=[];
try
    ds=o.get(n);
    if isa(ds,'Simulink.SimulationData.Dataset'), v=ds{k}.Values;
    elseif k==1, v=ds;
    else, error('No hay elemento %d',k); end
    if isa(v,'timeseries')
        t=double(v.Time(:)); d=double(v.Data);
        if v.IsTimeFirst, x=reshape(d,numel(t),[]); else, x=reshape(d,[],numel(t)).'; end
    elseif isstruct(v)&&isfield(v,'time')&&isfield(v,'signals')
        t=double(v.time(:)); d=double(v.signals.values); x=reshape(d,numel(t),[]);
    else, error('Formato no compatible: %s',class(v)); end
    assert(~isempty(t)&&all(isfinite(t))&&all(isfinite(x(:)))&&all(diff(t)>0),'Datos o tiempos invalidos');
catch ME
    if obligatorio, error('Scope %s (%d): %s',n,k,ME.message); end
    warning('Scope %s (%d) no disponible: %s',n,k,ME.message); t=[]; x=[];
end
end
function x=activos(x)
if size(x,2)==4, x=x(:,[1 3 4]);
elseif ~isempty(x)&&~ismember(size(x,2),[1 3]), error('Numero de canales no previsto'); end
end
function o=cargar(archivo)
assert(isfile(archivo),'Falta %s',archivo); a=load(archivo,'out');
assert(isfield(a,'out'),'No existe out en %s',archivo); o=a.out;
end
function S=leer_caso(archivo)
o=cargar(archivo);
[t,q]=scope_dato(o,'Posiciones',1); [td,qd]=scope_dato(o,'Posiciones',2);
assert(isequal(t,td)&&size(q,2)==4&&size(qd,2)==4,'Posiciones incompatibles');
S.t=t; S.q=activos(q); S.qd=activos(qd); S.e=S.q-S.qd;
[te,elog]=scope_dato(o,'Errores_Backsteping',1,false);
S.errorScope=NaN;
if ~isempty(te)&&isequal(t,te)&&size(elog,2)==4
    S.errorScope=max(abs(S.e-activos(elog)),[],'all');
    if S.errorScope>1e-8, warning('Error registrado distinto del reconstruido: %s',archivo); end
end
[S.tv,v]=scope_dato(o,'Velocidades',1,false); [tvd,vd]=scope_dato(o,'Velocidades',2,false);
S.v=activos(v); S.vd=activos(vd); S.tvd=tvd;
[S.tTorque,S.torque]=scope_dato(o,'Torque',1,false);
if size(S.torque,2)==3, S.torque=S.torque(:,[1 3 2]); else, S.torque=[]; end
[S.tp,Pe]=scope_dato(o,'Potencias',1); S.Pe=activos(Pe);
[S.tm,S.motor]=scope_dato(o,'Par_motores',1); S.motor=activos(S.motor);
[S.tpm,Pm]=scope_dato(o,'Potencia_mecanica',1,false); S.Pm=activos(Pm);
[S.tb,S.bus]=scope_dato(o,'Potencia_bus',1); assert(size(S.bus,2)==1,'Bus no escalar');
[S.te,Ec]=scope_dato(o,'EconsyEreg',1); [tr,Er]=scope_dato(o,'EconsyEreg',2);
assert(isequal(S.te,tr),'Acumuladores no sincronizados');
S.Ec=activos(Ec); S.Er=activos(Er); S.En=sum(S.Ec-S.Er,2);
[S.tf,Eb]=scope_dato(o,'EnergiaFrenado',1,false); S.Eb=activos(Eb);
[S.ts,S.sat]=scope_dato(o,'SaturacionMotores',1); S.sat=activos(S.sat);
[S.tc,S.fin]=scope_dato(o,'EstadoCiclo',1,false); [tc,S.ciclo]=scope_dato(o,'EstadoCiclo',2,false);
S.ini=NaN; S.finOp=NaN; S.completo=NaN; S.duracion=NaN; S.duracionHist=NaN;
if ~isempty(S.tc)&&isequal(S.tc,tc)
    i=find(S.ciclo>=1,1); f=find(S.ciclo>=3 & S.fin>=0.5,1);
    S.completo=double(~isempty(f)&&any(S.ciclo==1)&&any(S.ciclo==2));
    if ~isempty(i), S.ini=tc(i); S.duracionHist=t(end)-S.ini; end
    if ~isempty(f), S.finOp=tc(f); end
    if isfinite(S.ini)&&isfinite(S.finOp), S.duracion=S.finOp-S.ini; end
end
[S.tmasa,S.masa]=scope_dato(o,'masa',1,false);
S.descargas=NaN; if ~isempty(S.masa), S.descargas=sum(diff(double(S.masa>1))==-1); end
S.rmse=sqrt(mean(S.e.^2,1)); S.emax=max(abs(S.e),[],1); S.efin=abs(S.e(end,:));
S.ec=sum(S.Ec(end,:)); S.er=sum(S.Er(end,:)); S.en=S.ec-S.er;
S.eb=NaN; if ~isempty(S.Eb), S.eb=sum(S.Eb(end,:)); end
assert(S.ec>0,'Energia consumida no positiva');
S.picoPar=max(abs(S.motor),[],1); S.satPct=100*mean(S.sat~=0,1);
S.ecFull=sum(trapz(S.tp,max(S.Pe,0),1))/3600;
S.erFull=sum(trapz(S.tp,max(-S.Pe,0),1))/3600;
S.r=100*S.er/S.ec;
end
function [n,v]=metricas_caso(S)
n={'RMSE giro (rad)';'RMSE izaje (rad)';'RMSE empuje (m)'; ...
'Error max giro (rad)';'Error max izaje (rad)';'Error max empuje (m)'; ...
'Error final giro (rad)';'Error final izaje (rad)';'Error final empuje (m)'; ...
'Tiempo total registro (s)';'Tiempo operativo hasta ultimo registro (s)'; ...
'Tiempo operativo hasta fin de ciclo (s)';'Par max giro (Nm)';'Par max izaje (Nm)';'Par max empuje (Nm)'; ...
'Saturacion giro (% muestras)';'Saturacion izaje (% muestras)';'Saturacion empuje (% muestras)'; ...
'Pico positivo bus (kW)';'Magnitud pico negativo bus (kW)'; ...
'Energia consumida operativa (kWh)';'Energia mecanica frenado (kWh)'; ...
'Energia regenerable operativa (kWh)';'Energia neta operativa (kWh)';'Relacion regenerable/consumo (%)'; ...
'Energia consumida completa estimada reloj registro (kWh)';'Energia regenerable completa estimada reloj registro (kWh)'; ...
'Energia neta completa estimada reloj registro (kWh)';'Ciclos completos (1/0)'; ...
'Masa maxima (kg)';'Masa retenida (kg)';'Descargas detectadas';'Residual error registrado'};
mmax=NaN; mf=NaN; if ~isempty(S.masa), mmax=max(S.masa); mf=S.masa(end); end
v=[S.rmse(:);S.emax(:);S.efin(:);S.t(end)-S.t(1);S.duracionHist;S.duracion;S.picoPar(:);S.satPct(:); ...
max(0,max(S.bus));max(0,-min(S.bus));S.ec;S.eb;S.er;S.en;S.r;S.ecFull;S.erFull;S.ecFull-S.erFull;S.completo;mmax;mf;S.descargas;S.errorScope];
assert(numel(n)==numel(v),'Indicadores incompatibles');
end
function graficar_individual(archivo,carpeta)
S=leer_caso(archivo); [n,v]=metricas_caso(S);
writetable(table(n,v,'VariableNames',{'Indicador','Valor'}),fullfile(carpeta,'Indicadores.csv'));
U={'rad','rad','m'}; V={'rad/s','rad/s','m/s'}; ejes={'Giro','Izaje','Empuje'};
fig_ejes(S.t,S.q,S.t,S.qd,U,ejes,'Posiciones','Real','Deseada',carpeta);
fig_ejes(S.t,S.e,[],[],U,ejes,'Errores','Error','',carpeta);
if ~isempty(S.tv)&&~isempty(S.tvd), fig_ejes(S.tv,S.v,S.tvd,S.vd,V,ejes,'Velocidades','Real','Deseada',carpeta); end
if ~isempty(S.torque), fig_ejes(S.tTorque,S.torque,[],[],{'N m','N m','N'},ejes,'Esfuerzos_Efectivos','Esfuerzo','',carpeta); end
fig_lineas(S.tm,S.motor,ejes,'Par motor (N m)','Pares_Motores',carpeta);
fig_lineas(S.tp,S.Pe,ejes,'Potencia electrica (kW)','Potencias_Electricas',carpeta);
if ~isempty(S.Pm), fig_lineas(S.tpm,S.Pm,ejes,'Potencia mecanica (kW)','Potencias_Mecanicas',carpeta); end
fig_lineas(S.tb,S.bus,{'Bus'},'Potencia (kW)','Potencia_Bus',carpeta);
fig_lineas(S.te,[sum(S.Ec,2),sum(S.Er,2),S.En],{'Consumida','Regenerable','Neta'},'Energia (kWh)','Balance_Energetico',carpeta);
if size(S.Ec,2)==3, fig_lineas(S.te,[S.Ec,sum(S.Ec,2)],[ejes,{'Total'}],'Energia (kWh)','Energia_Consumida',carpeta); end
if size(S.Er,2)==3, fig_lineas(S.te,[S.Er,sum(S.Er,2)],[ejes,{'Total'}],'Energia (kWh)','Energia_Regenerable',carpeta); end
if ~isempty(S.Eb)
    ley=ejes; if size(S.Eb,2)==1, ley={'Total'}; end
    fig_lineas(S.tf,S.Eb,ley,'Energia (kWh)','Energia_Frenado',carpeta);
end
ratio=NaN(size(S.En)); ok=sum(S.Ec,2)>0; ratio(ok)=100*sum(S.Er(ok,:),2)./sum(S.Ec(ok,:),2);
fig_lineas(S.te,ratio,{'Regenerable/consumida'},'Relacion (%)','Relacion_Regeneracion',carpeta);
fig_lineas(S.ts,S.sat,ejes,'Saturacion (0/1)','Saturacion',carpeta);
if ~isempty(S.tc)&&numel(S.fin)==numel(S.ciclo), fig_lineas(S.tc,[S.fin S.ciclo],{'Fin','Ciclo'},'Estado','Estado_Ciclo',carpeta); end
if ~isempty(S.masa), fig_lineas(S.tmasa,S.masa/1000,{'Carga'},'Masa (t)','Masa',carpeta); end
save(fullfile(carpeta,'Indicadores.mat'),'S');
end
function fig_ejes(t,x,t2,y,u,nom,archivo,l1,l2,carpeta)
f=figure('Color','w','Position',[100 100 900 750]);
for j=1:3
    subplot(3,1,j); plot(t,x(:,j),'LineWidth',1.2); hold on;
    if ~isempty(y), plot(t2,y(:,j),'--','LineWidth',1.2); legend(l1,l2,'Location','best'); end
    grid on; box on; ylabel(u{j}); title(nom{j}); xlabel('Tiempo de registro (s)');
end
exportar_fig(f,carpeta,archivo);
end
function fig_lineas(t,x,nom,unidad,archivo,carpeta)
f=figure('Color','w'); plot(t,x,'LineWidth',1.2); grid on; box on;
xlabel('Tiempo de registro (s)'); ylabel(unidad); legend(nom,'Location','best'); exportar_fig(f,carpeta,archivo);
end
function exportar_fig(f,carpeta,archivo)
set(f,'PaperPositionMode','auto'); print(f,fullfile(carpeta,[archivo '.eps']),'-depsc2','-painters','-r600'); close(f);
end
function v=variacion(x,y)
v=NaN(size(x)); ok=isfinite(x)&isfinite(y)&abs(y)>1e-12; v(ok)=100*(x(ok)-y(ok))./y(ok);
end
function comparar_controladores(ai,an,aa,carpeta)
I=leer_caso(ai); N=leer_caso(an); A=leer_caso(aa);
[n,i]=metricas_caso(I); [~,r]=metricas_caso(N); [~,a]=metricas_caso(A);
T=table(n,i,r,variacion(i,r),a,variacion(i,a),'VariableNames',{'Indicador','Integral','Reajustado','Delta_R_pct','Ablacion','Delta_A_pct'});
writetable(T,fullfile(carpeta,'Comparacion_Controladores.csv')); disp(T);
% Referencias redondeadas del Cuadro XI (Reduccion_paper(20261203-192952)).
% No se sustituyen resultados calculados por los valores publicados.
filas=[1:9,10,11,13:15,16:18,19:25];
refI=[.002165 .001824 .013568 .009620 .007255 .054243 .000106 .000317 .000251 235.89 200.13 4759.1 8616.2 2619.3 0 0 0 1000.64 669.21 10.1042 4.2653 3.9667 6.1375 39.26]';
refR=[.003307 .020207 .015764 .007680 .030268 .056714 .001480 .020441 .000297 235.74 200.07 4762.7 8562.9 3756.7 0 0 0 977.40 663.46 9.7908 4.2061 3.9117 5.8791 39.95]';
refA=[.017842 .032770 .336054 .033432 .070678 .465883 .000682 .007706 .092214 308.05 264.32 4727.6 9723.7 2681.7 0 0 0 1045.94 1080.67 10.2922 6.9244 6.4397 3.8525 62.57]';
% Media unidad de redondeo, con pequeno margen por representacion binaria.
tol=[repmat(5.01e-7,1,9),.00501,.00501,.0501,.0501,.0501,.00501,.00501,.00501,.00501,.00501,.0000501,.0000501,.0000501,.0000501,.00501]';
verificar_referencias(n(filas),i(filas),refI,tol,carpeta,'Integral');
verificar_referencias(n(filas),r(filas),refR,tol,carpeta,'Reajustado');
verificar_referencias(n(filas),a(filas),refA,tol,carpeta,'Ablacion');
% Cambios de la relacion regenerable/consumo en puntos porcentuales.
writetable(table(["Integral - Reajustado";"Integral - Ablacion"],[I.r-N.r;I.r-A.r],'VariableNames',{'Comparacion','Diferencia_pp'}),fullfile(carpeta,'Relacion_Regeneracion_pp.csv'));
fig_ejes(I.t,I.e,N.t,N.e,{'rad','rad','m'},{'Giro','Izaje','Empuje'},'Errores_Integral_Reajustado','Integral','No integral reajustado',carpeta);
fig_ejes(I.t,I.q,N.t,N.q,{'rad','rad','m'},{'Giro','Izaje','Empuje'},'Posiciones_Integral_Reajustado','Integral','No integral reajustado',carpeta);
if ~isempty(I.torque)&&~isempty(N.torque)
    fig_ejes(I.tTorque,I.torque,N.tTorque,N.torque,{'N m','N m','N'},{'Giro','Izaje','Empuje'},'Esfuerzos_Integral_Reajustado','Integral','No integral reajustado',carpeta);
end
f=figure('Color','w'); subplot(2,1,1); plot(I.tb,I.bus,N.tb,N.bus,'--'); grid on; ylabel('Potencia bus (kW)'); legend('Integral','Reajustado');
subplot(2,1,2); plot(I.te,I.En,N.te,N.En,'--'); grid on; ylabel('Energia neta (kWh)'); xlabel('Tiempo de registro (s)'); exportar_fig(f,carpeta,'Potencia_Energia_Integral_Reajustado');
save(fullfile(carpeta,'Indicadores.mat'),'T','I','N','A');
end
function verificar_referencias(n,x,r,tol,carpeta,etiqueta)
assert(numel(x)==numel(r)&&numel(tol)==numel(r),'Referencia incompatible');
x=x(:);r=r(:);tol=tol(:); d=x-r; estado=repmat("Sin referencia",numel(r),1);
k=isfinite(r)&~isfinite(x); estado(k)="No disponible";
k=isfinite(r)&isfinite(x); estado(k)="Difiere"; estado(k&abs(d)<=tol)="Coincide";
T=table(n(:),x,r,d,tol,estado,'VariableNames',{'Indicador','Calculado','Publicado','Diferencia','Tolerancia','Estado'});
writetable(T,fullfile(carpeta,['Contraste_' etiqueta '.csv']));
if any(estado=="Difiere"|estado=="No disponible"), warning('Contraste %s: revisar diferencias en CSV.',etiqueta); end
end

%% Verificacion de matrices dinamicas reducidas (Cuadro VIII)
function verificar_dinamica(modelado,carpeta)
% Se usan las funciones definitivas, no las versiones preliminares.
prev=path; restaurar=onCleanup(@()path(prev)); %#ok<NASGU>
addpath(fullfile(modelado,'generadas'),'-begin'); clear Matriz_M3 Matriz_C3
assert(strcmp(which('Matriz_M3'),fullfile(modelado,'generadas','Matriz_M3.m')),'Otra Matriz_M3 tiene prioridad en el path');
assert(strcmp(which('Matriz_C3'),fullfile(modelado,'generadas','Matriz_C3.m')),'Otra Matriz_C3 tiene prioridad en el path');
% M y C son independientes de giro; el manuscrito fija la malla siguiente.
ang=linspace(-.4,.6,101); despl=linspace(-5,0,101); h=1e-20; E=eye(3);
lo=Inf; hi=-Inf; symerr=0; res=0; rel=0; margen=Inf; nc=0; nv=0; pd=true;
for j=1:numel(ang)
    for k=1:numel(despl)
        q=[0;ang(j);despl(k)]; M=Matriz_M3(q); nc=nc+1;
        symerr=max(symerr,norm(M-M.','fro')); [~,flag]=chol((M+M.')/2); pd=pd&&(flag==0);
        lm=eig((M+M.')/2); lo=min(lo,min(lm)); hi=max(hi,max(lm));
        margen=min(margen,min(diag(M)-(sum(abs(M),2)-abs(diag(M)))));
        for l=1:3
            dq=E(:,l); Md=imag(Matriz_M3(q+1i*h*dq))/h; C=Matriz_C3(q,dq); nv=nv+1;
            R=Md-C-C.'; nr=norm(R,'fro');
            res=max(res,nr); rel=max(rel,nr/max(1,norm(Md,'fro')+2*norm(C,'fro')));
        end
    end
end
n={'Configuraciones';'Evaluaciones Coriolis';'Max simetria Frobenius';'Autovalor minimo';'Autovalor maximo';'Margen minimo dominancia en malla';'Residual absoluto maximo';'Residual relativo maximo'};
x=[nc;nv;symerr;lo;hi;margen;res;rel]; r=[10201;30603;0;9.721138e4;8.751595e7;4.994607e4;1.490116e-8;4.037734e-16];
% Residuales al nivel del redondeo dependen de la plataforma y del paso complejo.
tol=[0;0;1e-10;.0051;5.1;.0051;5e-8;2e-15];
verificar_referencias(n,x,r,tol,carpeta,'Dinamica');
T=table(n,x,'VariableNames',{'Indicador','Valor'}); disp(T); writetable(T,fullfile(carpeta,'Propiedades_Dinamicas.csv'));
assert(pd&&symerr<1e-10&&rel<1e-12,'No se verificaron las propiedades dinamicas en la malla');
end

%% Comparacion de ablacion
function comparar_ablacion(archivoI, archivoA, carpeta)
% Comparacion de ablacion: integral vs Ki=0, sin resintonizar Kp ni Kd.
% Funcion local: ejecutar Reproducir_Resultados('ablacion').
% Compatible con registros Dataset/Timeseries de Simulink.
I = leer_prueba_ablacion(archivoI);
A = leer_prueba_ablacion(archivoA);
assert(I.completo && A.completo, 'No se completaron los dos ciclos en ambas pruebas.');
assert(abs(I.Ts-A.Ts)<1e-8, 'Periodos de muestreo diferentes.');

if ~exist(carpeta,'dir'), mkdir(carpeta); end
nombres = {'RMSE giro (rad)';'RMSE izaje (rad)';'RMSE empuje (m)'; ...
    'Error max giro (rad)';'Error max izaje (rad)';'Error max empuje (m)'; ...
    'Error final giro (rad)';'Error final izaje (rad)';'Error final empuje (m)'; ...
    'Tiempo total registro (s)';'Tiempo operativo hasta ultimo registro (s)'; ...
    'Energia consumida operativa (kWh)';'Energia regenerable operativa (kWh)'; ...
    'Energia neta operativa (kWh)';'Relacion regeneracion operativa (%)'; ...
    'Energia mecanica frenado operativa (kWh)'; ...
    'Energia consumida completa estimada reloj registro (kWh)';'Energia regenerable completa estimada reloj registro (kWh)'; ...
    'Energia neta completa estimada reloj registro (kWh)';'Potencia bus positiva maxima (kW)'; ...
    'Magnitud potencia bus negativa maxima (kW)'; ...
    'Par motor giro max (Nm)';'Par motor izaje max (Nm)';'Par motor empuje max (Nm)'; ...
    'Saturacion giro (% muestras)';'Saturacion izaje (% muestras)';'Saturacion empuje (% muestras)'};
x = I.metricas(:); y = A.metricas(:);
variacion = nan(size(y)); valid = y ~= 0; variacion(valid)=100*(x(valid)-y(valid))./y(valid);
T=table(nombres,x,y,variacion,'VariableNames',{'Indicador','Integral','Ki0','Variacion_pct'});
disp(T); writetable(T,fullfile(carpeta,'Comparacion_Ablacion.csv'));
fprintf('Variacion = 100*(Integral-Ki0)/Ki0; NaN indica denominador cero.\n');
fprintf('RMSE solo operativo (giro, izaje, empuje):\n'); disp([I.rmseOp; A.rmseOp]);
% Cada eje tiene sus propias unidades; no se calcula RMSE global mixto.
etiquetas={'Error de giro (rad)','Error de izaje (rad)','Error de empuje (m)'};
f=figure('Color','w','Units','centimeters','Position',[2 2 17 16]);
for j=1:3
    subplot(3,1,j); hold on; grid on; box on;
    plot(I.t,I.e(:,j),'b','LineWidth',1.1); plot(A.t,A.e(:,j),'r--','LineWidth',1.1);
    ylabel(etiquetas{j}); xlabel('Tiempo de registro (s)'); xlim([0 max(I.t(end),A.t(end))]);
    if j==1, legend('Integral','Ki = 0','Location','best'); end
end
print(f,fullfile(carpeta,'Errores_Ablacion.eps'),'-depsc','-painters','-r600'); close(f);
f=figure('Color','w','Units','centimeters','Position',[2 2 17 11]);
subplot(2,1,1); hold on; grid on; box on;
plot(I.tP,I.Pbus,'b'); plot(A.tP,A.Pbus,'r--'); ylabel('Potencia del bus (kW)');
xlabel('Tiempo de registro (s)'); legend('Integral','Ki = 0','Location','best');
subplot(2,1,2); hold on; grid on; box on;
plot(I.tE,I.Ec-I.Er,'b'); plot(A.tE,A.Ec-A.Er,'r--');
ylabel('Energia neta operativa (kWh)'); xlabel('Tiempo de registro (s)');
print(f,fullfile(carpeta,'Potencia_Energia_Ablacion.eps'),'-depsc','-painters','-r600'); close(f);
save(fullfile(carpeta,'Indicadores.mat'),'T','I','A');
end

function S=leer_prueba_ablacion(archivo)
a=load(archivo,'out'); assert(isfield(a,'out'),'No existe out en %s',archivo); o=a.out;
[t,q]=senal_ablacion(o.Posiciones,1); [td,qd]=senal_ablacion(o.Posiciones,2);
assert(isequal(t,td) && size(q,2)==4 && size(qd,2)==4,'Posiciones incompatibles');
e=q(:,[1 3 4])-qd(:,[1 3 4]);
[te,elog]=senal_ablacion(o.Errores_Backsteping,1);
assert(isequal(t,te) && max(abs(e-elog(:,[1 3 4])),[],'all')<1e-8,'Error registrado inconsistente');
[tf,fin]=senal_ablacion(o.EstadoCiclo,1); [tc,ciclo]=senal_ablacion(o.EstadoCiclo,2);
assert(isequal(tf,tc) && isequal(t,tc),'Tiempo de ciclo incompatible');
S.completo=fin(end)==1 && ciclo(end)==3 && any(ciclo==1) && any(ciclo==2);
ini=find(ciclo>=1,1,'first'); assert(~isempty(ini),'No se inicio la operacion');
[tE,Ec]=senal_ablacion(o.EconsyEreg,1); [tr,Er]=senal_ablacion(o.EconsyEreg,2);
assert(isequal(tE,tr),'Tiempos de energia incompatibles'); Ec=sum(Ec,2); Er=sum(Er,2);
[~,Eb]=senal_ablacion(o.EnergiaFrenado,1);
[tp,P]=senal_ablacion(o.Potencias,1); assert(size(P,2)==4,'Se esperaban cuatro canales de potencia');
% Potencia en kW, tiempo en s: integracion por accionamiento, no del bus neto.
P=P(:,[1 3 4]); EcFull=sum(trapz(tp,max(P,0),1))/3600; ErFull=sum(trapz(tp,max(-P,0),1))/3600;
[tP,Pbus]=senal_ablacion(o.Potencia_bus,1); [~,motor]=senal_ablacion(o.Par_motores,1);
[~,sat]=senal_ablacion(o.SaturacionMotores,1);
S.t=t; S.e=e; S.tP=tP; S.Pbus=Pbus; S.tE=tE; S.Ec=Ec; S.Er=Er;
S.Ts=median(diff(t)); assert(max(abs(diff(t)-S.Ts))<1e-8,'Muestreo no uniforme');
S.rmseOp=sqrt(mean(e(ini:end,:).^2,1));
S.metricas=[sqrt(mean(e.^2,1)),max(abs(e),[],1),abs(e(end,:)), ...
    t(end)-t(1),t(end)-t(ini),Ec(end),Er(end),Ec(end)-Er(end),100*Er(end)/Ec(end), ...
    sum(Eb(end,:)),EcFull,ErFull,EcFull-ErFull,max(0,max(Pbus)),max(0,-min(Pbus)), ...
    max(abs(motor),[],1),100*mean(sat~=0,1)];
assert(all(isfinite(S.metricas)),'Indicadores no finitos');
end

function [t,d]=senal_ablacion(ds,k)
v=ds{k}.Values; t=v.Time(:); x=squeeze(v.Data); N=numel(t);
if size(x,1)~=N
    dim=find(size(x)==N,1); assert(~isempty(dim),'Dimension temporal no encontrada');
    x=permute(x,[dim,setdiff(1:ndims(x),dim,'stable')]);
end
d=reshape(x,N,[]); assert(all(isfinite(d(:))),'Datos no finitos');
end

%% Comparacion de robustez

function T = comparar_robustez(archivoN, archivoP, carpeta)
% ============================================================
% EVALUACION DE ROBUSTEZ DEL CONTROLADOR BACKSTEPPING INTEGRAL
%
% Caso nominal: resistencia del terreno al 100%
% Caso perturbado: resistencia del terreno al 110%
%
% Archivos de entrada:
%   robusto0.mat
%   out1robusto10.mat
%
% Archivos de salida:
%   Errores_Robustez.eps
%   Perturbaciones_Robustez.eps
%   Masa_Robustez.eps
%   Potencia_Energia_Robustez.eps
%   Perturbacion_Residual_Robustez.eps
%   Comparacion_Robustez.csv
%   Indicadores_Robustez.mat
%
% Funcion local: ejecutar Reproducir_Resultados('robustez').
% ============================================================



if ~exist(carpeta,'dir')
    mkdir(carpeta);
end

fprintf('=============================================\n');
fprintf('       COMPARACION DE ROBUSTEZ\n');
fprintf('=============================================\n');
fprintf('Nominal    : %s\n',archivoN);
fprintf('Perturbado : %s\n',archivoP);
fprintf('Salida     : %s\n',carpeta);

% ============================================================
% 1. LECTURA DE LAS SIMULACIONES
% ============================================================

N = leer_prueba_robustez(archivoN);
P = leer_prueba_robustez(archivoP);

assert(N.completo && P.completo, ...
    'No se completaron los dos ciclos en ambas pruebas.');

assert(abs(N.Ts-P.Ts)<1e-8, ...
    'Los periodos de muestreo son diferentes.');

assert(N.descargas==2 && P.descargas==2, ...
    'No se registraron dos descargas en ambas pruebas.');

assert(N.masa(end)<=1 && P.masa(end)<=1, ...
    'Existe masa retenida al finalizar alguna prueba.');

% ============================================================
% 2. CONFIGURACION GRAFICA
% ============================================================

azul = [0.000 0.447 0.741];
rojo = [0.850 0.325 0.098];

leyendaN = 'Nominal';
leyendaP = 'Resistencia +10%';

tmax = max(N.t(end),P.t(end));

% ============================================================
% 3. FIGURA 1: ERRORES DE SEGUIMIENTO
% ============================================================

fig1 = nueva_figura(17,16);

etiquetas = {
    'Error de giro (rad)'
    'Error de elevacion (rad)'
    'Error de empuje (m)'
};

titulos = {
    '(a) Giro'
    '(b) Elevacion'
    '(c) Empuje'
};

for j = 1:3

    subplot(3,1,j);

    hold on;

    plot(N.t,N.e(:,j), ...
        'Color',azul, ...
        'LineWidth',1.3, ...
        'LineStyle','-');

    plot(P.t,P.e(:,j), ...
        'Color',rojo, ...
        'LineWidth',1.3, ...
        'LineStyle','--');

    formato_ejes();

    xlabel('Tiempo de registro (s)');
    ylabel(etiquetas{j});
    title(titulos{j},'FontWeight','normal');

    legend(leyendaN,leyendaP, ...
        'Location','best', ...
        'FontSize',9);

    xlim([0 tmax]);

end

guardar_eps(fig1,carpeta,'Errores_Robustez.eps');

% ============================================================
% 4. FIGURA 2: PERTURBACIONES EXTERNAS
%
% Se comparan los esfuerzos estimados por el controlador
% con los esfuerzos realmente aplicados a la planta.
%
% Ambas senales corresponden a la prueba perturbada.
%
% Orden activo: [giro, elevacion, empuje]
% ============================================================

fig2 = nueva_figura(17,12);

% ------------------------------------------------------------
% 4.1. PERTURBACION DE ELEVACION
% ------------------------------------------------------------

subplot(2,1,1);

hold on;

plot(P.tTau,P.tauNom(:,2)/1e6, ...
    'Color',azul, ...
    'LineWidth',1.3, ...
    'LineStyle','-');

plot(P.tTauReal,P.tauReal(:,2)/1e6, ...
    'Color',rojo, ...
    'LineWidth',1.3, ...
    'LineStyle','--');

formato_ejes();

xlabel('Tiempo de registro (s)');
ylabel('Par externo (MN\cdot m)');

title('(a) Perturbacion externa de elevacion', ...
    'FontWeight','normal');

legend('Estimado por el controlador', ...
       'Aplicado a la planta', ...
       'Location','best', ...
       'FontSize',9);

xlim([0 P.t(end)]);

% ------------------------------------------------------------
% 4.2. PERTURBACION DE EMPUJE
% ------------------------------------------------------------

subplot(2,1,2);

hold on;

plot(P.tTau,P.tauNom(:,3)/1e3, ...
    'Color',azul, ...
    'LineWidth',1.3, ...
    'LineStyle','-');

plot(P.tTauReal,P.tauReal(:,3)/1e3, ...
    'Color',rojo, ...
    'LineWidth',1.3, ...
    'LineStyle','--');

formato_ejes();

xlabel('Tiempo de registro (s)');
ylabel('Fuerza externa (kN)');

title('(b) Perturbacion externa de empuje', ...
    'FontWeight','normal');

legend('Estimado por el controlador', ...
       'Aplicado a la planta', ...
       'Location','best', ...
       'FontSize',9);

xlim([0 P.t(end)]);

guardar_eps(fig2,carpeta, ...
    'Perturbaciones_Robustez.eps');

% ============================================================
% 5. FIGURA 3: MASA TRANSPORTADA
% ============================================================

fig3 = nueva_figura(17,8);

hold on;

plot(N.tM,N.masa/1000, ...
    'Color',azul, ...
    'LineWidth',1.5, ...
    'LineStyle','-');

plot(P.tM,P.masa/1000, ...
    'Color',rojo, ...
    'LineWidth',1.3, ...
    'LineStyle','--');

formato_ejes();

xlabel('Tiempo de registro (s)');
ylabel('Masa transportada (t)');

legend(leyendaN,leyendaP, ...
    'Location','best', ...
    'FontSize',9);

xlim([0 tmax]);

masaMax = max([N.masa; P.masa])/1000;

ylim([0 max(1,masaMax*1.12)]);

guardar_eps(fig3,carpeta,'Masa_Robustez.eps');

% ============================================================
% 6. FIGURA 4: POTENCIA Y ENERGIA
% ============================================================

fig4 = nueva_figura(17,12);

% ------------------------------------------------------------
% 6.1. POTENCIA ELECTRICA DEL BUS
% ------------------------------------------------------------

subplot(2,1,1);

hold on;

plot(N.tP,N.Pbus, ...
    'Color',azul, ...
    'LineWidth',1.3, ...
    'LineStyle','-');

plot(P.tP,P.Pbus, ...
    'Color',rojo, ...
    'LineWidth',1.3, ...
    'LineStyle','--');

formato_ejes();

xlabel('Tiempo de registro (s)');
ylabel('Potencia del bus (kW)');

title('(a) Potencia electrica instantanea', ...
    'FontWeight','normal');

legend(leyendaN,leyendaP, ...
    'Location','best', ...
    'FontSize',9);

xlim([0 tmax]);

% ------------------------------------------------------------
% 6.2. ENERGIA NETA ACUMULADA
% ------------------------------------------------------------

subplot(2,1,2);

hold on;

plot(N.tE,N.Enet, ...
    'Color',azul, ...
    'LineWidth',1.4, ...
    'LineStyle','-');

plot(P.tE,P.Enet, ...
    'Color',rojo, ...
    'LineWidth',1.4, ...
    'LineStyle','--');

formato_ejes();

xlabel('Tiempo de registro (s)');
ylabel('Energia neta operativa (kWh)');

title('(b) Energia electrica neta acumulada', ...
    'FontWeight','normal');

legend(leyendaN,leyendaP, ...
    'Location','best', ...
    'FontSize',9);

xlim([0 tmax]);

guardar_eps(fig4,carpeta, ...
    'Potencia_Energia_Robustez.eps');

% ============================================================
% 7. FIGURA 5: PERTURBACION RESIDUAL
%
% Delta Q = Q_real - Q_estimado
%
% Representa la componente de perturbacion que no es
% compensada explicitamente por el controlador.
% ============================================================

fig5 = nueva_figura(17,12);

% ------------------------------------------------------------
% 7.1. PERTURBACION RESIDUAL DE ELEVACION
% ------------------------------------------------------------

subplot(2,1,1);

hold on;

plot(P.tTau,P.deltaTau(:,2)/1e6, ...
    'Color',rojo, ...
    'LineWidth',1.3);

formato_ejes();

xlabel('Tiempo de registro (s)');
ylabel('\Delta Q_3 (MN\cdot m)');

title('(a) Perturbacion residual de elevacion', ...
    'FontWeight','normal');

legend('Perturbacion no compensada', ...
    'Location','best', ...
    'FontSize',9);

xlim([0 P.t(end)]);

% ------------------------------------------------------------
% 7.2. PERTURBACION RESIDUAL DE EMPUJE
% ------------------------------------------------------------

subplot(2,1,2);

hold on;

plot(P.tTau,P.deltaTau(:,3)/1e3, ...
    'Color',rojo, ...
    'LineWidth',1.3);

formato_ejes();

xlabel('Tiempo de registro (s)');
ylabel('\Delta Q_4 (kN)');

title('(b) Perturbacion residual de empuje', ...
    'FontWeight','normal');

legend('Perturbacion no compensada', ...
    'Location','best', ...
    'FontSize',9);

xlim([0 P.t(end)]);

guardar_eps(fig5,carpeta, ...
    'Perturbacion_Residual_Robustez.eps');

% ============================================================
% 8. TABLA COMPARATIVA
% ============================================================

nombres = {
    'RMSE giro (rad)'
    'RMSE elevacion (rad)'
    'RMSE empuje (m)'
    'Error maximo giro (rad)'
    'Error maximo elevacion (rad)'
    'Error maximo empuje (m)'
    'Error final giro (rad)'
    'Error final elevacion (rad)'
    'Error final empuje (m)'
    'Tiempo total registro (s)'
    'Tiempo operativo hasta ultimo registro (s)'
    'Energia consumida operativa (kWh)'
    'Energia regenerable operativa (kWh)'
    'Energia neta operativa (kWh)'
    'Relacion regeneracion consumo (%)'
    'Energia mecanica de frenado (kWh)'
    'Energia consumida completa estimada reloj registro (kWh)'
    'Energia regenerable completa estimada reloj registro (kWh)'
    'Energia neta completa estimada reloj registro (kWh)'
    'Potencia positiva maxima bus (kW)'
    'Magnitud potencia negativa maxima bus (kW)'
    'Par maximo motor giro (Nm)'
    'Par maximo motor elevacion (Nm)'
    'Par maximo motor empuje (Nm)'
    'Saturacion giro (% muestras)'
    'Saturacion elevacion (% muestras)'
    'Saturacion empuje (% muestras)'
    'Masa maxima transportada (kg)'
    'Masa final retenida (kg)'
    'Descargas efectivas'
    'Perturbacion residual maxima elevacion (Nm)'
    'Perturbacion residual maxima empuje (N)'
};

% Todos los indicadores deben ser vectores columna

nominal = N.metricas(:);
perturbado = P.metricas(:);

assert(numel(nombres)==numel(nominal), ...
    'Numero incorrecto de indicadores nominales.');

assert(numel(nombres)==numel(perturbado), ...
    'Numero incorrecto de indicadores perturbados.');

% Variacion porcentual respecto al caso nominal
%
% Si el valor nominal es cero, la variacion relativa
% no esta definida y se conserva NaN.

variacion = nan(size(nominal));

validos = abs(nominal)>1e-12;

variacion(validos) = ...
    100*(perturbado(validos)-nominal(validos)) ...
    ./nominal(validos);

T = table(nombres,nominal,perturbado,variacion, ...
    'VariableNames', ...
    {'Indicador','Nominal','Perturbado_10pct', ...
    'Variacion_pct'});

fprintf('\n=============================================\n');
fprintf('       RESULTADOS CUANTITATIVOS\n');
fprintf('=============================================\n');

disp(T);

writetable(T, ...
    fullfile(carpeta,'Comparacion_Robustez.csv'));

% Cuadro XII: valores publicados expresados en las unidades de este CSV.
refN=[.001389 .001356 .012927 .005731 .005094 .041760 1.0849e-4 3.1553e-4 5.3410e-5 235.92 200.16 10.1432 3.9574 6.1858 1001.3 668.07 4760.5 8617.3 2354.6 0 0 0 70000 0 2 0 0]';
refP=[.003732 .011113 .053311 .013752 .033572 .168051 1.0841e-4 3.3580e-4 1.6402e-3 235.66 199.93 10.3234 3.9461 6.3773 967.48 671.59 4754.4 8863.5 2807.1 0 0 0 70000 0 2 1.4133e6 120.85e3]';
tolN=[repmat(5.01e-7,1,6),5.01e-9,5.01e-9,5.01e-10,.00501,.00501,.0000501,.0000501,.0000501,.0501,.00501,.0501,.0501,.0501,.00501,.00501,.00501,5.01,.000001,0,1e-6,1e-6]';
tolP=tolN; tolP(9)=5.01e-8; tolP(15)=.00501; tolP(end-1:end)=[50.1;5.01];
% Indices 20 y 21: picos positivos y negativos, respectivamente.
filas=[1:14,20:32];
verificar_referencias(nombres(filas),nominal(filas),refN,tolN,carpeta,'Robustez_Nominal');
verificar_referencias(nombres(filas),perturbado(filas),refP,tolP,carpeta,'Robustez_10pct');


% ============================================================
% 9. VERIFICACION DE LAS PERTURBACIONES
% ============================================================

fprintf('\n--- VERIFICACION DE PERTURBACIONES ---\n');

fprintf('\nCaso nominal:\n');

fprintf('Residuo maximo elevacion : %.10e Nm\n', ...
    max(abs(N.deltaTau(:,2))));

fprintf('Residuo maximo empuje    : %.10e N\n', ...
    max(abs(N.deltaTau(:,3))));

fprintf('\nCaso perturbado:\n');

fprintf('Residuo maximo elevacion : %.6f MNm\n', ...
    max(abs(P.deltaTau(:,2)))/1e6);

fprintf('Residuo maximo empuje    : %.6f kN\n', ...
    max(abs(P.deltaTau(:,3)))/1e3);

% Comprobar ausencia de perturbacion residual nominal

if max(abs(N.deltaTau(:))) > 1e-6

    warning(['La perturbacion nominal y la aplicada ', ...
        'no coinciden exactamente en el caso nominal.']);

end

% Comprobar existencia de perturbacion residual

assert(max(abs(P.deltaTau(:)))>1e-6, ...
    'No se detecto una perturbacion residual.');

% ============================================================
% 10. VERIFICACION OPERACIONAL
% ============================================================

fprintf('\n--- VERIFICACION OPERACIONAL ---\n');

fprintf('Descargas nominal     : %d\n', ...
    N.descargas);

fprintf('Descargas perturbado  : %d\n', ...
    P.descargas);

fprintf('Masa maxima nominal   : %.4f kg\n', ...
    max(N.masa));

fprintf('Masa maxima perturbada: %.4f kg\n', ...
    max(P.masa));

fprintf('Masa final nominal    : %.6f kg\n', ...
    N.masa(end));

fprintf('Masa final perturbada : %.6f kg\n', ...
    P.masa(end));

fprintf('Periodo de muestreo   : %.6f s\n',N.Ts);

% ============================================================
% 11. RMSE DURANTE LA ETAPA OPERATIVA
% ============================================================

fprintf('\n--- RMSE SOLO OPERATIVO ---\n');

fprintf('Orden: giro, elevacion, empuje\n');

fprintf('Nominal:\n');
disp(N.rmseOp);

fprintf('Perturbado:\n');
disp(P.rmseOp);

% ============================================================
% 12. GUARDAR RESULTADOS PROCESADOS
% ============================================================

save(fullfile(carpeta,'Indicadores_Robustez.mat'), ...
    'T','N','P');

fprintf('\n=============================================\n');
fprintf(' PROCESO FINALIZADO CORRECTAMENTE\n');
fprintf('=============================================\n');
fprintf('Resultados guardados en: %s\n',carpeta);

end

% ============================================================
% ============================================================
%                  FUNCIONES AUXILIARES
% ============================================================
% ============================================================

% ============================================================
% FUNCION: LEER PRUEBA
% ============================================================

function S = leer_prueba_robustez(archivo)

fprintf('\nLeyendo archivo: %s\n',archivo);

a = load(archivo,'out');

assert(isfield(a,'out'), ...
    'No se encontro la variable out en %s',archivo);

o = a.out;

% ============================================================
% A. POSICIONES REALES Y DESEADAS
% ============================================================

[t,q] = senal_robustez(o.Posiciones,1);
[td,qd] = senal_robustez(o.Posiciones,2);

assert(isequal(t,td), ...
    'Los tiempos de posicion no coinciden.');

assert(size(q,2)==4 && size(qd,2)==4, ...
    'Se esperaban cuatro coordenadas articulares.');

% Coordenadas activas:
%
% q1 = giro
% q3 = elevacion
% d4 = empuje
%
% q2 permanece fija.

e = q(:,[1 3 4])-qd(:,[1 3 4]);

% ============================================================
% B. VERIFICACION DEL ERROR REGISTRADO
% ============================================================

[te,elog] = senal_robustez(o.Errores_Backsteping,1);

assert(isequal(t,te), ...
    'Tiempos de errores incompatibles.');

assert(size(elog,2)==4, ...
    'Se esperaban cuatro componentes de error.');

errorVerificacion = ...
    e-elog(:,[1 3 4]);

assert(max(abs(errorVerificacion(:)))<1e-8, ...
    'El error calculado no coincide con el registrado.');

% ============================================================
% C. ESTADO DE LOS CICLOS
% ============================================================

[tf,fin] = senal_robustez(o.EstadoCiclo,1);
[tc,ciclo] = senal_robustez(o.EstadoCiclo,2);

assert(isequal(tf,tc) && isequal(t,tc), ...
    'Tiempos del estado del ciclo incompatibles.');

S.completo = ...
    fin(end)==1 && ...
    ciclo(end)==3 && ...
    any(ciclo==1) && ...
    any(ciclo==2);

ini = find(ciclo>=1,1,'first');

assert(~isempty(ini), ...
    'No se inicio la operacion.');

% Tiempo de inicio de la operacion

S.tInicioOperacion = t(ini);

% ============================================================
% D. ENERGIAS OPERATIVAS
% ============================================================

[tE,Ec] = senal_robustez(o.EconsyEreg,1);
[tr,Er] = senal_robustez(o.EconsyEreg,2);

assert(isequal(tE,tr), ...
    'Tiempos de energia incompatibles.');

% Suma de las energias de los accionamientos

Ec = sum(Ec,2);
Er = sum(Er,2);

% Energia electrica neta

Enet = Ec-Er;

% Energia mecanica de frenado

[~,Eb] = senal_robustez(o.EnergiaFrenado,1);

% ============================================================
% E. ENERGIAS DE LA SIMULACION COMPLETA
%
% Incluye la etapa de homing.
% Potencia en kW y tiempo en segundos.
% ============================================================

[tp,Pot] = senal_robustez(o.Potencias,1);

assert(size(Pot,2)==4, ...
    'Se esperaban cuatro canales de potencia.');

% Seleccionar coordenadas activas

Pot = Pot(:,[1 3 4]);

% Energia electrica consumida completa

EcFull = ...
    sum(trapz(tp,max(Pot,0),1))/3600;

% Energia electrica regenerable completa

ErFull = ...
    sum(trapz(tp,max(-Pot,0),1))/3600;

% Energia electrica neta completa

EnetFull = EcFull-ErFull;

% ============================================================
% F. POTENCIA ELECTRICA DEL BUS
% ============================================================

[tP,Pbus] = senal_robustez(o.Potencia_bus,1);

assert(size(Pbus,2)==1, ...
    'La potencia del bus debe ser escalar.');

% ============================================================
% G. PARES DE MOTORES Y SATURACIONES
% ============================================================

[~,motor] = senal_robustez(o.Par_motores,1);

[~,sat] = senal_robustez(o.SaturacionMotores,1);

assert(size(motor,2)==3, ...
    'Se esperaban tres pares de motor.');

assert(size(sat,2)==3, ...
    'Se esperaban tres canales de saturacion.');

% Porcentaje de muestras con saturacion.
% Es equivalente al porcentaje temporal aproximado
% cuando el muestreo es uniforme.

satPct = 100*mean(sat~=0,1);

% ============================================================
% H. MASA TRANSPORTADA
% ============================================================

[tM,masa] = senal_robustez(o.masa,1);

assert(size(masa,2)==1, ...
    'La masa debe ser una senal_robustez escalar.');

% Umbral numerico para considerar el cucharon vacio

umbralMasa = 1.0;

cargado = masa>umbralMasa;

% Una descarga se identifica cuando la masa
% pasa de un valor superior a 1 kg a un valor
% inferior o igual a 1 kg.

descargas = sum(diff(double(cargado))==-1);

% ============================================================
% I. PERTURBACION ESTIMADA Y REAL
% ============================================================

[tTau,tauNom] = senal_robustez(o.tau_terreno,1);

[tTauReal,tauReal] = ...
    senal_robustez(o.tau_terreno_real,1);

assert(size(tauNom,2)==4, ...
    'La perturbacion estimada debe tener 4 componentes.');

assert(size(tauReal,2)==4, ...
    'La perturbacion real debe tener 4 componentes.');

% Seleccionar las coordenadas activas

tauNom = tauNom(:,[1 3 4]);
tauReal = tauReal(:,[1 3 4]);

assert(isequal(tTau,tTauReal), ...
    'Los tiempos de perturbacion no coinciden.');

% Perturbacion residual desconocida por el controlador

deltaTau = tauReal-tauNom;

% ============================================================
% J. GUARDAR SENALES PROCESADAS
% ============================================================

S.t = t;

S.q = q;
S.qd = qd;

S.e = e;

S.tP = tP;
S.Pbus = Pbus;

S.tE = tE;
S.Ec = Ec;
S.Er = Er;
S.Enet = Enet;

S.tM = tM;
S.masa = masa;

S.descargas = descargas;

S.tTau = tTau;
S.tTauReal = tTauReal;

S.tauNom = tauNom;
S.tauReal = tauReal;
S.deltaTau = deltaTau;

S.ciclo = ciclo;

S.motor = motor;
S.sat = sat;
S.satPct = satPct;

% ============================================================
% K. VERIFICAR PERIODO DE MUESTREO
% ============================================================

S.Ts = median(diff(t));

assert(S.Ts>0, ...
    'Periodo de muestreo no valido.');

assert(max(abs(diff(t)-S.Ts))<1e-8, ...
    'Muestreo no uniforme.');

% ============================================================
% L. CALCULO DE INDICADORES
% ============================================================

% RMSE de toda la simulacion

rmse = sqrt(mean(e.^2,1));

% Error absoluto maximo

emax = max(abs(e),[],1);

% Error absoluto final

efin = abs(e(end,:));

% RMSE durante la etapa operativa

S.rmseOp = sqrt(mean(e(ini:end,:).^2,1));

% Tiempo total

tiempoTotal = t(end)-t(1);

% Tiempo operativo

tiempoOperativo = t(end)-t(ini);

% Relacion entre energia regenerable y consumida

assert(Ec(end)>0, ...
    'La energia consumida debe ser positiva.');

relacionEnergia = 100*Er(end)/Ec(end);

% Par maximo de cada motor

parMax = max(abs(motor),[],1);

% Potencia positiva maxima del bus

potenciaPosMax = max(0,max(Pbus));

% Magnitud maxima de potencia negativa del bus

potenciaNegMax = max(0,-min(Pbus));

% Perturbaciones residuales maximas

residuoElevacion = max(abs(deltaTau(:,2)));

residuoEmpuje = max(abs(deltaTau(:,3)));

% ============================================================
% M. VECTOR DE INDICADORES
%
% CORRECCION DEL ERROR VERTCAT:
%
% Se convierten todos los vectores en columnas utilizando
% el operador (:), para permitir su concatenacion con
% los indicadores escalares.
% ============================================================

S.metricas = [
    rmse(:);
    emax(:);
    efin(:);
    tiempoTotal;
    tiempoOperativo;
    Ec(end);
    Er(end);
    Enet(end);
    relacionEnergia;
    sum(Eb(end,:));
    EcFull;
    ErFull;
    EnetFull;
    potenciaPosMax;
    potenciaNegMax;
    parMax(:);
    satPct(:);
    max(masa);
    masa(end);
    descargas;
    residuoElevacion;
    residuoEmpuje
];

% Verificar que se obtuvieron exactamente 32 indicadores

assert(isequal(size(S.metricas),[32 1]), ...
    'Se esperaban 32 indicadores en un vector columna.');

assert(all(isfinite(S.metricas)), ...
    'Se encontraron indicadores no finitos.');

% ============================================================
% N. MOSTRAR RESULTADOS DE LECTURA
% ============================================================

fprintf('Archivo leido correctamente.\n');

fprintf('Numero de muestras: %d\n',numel(t));

fprintf('Tiempo total: %.2f s\n',tiempoTotal);

fprintf('Tiempo operativo: %.2f s\n',tiempoOperativo);

fprintf('Descargas registradas: %d\n',descargas);

fprintf('Indicadores calculados: %d\n', ...
    numel(S.metricas));

end

% ============================================================
% FUNCION: EXTRAER SENAL DEL DATASET
% ============================================================

function [t,d] = senal_robustez(ds,k)

% Acceso al elemento del Dataset de Simulink

elemento = ds{k};

% Acceso al objeto Timeseries

v = elemento.Values;

% Extraer tiempo

t = v.Time(:);

% Extraer datos y eliminar dimensiones unitarias

x = squeeze(v.Data);

% Numero de muestras temporales

N = numel(t);

assert(N>0, ...
    'La senal_robustez no contiene muestras.');

% Orientar los datos para que la dimension temporal
% corresponda a las filas.

if size(x,1)~=N

    dim = find(size(x)==N,1);

    assert(~isempty(dim), ...
        'No se encontro la dimension temporal.');

    orden = [dim,setdiff(1:ndims(x),dim,'stable')];

    x = permute(x,orden);

end

% Matriz final:
%
% filas    = muestras temporales
% columnas = canales

d = reshape(x,N,[]);

assert(all(isfinite(t)), ...
    'La senal_robustez contiene tiempos no finitos.');

assert(all(isfinite(d(:))), ...
    'La senal_robustez contiene datos no finitos.');

end

% ============================================================
% FUNCION: CREAR FIGURA
% ============================================================

function f = nueva_figura(ancho,alto)

f = figure( ...
    'Color','w', ...
    'Units','centimeters', ...
    'Position',[2 2 ancho alto], ...
    'Renderer','painters');

set(f, ...
    'DefaultAxesFontName','Times New Roman', ...
    'DefaultTextFontName','Times New Roman', ...
    'DefaultAxesFontSize',10, ...
    'DefaultTextFontSize',10);

end

% ============================================================
% FUNCION: FORMATO DE EJES
% ============================================================

function formato_ejes()

grid on;
box on;

set(gca, ...
    'FontName','Times New Roman', ...
    'FontSize',10, ...
    'LineWidth',0.8, ...
    'GridLineStyle',':', ...
    'GridAlpha',0.35, ...
    'TickDir','out', ...
    'Color','w');

end

% ============================================================
% FUNCION: EXPORTAR FIGURAS EPS VECTORIALES
% ============================================================

function guardar_eps(fig,carpeta,nombre)

set(fig,'PaperPositionMode','auto');

ruta = fullfile(carpeta,nombre);

drawnow;

print(fig,ruta, ...
    '-depsc2', ...
    '-painters', ...
    '-r600');

fprintf('Figura exportada: %s\n',nombre); close(fig);

end

%% Validacion energetica
function [tabla,checks] = verificar_energia(logs,p,carpeta,referencia)

% =========================================================
% VALIDACION DE CONSISTENCIA ENERGETICA
% Backstepping integral - Pala electrica
%
% Utiliza exclusivamente datos reales de la cosimulacion
% MATLAB/Simulink y ROS2/Gazebo.
%
% No ejecuta ensayos aislados.
% No modifica el modelo dinamico.
% =========================================================

assert(isa(logs,'Simulink.SimulationData.Dataset'), ...
    'Se necesita logsout en formato Dataset.');

%% 1. EXTRACCION DE LAS SENALES

[tSim,Pm] = leer_energia(logs,'v5_Pm',3);

assert(all(diff(tSim)>0), ...
    'Los tiempos de Simulink deben ser crecientes.');

% Posiciones y velocidades articulares

q   = alinear_energia(logs,'v5_q',4,tSim);
dq  = alinear_energia(logs,'v5_dq',4,tSim);

% Esfuerzos solicitados por el controlador

sol = alinear_energia(logs,'v5_sol',4,tSim);

% Pares de los motores

T = alinear_energia(logs,'v5_Tm',3,tSim);

% Esfuerzos efectivos de los actuadores

tau = alinear_energia(logs,'v5_tau',3,tSim);

% Fuerzas del cable y del mecanismo de empuje

FH = alinear_energia(logs,'v5_FH',1,tSim);

Fc = alinear_energia(logs,'v5_Fcrowd',1,tSim);

Fcab = alinear_energia(logs,'v5_Fcable',1,tSim);

% Indicadores de limitacion

lim = alinear_energia(logs,'v5_lim',3,tSim);

% Potencia electrica

Pe4 = alinear_energia(logs,'v5_Pe4',4,tSim);

% Eliminar la articulacion bloqueada

Pe = Pe4(:,[1 3 4]);

% Potencia total del bus

Pbus = alinear_energia(logs,'v5_Pbus',1,tSim);

% Tiempo fisico de Gazebo

t = alinear_energia(logs,'v5_t',1,tSim);

% Informacion del ciclo

ciclo = alinear_energia(logs,'v5_ciclo',1,tSim);
fase  = alinear_energia(logs,'v5_fase',1,tSim);
en    = alinear_energia(logs,'v5_enable',1,tSim);
falla = alinear_energia(logs,'v5_falla',1,tSim);

% Esfuerzos enviados a Gazebo

tauR = alinear_energia(logs,'v5_tau_ros_in',3,tSim);

ext = alinear_energia(logs,'v5_ext',4,tSim);

ros = alinear_energia(logs,'v5_ros',3,tSim);

ren = alinear_energia(logs,'v5_ros_enable',1,tSim);

rfail = alinear_energia(logs,'v5_ros_falla',1,tSim);

%% 2. VERIFICACION DEL TIEMPO

assert(all(diff(t)>=-1e-9), ...
    'El reloj de Gazebo retrocede.');

assert(~any(falla~=0 | rfail~=0), ...
    'Se detectaron fallas de comunicacion.');

assert(numel(t)>1 && t(end)>t(1), ...
    'El reloj de Gazebo no avanzo.');

%% 3. DEFINIR LA VENTANA DE INTEGRACION

% Incluir el posicionamiento inicial.
% Finalizar cuando terminan los dos ciclos operativos.

fin = find(ciclo>=3,1,'first');

if isempty(fin)

    warning(['No se observaron los dos ciclos completos. ', ...
             'Se evaluara el intervalo disponible.']);

    fin = numel(t);
    completo = false;

else

    completo = true;

end

idx = 1:fin;

n = numel(t);

%% 4. GEOMETRIA DEL CABLE DE IZAJE

ell = zeros(n,1);
cH  = zeros(n,1);
L   = zeros(n,1);

for i = 1:n

    [ell(i),cH(i),L(i)] = geometria_energia(q(i,:),p);

end

%% 5. VELOCIDADES DE LOS ACCIONAMIENTOS

% Orden:
% Giro - Izaje - Empuje

v = [dq(:,1), ...
     ell.*dq(:,3)+cH.*dq(:,4), ...
     dq(:,4)];

% Relaciones cinematicas

kS = p.N_red(1);

kH = p.N_red(2)*p.k_reeving/p.R_tambor;

kC = p.N_red(3)/p.R_crowd;

k = [kS kH kC];

% Velocidades angulares de los motores

omega = v.*k;

%% 6. EFICIENCIAS

eta = p.eta_tr(:).';

ed = p.eta_ed(:).';

assert(all(eta>0 & eta<=1), ...
    'Eficiencia mecanica invalida.');

assert(all(ed>0 & ed<=1), ...
    'Eficiencia electrica invalida.');

%% 7. POTENCIA MECANICA DE SALIDA

% Esfuerzos efectivos, NO solicitados.

F = [tau(:,1),FH,Fc];

Psal = F.*v;

% Potencia mecanica articular total.
% Orden ROS: Giro, Empuje, Izaje.

Part = sum(tau.*dq(:,[1 4 3]),2);

%% 8. POTENCIA MECANICA ESPERADA EN EL MOTOR

% Motorizacion: Pm = Psal/eta
% Regeneracion: Pm = eta*Psal

Pm_ref = max(Psal,0)./eta ...
       + min(Psal,0).*eta;

%% 9. POTENCIA ELECTRICA ESPERADA

% Motorizacion: Pe = Pm/ed
% Regeneracion: Pe = ed*Pm

Pe_ref = max(Pm,0)./ed ...
       + min(Pm,0).*ed;

%% 10. PERDIDAS DE POTENCIA

% Perdidas de transmision

Ltr = Pm-Psal;

% Perdidas electricas

Led = Pe-Pm;

%% 11. PREDICCION INDEPENDIENTE

% Potencia electrica calculada desde la salida mecanica

Pe_ind = max(Pm_ref,0)./ed ...
       + min(Pm_ref,0).*ed;

% Residuales

res_tr = Pm-Pm_ref;

res_ed = Pe-Pe_ref;

res = Pe-Pe_ind;

res_art = Part-sum(Psal,2);

% Perdidas esperadas

Ltr_ref = Pm_ref-Psal;

Led_ref = Pe_ind-Pm_ref;

%% 12. VERIFICAR PAR Y SATURACION

valid = en~=0 & abs(ell)>1e-6 & L>1e-9;

Fhsol = zeros(n,1);

Fhsol(valid) = sol(valid,3)./ell(valid);

% Esfuerzos solicitados por accionamiento

Fsol = [sol(:,1), ...
        max(0,Fhsol), ...
        sol(:,4)-Fcab];

Psol = Fsol.*v;

% Conversion de esfuerzo solicitado a par de motor

Tsol = Fsol./(eta.*k);

mask = Psol<0;

Tmp = Fsol.*eta./k;

Tsol(mask) = Tmp(mask);

% Limites de potencia segun el sentido de operacion

cap = repmat(p.Pm_pos_max(:).',n,1);

tmp = repmat(p.Pm_neg_max(:).',n,1);

cap(mask) = tmp(mask);

% Limites de par

Tlim = repmat(p.Tm_max(:).',n,1);

m = abs(omega)>1e-6;

Tlim(m) = min(Tlim(m), ...
              cap(m)./abs(omega(m)));

% Par esperado despues de la saturacion

Tref = min(Tlim,max(-Tlim,Tsol));

Tref(~valid,:) = 0;

%% 13. TOLERANCIAS NUMERICAS

% Tolerancias propuestas para verificar las operaciones
% algebraicas, no especificaciones industriales.

atolW = 1;

rtol = 1e-8;

atolF = 0.1;

atolT = 1e-3;

%% 14. TABLA DE COMPROBACIONES

checks = table;

checks.nombre = strings(0,1);

checks.max_error = zeros(0,1);

checks.pasa = false(0,1);

% Comprobacion de potencia mecanica

checks = agregar_energia(checks, ...
    'Pm = Tm*omega [W]', ...
    Pm,T.*omega,idx,atolW,rtol);

% Eficiencia mecanica

checks = agregar_energia(checks, ...
    'Eficiencia mecanica [W]', ...
    Pm,Pm_ref,idx,atolW,rtol);

% Eficiencia electrica

checks = agregar_energia(checks, ...
    'Eficiencia electrica [W]', ...
    Pe,Pe_ref,idx,atolW,rtol);

% Potencia de la articulacion bloqueada

checks = agregar_energia(checks, ...
    'Potencia pasiva nula [W]', ...
    Pe4(:,2),zeros(n,1),idx,atolW,rtol);

% Potencia del bus

checks = agregar_energia(checks, ...
    'Bus = suma Pe [W]', ...
    Pbus,sum(Pe,2),idx,atolW,rtol);

% Proyeccion axial del cable

checks = agregar_energia(checks, ...
    'Proyeccion axial cable [N]', ...
    Fcab,cH.*FH,idx,atolF,rtol);

% Fuerza del motor y contribucion del cable

checks = agregar_energia(checks, ...
    'Empuje = motor + cable [N]', ...
    tau(:,2),Fc+Fcab,idx,atolF,rtol);

% Torque de elevacion

checks = agregar_energia(checks, ...
    'Izaje = brazo*cable [Nm]', ...
    tau(:,3),ell.*FH,idx,atolF,rtol);

% Potencia articular

checks = agregar_energia(checks, ...
    'Potencia articular [W]', ...
    Part,sum(Psal,2),idx,atolW,rtol);

% Par aplicado

checks = agregar_energia(checks, ...
    'Par aplicado y saturacion [Nm]', ...
    T,Tref,idx,atolT,rtol);

% Balance energetico independiente

checks = agregar_energia(checks, ...
    'Balance independiente [W]', ...
    res,zeros(n,3),idx,atolW,rtol);

% Perdidas mecanicas no negativas

checks = agregar_energia(checks, ...
    'Perdidas transmision no negativas [W]', ...
    min(Ltr,0),zeros(n,3),idx,atolW,0);

% Perdidas electricas no negativas

checks = agregar_energia(checks, ...
    'Perdidas electricas no negativas [W]', ...
    min(Led,0),zeros(n,3),idx,atolW,0);

% Limites de par

checks = agregar_energia(checks, ...
    'Limite de par [Nm]', ...
    max(abs(T)-p.Tm_max(:).',0), ...
    zeros(n,3),idx,atolT,0);

% Limites de potencia motriz

checks = agregar_energia(checks, ...
    'Limite motriz [W]', ...
    max(Pm-p.Pm_pos_max(:).',0), ...
    zeros(n,3),idx,atolW,0);

% Limites de potencia regenerativa

checks = agregar_energia(checks, ...
    'Limite regenerativo [W]', ...
    max(-Pm-p.Pm_neg_max(:).',0), ...
    zeros(n,3),idx,atolW,0);

% El cable solo trabaja a traccion

checks = agregar_energia(checks, ...
    'Tension no negativa [N]', ...
    min(FH,0),zeros(n,1),idx,atolF,0);

%% 15. VERIFICAR COMANDOS ENVIADOS A GAZEBO

ri = idx(ren(idx)~=0 & rfail(idx)==0);

assert(~isempty(ri), ...
    'No existen muestras ROS habilitadas.');

% Las perturbaciones se agregan una sola vez.

checks = agregar_energia(checks, ...
    'Comando ROS: perturbacion una vez [N/Nm]', ...
    ros,tauR+ext(:,[1 4 3]),ri,atolF,rtol);

% Comparacion antes y despues del Zero-Order Hold.
% Puede diferir por el muestreo de los bloques.

checks = agregar_energia(checks, ...
    'Actuador frente a entrada ROS [N/Nm]', ...
    tauR,tau,ri,atolF,rtol);

%% 16. INTEGRACION DE ENERGIA

% Integracion rectangular izquierda.
% Tiempo fisico de Gazebo.
% Conversion de joules a kWh.

tt = t(idx);

dt = diff(tt);

integ = @(x) sum( ...
    x(idx(1:end-1),:).*dt,1)/3.6e6;

% Energia electrica consumida

Econs = integ(max(Pe,0));

% Energia electrica potencialmente regenerable

Ereg = integ(max(-Pe,0));

% Energia mecanica de frenado

Efrenado = integ(max(-Pm,0));

% Energia electrica neta

Enet = Econs-Ereg;

% Trabajo mecanico neto

Wsal = integ(Psal);

% Perdidas de transmision

Wtr = integ(Ltr);

% Perdidas de conversion electrica

Wed = integ(Led);

% Prediccion energetica independiente

Eref = integ(Psal+Ltr_ref+Led_ref);

% Residual energetico independiente

residual = Enet-Eref;

%% 17. TIEMPO DE OPERACION MOTRIZ Y REGENERATIVA

Dmotor = integ(double(Pm>atolW))*3.6e6;

Dregen = integ(double(Pm<-atolW))*3.6e6;

Den = integ(double(en~=0))*3.6e6;

assert(Den>0, ...
    'No existe tiempo fisico habilitado.');

% Porcentaje de tiempo limitado.
% Incluye restricciones de tension del cable.

SatPct = 100*integ( ...
    double(lim~=0 & en~=0))*3.6e6/Den;

% Relacion energia regenerable/consumida

R = 100*Ereg./Econs;

R(Econs==0) = NaN;

%% 18. TABLA DE RESULTADOS ENERGETICOS

tabla = table( ...
    ["Giro";"Izaje";"Empuje"], ...
    Econs.', ...
    Ereg.', ...
    Enet.', ...
    Efrenado.', ...
    Wsal.', ...
    Wtr.', ...
    Wed.', ...
    residual.', ...
    Dmotor.', ...
    Dregen.', ...
    SatPct.', ...
    R.', ...
    'VariableNames',{ ...
    'Eje', ...
    'Econs_kWh', ...
    'Ereg_kWh', ...
    'Eneta_kWh', ...
    'Efrenado_kWh', ...
    'Wsal_kWh', ...
    'PerdTr_kWh', ...
    'PerdEd_kWh', ...
    'Residual_kWh', ...
    'Motriz_s', ...
    'Regen_s', ...
    'Limitado_pct', ...
    'R_pct'});

%% 19. MOSTRAR RESULTADOS

fprintf('\n');
fprintf('========================================\n');
fprintf(' COMPROBACIONES DE LA CONSISTENCIA ENERGETICA\n');
fprintf('========================================\n');

disp(checks);

fprintf('\n');
fprintf('========================================\n');
fprintf(' RESULTADOS ENERGETICOS POR ACCIONAMIENTO\n');
fprintf('========================================\n');

disp(tabla);

fprintf('\nIntervalo fisico: %.6f a %.6f s\n', ...
    tt(1),tt(end));

fprintf('Dos ciclos completos: %d\n',completo);

fprintf('\nEnergia consumida: %.8f kWh\n', ...
    sum(Econs));

fprintf('Energia regenerable: %.8f kWh\n', ...
    sum(Ereg));

fprintf('Energia neta: %.8f kWh\n', ...
    sum(Enet));

fprintf('Trabajo mecanico neto: %.8f kWh\n', ...
    sum(Wsal));

fprintf('Perdidas mecanicas: %.8f kWh\n', ...
    sum(Wtr));

fprintf('Perdidas electricas: %.8f kWh\n', ...
    sum(Wed));

fprintf('Residual energetico: %.12e kWh\n', ...
    sum(residual));

fprintf('Maximo intervalo fisico: %.6f s\n', ...
    max(dt));

fprintf('Relacion regenerable/consumida: %.4f %%\n', ...
    100*sum(Ereg)/sum(Econs));

fprintf('\nComprobaciones satisfactorias: %d de %d\n', ...
    sum(checks.pasa),height(checks));

if all(checks.pasa)

    fprintf('CONSISTENCIA NUMERICA SATISFACTORIA.\n');

else

    warning(['Existen comprobaciones fallidas. ', ...
             'Revisar las senales y su sincronizacion.']);

end

if any(Dmotor==0 | Dregen==0)

    warning(['No todos los accionamientos presentan ', ...
             'ambos regimenes durante el ciclo registrado.']);

end

%% 20. GUARDAR RESULTADOS

writetable(checks,fullfile(carpeta,'Comprobaciones_Energeticas.csv'));

writetable(tabla,fullfile(carpeta,'Energias_Accionamientos.csv'));

save(fullfile(carpeta,'Resultados_Validacion.mat'), ...
    'tabla','checks','t','tSim','idx', ...
    'Psal','Pm','Pe','Ltr','Led', ...
    'res','res_tr','res_ed','res_art', ...
    'Part','omega','ell','cH', ...
    'completo','p','fase');

%% 21. GRAFICA DE POTENCIAS

nom = {'Giro','Izaje','Empuje'};

f = figure( ...
    'Name','Validacion - Potencias por accionamiento', ...
    'Color','w');

for j = 1:3

    subplot(3,1,j);

    plot(tt,Psal(idx,j)/1000, ...
        'LineWidth',1.2);

    hold on;

    plot(tt,Pm(idx,j)/1000, ...
        'LineWidth',1.2);

    plot(tt,Pe(idx,j)/1000, ...
        'LineWidth',1.2);

    grid on;

    ylabel('Potencia (kW)');

    title(nom{j});

    legend('Salida mecanica', ...
           'Eje del motor', ...
           'Potencia electrica', ...
           'Location','best');

    set(gca,'FontSize',11);

end

xlabel('Tiempo Gazebo (s)');

exportgraphics(f,fullfile(carpeta,'Potencias_Validacion.pdf'), ...
    'ContentType','vector');
exportar_fig(f,carpeta,'Potencias_Validacion');

%% 22. GRAFICA DE PERDIDAS

f = figure( ...
    'Name','Validacion - Perdidas energeticas', ...
    'Color','w');

for j = 1:3

    subplot(3,1,j);

    plot(tt,Ltr(idx,j)/1000, ...
        'LineWidth',1.2);

    hold on;

    plot(tt,Led(idx,j)/1000, ...
        'LineWidth',1.2);

    grid on;

    ylabel('Perdidas (kW)');

    title(nom{j});

    legend('Transmision','Conversion electrica', ...
        'Location','best');

    set(gca,'FontSize',11);

end

xlabel('Tiempo Gazebo (s)');

exportgraphics(f,fullfile(carpeta,'Perdidas_Validacion.pdf'), ...
    'ContentType','vector');
exportar_fig(f,carpeta,'Perdidas_Validacion');

%% 23. GRAFICA DE RESIDUALES

f = figure( ...
    'Name','Validacion - Residuales', ...
    'Color','w');

subplot(4,1,1);

plot(tt,res_tr(idx,:));

grid on;

ylabel('Error (W)');

title('Residual de eficiencia mecanica');

legend(nom,'Location','best');

subplot(4,1,2);

plot(tt,res_ed(idx,:));

grid on;

ylabel('Error (W)');

title('Residual de eficiencia electrica');

subplot(4,1,3);

plot(tt,res(idx,:));

grid on;

ylabel('Error (W)');

title('Balance independiente');

subplot(4,1,4);

plot(tt,res_art(idx));

grid on;

ylabel('Error (W)');

xlabel('Tiempo Gazebo (s)');

title('Residual de potencia articular');

exportgraphics(f,fullfile(carpeta,'Residuales_Validacion.pdf'), ...
    'ContentType','vector');
exportar_fig(f,carpeta,'Residuales_Validacion');

%% 24. GRAFICA DEL BALANCE ENERGETICO

f = figure( ...
    'Name','Validacion - Balance energetico', ...
    'Color','w');

bar([Econs.', ...
     Ereg.', ...
     Enet.', ...
     Wtr.', ...
     Wed.']);

set(gca,'XTickLabel',nom);

ylabel('Energia (kWh)');

title('Balance energetico por accionamiento');

legend('Consumida', ...
       'Regenerable', ...
       'Neta', ...
       'Perdidas mecanicas', ...
       'Perdidas electricas', ...
       'Location','best');

grid on;

exportgraphics(f,fullfile(carpeta,'Balance_Validacion.pdf'), ...
    'ContentType','vector');
exportar_fig(f,carpeta,'Balance_Validacion');

% Contraste independiente de la ecuacion de balance publicada.
nombres={'Consumo';'Regenerable';'Trabajo mecanico neto';'Perdidas transmision';'Perdidas conversion';'Energia neta'};
x=[sum(Econs);sum(Ereg);sum(Wsal);sum(Wtr);sum(Wed);sum(Enet)];
r=[12.0149;4.5384;5.31193830;.98192254;1.18264508;7.47650592];
verificar_referencias(nombres,x,r,[5.01e-5;5.01e-5;repmat(5.01e-8,4,1)],carpeta,'Balance_Articulo');
if isfile(referencia)
    ref=load(referencia,'t','tSim','idx','Psal','Pm','Pe','Ltr','Led','res','res_tr','res_ed','res_art');
    actual={t,tSim,idx(:),Psal,Pm,Pe,Ltr,Led,res,res_tr,res_ed,res_art};
    campos={'t','tSim','idx','Psal','Pm','Pe','Ltr','Led','res','res_tr','res_ed','res_art'};
    diferencias=NaN(numel(campos),1);
    for j=1:numel(campos)
        if isfield(ref,campos{j})&&numel(ref.(campos{j}))==numel(actual{j})
            z=ref.(campos{j}); diferencias(j)=max(abs(double(z(:))-double(actual{j}(:))));
        end
    end
    writetable(table(campos(:),diferencias,'VariableNames',{'Senal','MaxDiferencia'}),fullfile(carpeta,'Contraste_Registro_Procesado.csv'));
end
writetable(table(tSim(1),tSim(end),t(1),t(end),nnz(diff(t)==0),tt(1),tt(end),completo, ...
    'VariableNames',{'InicioSimulink','FinSimulink','InicioGazebo','FinGazebo','IntervalosGazeboRepetidos','InicioIntegracion','FinIntegracion','CiclosCompletos'}),fullfile(carpeta,'Bases_Temporales.csv'));
assert(all(checks.pasa)&&completo,'No se verificaron todas las comprobaciones energeticas o faltan ciclos.');

fprintf('\nArchivos de validacion generados.\n');

end

%% ========================================================
% FUNCIONES AUXILIARES
% =========================================================

function [t,x] = leer_energia(ds,n,k)

el = ds.getElement(n);

s = el.Values;

assert(isa(s,'timeseries'), ...
    'Se esperaba timeseries para %s',n);

t = double(s.Time(:));

d = double(s.Data);

if s.IsTimeFirst

    x = reshape(d,numel(t),[]);

else

    x = reshape(d,[],numel(t)).';

end

assert(size(x,2)==k && ...
       all(isfinite(x(:))) && ...
       all(isfinite(t)), ...
       'Dimensiones o datos invalidos: %s',n);

end

%% ALINEAR TEMPORALMENTE LAS SENALES

function x = alinear_energia(ds,n,k,t)

[ts,a] = leer_energia(ds,n,k);

assert(all(diff(ts)>0), ...
    'Tiempos repetidos en el log %s',n);

if numel(ts)==numel(t) && ...
        all(abs(ts-t)<1e-8)

    x = a;

    return;

end

if numel(ts)<2

    error('Log insuficiente: %s',n);

end

ix = interp1(ts,1:numel(ts), ...
    t,'nearest','extrap');

ix = round(ix);

assert(all(abs(ts(ix)-t)<1e-8), ...
    'Faltan muestras sincronizadas en %s.',n);

x = a(ix,:);

end

%% RECONSTRUIR LA GEOMETRIA DEL CABLE

function [ell,c,L] = geometria_energia(q,p)

a = q(3);

R = [cos(a),  0, sin(a);
     0,       1, 0;
    -sin(a),  0, cos(a)];

u = p.eje_cable_d1(:);

u = u/norm(u);

r = R*(p.p_offset_cable(:) ...
      +q(4)*u ...
      +p.p_bail_cable(:));

w = p.p_polea_cabina(:) ...
   -p.p_pivote_cabina(:)-r;

L = norm(w);

assert(L>1e-9, ...
    'Geometria de cable singular.');

w = w/L;

m = cross(r,w);

ell = m(2);

c = dot(R*u,w);

c = min(1,max(-1,c));

end

%% AGREGAR COMPROBACION A LA TABLA

function tb = agregar_energia(tb,n,a,b,ix,atol,rtol)

a = a(ix,:);

b = b(ix,:);

d = abs(a-b);

ok = all(d(:)<= ...
    atol+rtol*max(abs(a(:)),abs(b(:))));

tb(end+1,:) = {string(n),max(d(:)),ok};

end
%% Esfuerzos y limites
function verificar_esfuerzos(archivoMAT,modelo,carpetaOut)
% Analisis de la ejecucion nominal de robustez. No modificar el SLX.
out=cargar(archivoMAT);
[~,mdl]=fileparts(modelo); abierto=bdIsLoaded(mdl);
if abierto
    assert(strcmp(get_param(mdl,'FileName'),modelo),'Ya esta abierto otro modelo con el mismo nombre');
else
    load_system(modelo);
end
cierre=onCleanup(@()cerrar_modelo(mdl,abierto)); %#ok<NASGU>
mw=get_param(mdl,'ModelWorkspace');
nombresPar={'g','eje_d1','p_d1_soporte','p_balde_mango','p_carga_balde','TAU_CORTE_MAX','F_CROWD_MAX','eje_cable_d1','p_offset_cable','p_bail_cable','p_polea_cabina','p_pivote_cabina','N_red','k_reeving','R_tambor','R_crowd','eta_tr','Pm_pos_max','Pm_neg_max','Tm_max'};
for k=1:numel(nombresPar)
    n=nombresPar{k}; assert(hasVariable(mw,n),'Falta parametro %s en Model Workspace',n);
    val=getVariable(mw,n); if isa(val,'Simulink.Parameter'),val=val.Value;end
    % Nombres locales fijos utilizados en la reconstruccion historica.
    eval([n '= val;']); %#ok<EVLDIR>
end
%% LECTURA DE SENALES

% Usar exclusivamente una ejecucion nominal (gamma_F = 1).
%
% Orden interno:
% [giro, bloqueada, izaje, empuje].
%
% Orden del esfuerzo efectivo compatible con ROS:
% [giro, empuje, izaje].
%
% Orden motor:
% [giro, izaje, empuje].

[tlog,t] = leer_esfuerzos(out,'v5_t',1);

q       = alinear_esfuerzos(out,'v5_q',4,tlog);
dq      = alinear_esfuerzos(out,'v5_dq',4,tlog);
sol     = alinear_esfuerzos(out,'v5_sol',4,tlog);
Qext    = alinear_esfuerzos(out,'v5_ext',4,tlog);
tauAct  = alinear_esfuerzos(out,'v5_tau',3,tlog);

FH      = alinear_esfuerzos(out,'v5_FH',1,tlog);
Fcable  = alinear_esfuerzos(out,'v5_Fcable',1,tlog);
Fcrowd  = alinear_esfuerzos(out,'v5_Fcrowd',1,tlog);

Tm      = alinear_esfuerzos(out,'v5_Tm',3,tlog);
Pm      = alinear_esfuerzos(out,'v5_Pm',3,tlog);
lim     = alinear_esfuerzos(out,'v5_lim',3,tlog);

masa    = alinear_esfuerzos(out,'masa',1,tlog);
enable  = alinear_esfuerzos(out,'v5_enable',1,tlog);
fase    = alinear_esfuerzos(out,'v5_fase',1,tlog);
ciclo   = alinear_esfuerzos(out,'v5_ciclo',1,tlog);

assert(all(diff(t)>=0), ...
    'Tiempo del modelo no monotono.');

N = numel(t);

assert(all(isfinite( ...
    [q,dq,sol,Qext,tauAct,FH,Fcable,Fcrowd, ...
    Tm,Pm,lim,masa,enable]),'all'), ...
    'Hay muestras no finitas. Revisar los registros.');

%% INTERVALOS DE EVALUACION

% Los indicadores de esfuerzos se calculan durante
% la simulacion completa, incluyendo homing,
% considerando las muestras habilitadas.

act = enable ~= 0;

assert(any(act), ...
    'No hay muestras habilitadas.');

k0 = find(ciclo >= 1 & fase >= 2,1,'first');

kf = find(ciclo >= 3,1,'first');

if isempty(kf)
    kf = N;
end

fprintf('\n');
fprintf('============================================\n');
fprintf('     VERIFICACION DE LA ESFUERZOS Y LIMITES\n');
fprintf('============================================\n');

fprintf('Numero de muestras: %d\n',N);

fprintf('Tiempo total: %.3f s\n',t(end)-t(1));

if ~isempty(k0)

    fprintf('Ventana operativa: %.3f a %.3f s\n', ...
        t(k0),t(kf));

    fprintf('Duracion operativa: %.3f s\n', ...
        t(kf)-t(k0));

end

%% 1. DESCOMPOSICION DE LA PERTURBACION NOMINAL

% Modelo_Terreno_Pala

u = eje_d1(:)/norm(eje_d1);

r0 = p_d1_soporte(:) ...
   + p_balde_mango(:) ...
   + p_carga_balde(:);

r = r0.' + q(:,4)*u.';

a = q(:,3);

%% Derivadas geometricas de la altura

dz_dr2 = -cos(a).*r(:,1) ...
         -sin(a).*r(:,3);

dz_dd1 = -sin(a)*u(1) ...
         +cos(a)*u(3);

%% Perturbaciones asociadas al peso

QpesoH = -masa*g.*dz_dr2;

QpesoC = -masa*g.*dz_dd1;

QpesoH(~act) = 0;
QpesoC(~act) = 0;

%% Perturbaciones asociadas al corte

QcorteH = Qext(:,3) - QpesoH;

QcorteC = Qext(:,4) - QpesoC;

%% Verificacion de los limites del terreno

fprintf('\n');
fprintf('--------------------------------------------\n');
fprintf(' DESCOMPOSICION DE ESFUERZOS\n');
fprintf('--------------------------------------------\n');

fprintf(['Maximo |corte izaje|: %.6f MN*m ' ...
         '(cota %.6f)\n'], ...
         max(abs(QcorteH(act)))/1e6, ...
         TAU_CORTE_MAX/1e6);

fprintf(['Maximo |corte empuje|: %.6f MN ' ...
         '(cota %.6f)\n'], ...
         max(abs(QcorteC(act)))/1e6, ...
         F_CROWD_MAX/1e6);

if max(abs(QcorteH(act))) > ...
        TAU_CORTE_MAX*(1+1e-6) || ...
   max(abs(QcorteC(act))) > ...
        F_CROWD_MAX*(1+1e-6)

    warning(['El corte reconstruido supera la cota nominal. ' ...
             'Revisar gamma_F, sincronizacion y parametros.']);

end

%% Compensacion realizada por el controlador

% La ley nominal compensa Qext con signo negativo.
%
% El residuo representa los demas terminos
% de la demanda del controlador.

compCorteH = -QcorteH;

compPesoH = -QpesoH;

restoH = sol(:,3) - compCorteH - compPesoH;

%% Verificacion del acoplamiento cable-empuje

resCrowd = tauAct(:,2) - Fcable - Fcrowd;

resHoist = sol(:,3) - tauAct(:,3);

fprintf(['Residual maximo suma de fuerzas ' ...
         'de empuje: %.6e N\n'], ...
         max(abs(resCrowd(act))));

fprintf(['Diferencia maxima izaje solicitado/aplicado: ' ...
         '%.6e N*m\n'], ...
         max(abs(resHoist(act))));

%% Identificacion de los esfuerzos maximos

ix = find(act);

[~,j] = max(abs(tauAct(act,3)));

ih = ix(j);

[~,j] = max(abs(tauAct(act,2)));

ic = ix(j);

%% Resultados en el pico de izaje

fprintf('\nPICO DE IZAJE\n');

fprintf('Tiempo: %.3f s\n',t(ih));

fprintf('Par solicitado: %.6f MN*m\n', ...
    sol(ih,3)/1e6);

fprintf('Par efectivo: %.6f MN*m\n', ...
    tauAct(ih,3)/1e6);

fprintf('Compensacion de corte: %.6f MN*m\n', ...
    compCorteH(ih)/1e6);

fprintf('Compensacion del peso: %.6f MN*m\n', ...
    compPesoH(ih)/1e6);

fprintf('Otros terminos: %.6f MN*m\n', ...
    restoH(ih)/1e6);

%% Resultados en el pico de empuje

fprintf('\nPICO DE EMPUJE\n');

fprintf('Tiempo: %.3f s\n',t(ic));

fprintf('Fuerza efectiva: %.6f MN\n', ...
    tauAct(ic,2)/1e6);

fprintf('Proyeccion del cable: %.6f MN\n', ...
    Fcable(ic)/1e6);

fprintf('Fuerza del motor: %.6f MN\n', ...
    Fcrowd(ic)/1e6);

%% 2. RECONSTRUCCION DE LOS PARES SOLICITADOS

% Misma geometria y conversiones de Actuadores_Pala.

uc = eje_cable_d1(:)/norm(eje_cable_d1);

ra = (p_offset_cable(:) ...
    + p_bail_cable(:)).' ...
    + q(:,4)*uc.';

ran = [ ...
    cos(a).*ra(:,1)+sin(a).*ra(:,3), ...
    ra(:,2), ...
    -sin(a).*ra(:,1)+cos(a).*ra(:,3)];

%% Geometria del cable

vc = (p_polea_cabina(:) ...
    - p_pivote_cabina(:)).' - ran;

Lc = sqrt(sum(vc.^2,2));

ucab = vc./max(Lc,1e-9);

ud = [ ...
    cos(a)*uc(1)+sin(a)*uc(3), ...
    repmat(uc(2),N,1), ...
    -sin(a)*uc(1)+cos(a)*uc(3)];

%% Proyeccion del cable y brazo de momento

cH = min(1,max(-1,sum(ud.*ucab,2)));

ell = ran(:,3).*ucab(:,1) ...
    - ran(:,1).*ucab(:,3);

valid = act ...
      & Lc > 1e-9 ...
      & abs(ell) > 1e-6;

assert(any(valid), ...
    'No existen muestras con geometria valida.');

%% Factores cinematicos de transmision

ks = [ ...
    N_red(1), ...
    N_red(2)*k_reeving/R_tambor, ...
    N_red(3)/R_crowd];

%% Velocidades operacionales

vel = [ ...
    dq(:,1), ...
    ell.*dq(:,3)+cH.*dq(:,4), ...
    dq(:,4)];

%% Velocidades angulares equivalentes de los motores

omega = vel.*ks;

%% Fuerzas solicitadas

FHsol = zeros(N,1);

FHsol(valid) = sol(valid,3)./ell(valid);

Fsol = [ ...
    sol(:,1), ...
    max(0,FHsol), ...
    sol(:,4)-Fcable];

%% Potencias solicitadas

Psol = Fsol.*vel;

eta = eta_tr(:).';

%% Conversion de esfuerzos a pares de motor

% Regimen motriz

Tsol = Fsol./(eta.*ks);

% Regimen regenerativo

Treg = Fsol.*eta./ks;

Tsol(Psol<0) = Treg(Psol<0);

%% Limites de potencia

Pcap = repmat(Pm_pos_max(:).',N,1);

Pneg = repmat(Pm_neg_max(:).',N,1);

Pcap(Psol<0) = Pneg(Psol<0);

%% Limite instantaneo de par

Tlim = repmat(Tm_max(:).',N,1);

velNoNula = abs(omega)>1e-6;

Tlim(velNoNula) = min( ...
    Tlim(velNoNula), ...
    Pcap(velNoNula)./abs(omega(velNoNula)));

%% Saturacion del par

Tpred = min(Tlim,max(-Tlim,Tsol));

Tpred(~valid,:) = 0;

Tsol(~valid,:) = 0;

%% 3. INDICADORES DE UTILIZACION

% Utilizacion del limite instantaneo de par

U = 100*abs(Tsol)./Tlim;

U(~valid,:) = NaN;

% Utilizacion de potencia motriz

Upos = 100*max(Pm,0)./Pm_pos_max(:).';

% Utilizacion de potencia regenerativa

Uneg = 100*max(-Pm,0)./Pm_neg_max(:).';

Upos(~valid,:) = NaN;

Uneg(~valid,:) = NaN;

%% Reconstruccion de indicadores de saturacion

flagPred = abs(Tpred-Tsol) > ...
    1e-6*max(1,abs(Tsol));

% El bloque tambien marca la demanda de tension
% negativa como limitacion del cable.

flagPred(:,2) = flagPred(:,2) ...
              | (valid & FHsol<0);

flagPred(act & ~valid,:) = true;

%% Verificacion del par reconstruido

errT = max( ...
    abs(Tpred(valid,:)-Tm(valid,:)),[],1);

%% Verificacion de la potencia mecanica

errPm = max( ...
    abs(Tm(valid,:).*omega(valid,:) ...
    - Pm(valid,:)),[],1);

fprintf('\n');
fprintf('--------------------------------------------\n');
fprintf(' VERIFICACION DE LOS ACCIONAMIENTOS\n');
fprintf('--------------------------------------------\n');

fprintf(['Residual par reconstruido [N*m]: ' ...
         '%.6e %.6e %.6e\n'],errT);

fprintf(['Residual Pm = Tm*omega [W]: ' ...
         '%.6e %.6e %.6e\n'],errPm);

fprintf(['Banderas no coincidentes ' ...
         '(muestras habilitadas): %d\n'], ...
         nnz(xor(flagPred(act,:),lim(act,:)~=0)));

if any(errT>1e-3) || ...
   any(errPm>1) || ...
   any(any(xor(flagPred(act,:),lim(act,:)~=0)))

    warning(['La reconstruccion no coincide plenamente ' ...
             'con el registro. Revisar parametros y ' ...
             'alineacion antes de publicar.']);

end

%% 4. CALCULO DEL TIEMPO DE SATURACION

% Tiempo real del modelo, ponderado por dt.
% No se utiliza solamente el numero de muestras.

dt = diff(t);

evaluado = act(1:end-1);

dur = sum(dt(evaluado));

assert(dur>0, ...
    'Duracion habilitada nula.');

limIntervalo = lim(1:end-1,:)~=0;

segLim = sum(dt.*evaluado.*limIntervalo,1);

satPct = 100*segLim/dur;

%% 5. TABLA DE RESULTADOS

Tabla = table( ...
    {'Giro';'Izaje';'Empuje'}, ...
    Tm_max(:), ...
    max(abs(Tm(act,:)),[],1).', ...
    max(U,[],1,'omitnan').', ...
    max(Upos,[],1,'omitnan').', ...
    max(Uneg,[],1,'omitnan').', ...
    segLim.', ...
    satPct.', ...
    'VariableNames',{ ...
    'Accionamiento', ...
    'ParMaxConfig_Nm', ...
    'ParMaxRegistrado_Nm', ...
    'UsoParInstantaneo_pct', ...
    'UsoPotMotriz_pct', ...
    'UsoPotFrenado_pct', ...
    'TiempoLimitado_s', ...
    'TiempoLimitado_pct'});

fprintf('\n');
fprintf('--------------------------------------------\n');
fprintf(' TABLA DE UTILIZACION DE LOS ACCIONAMIENTOS\n');
fprintf('--------------------------------------------\n');

disp(Tabla);

%% 6. CARPETA DE RESULTADOS



if ~exist(carpetaOut,'dir')
    mkdir(carpetaOut);
end

%% 7. FIGURA 1: DESCOMPOSICION DE ESFUERZOS

f1 = figure( ...
    'Color','w', ...
    'Units','centimeters', ...
    'Position',[2 2 18 16], ...
    'Renderer','painters');

tiledlayout(2,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Subgrafica A: esfuerzos de izaje

nexttile;

plot(t,tauAct(:,3)/1e6, ...
    'k','LineWidth',1.5);

hold on;

plot(t,compCorteH/1e6, ...
    '--','LineWidth',1.2);

plot(t,compPesoH/1e6, ...
    '-.','LineWidth',1.2);

plot(t,restoH/1e6, ...
    ':','LineWidth',1.3);

% Los tres terminos descomponen el par solicitado.
% Cuando hay saturacion, el par aplicado puede diferir.

if max(abs(resHoist(act)))>1e-3

    plot(t,sol(:,3)/1e6, ...
        'LineWidth',1.0);

    legend( ...
        'Par efectivo', ...
        'Comp. corte', ...
        'Comp. peso', ...
        'Otros términos', ...
        'Par solicitado', ...
        'Location','best');

else

    legend( ...
        'Par efectivo', ...
        'Comp. corte', ...
        'Comp. peso', ...
        'Otros términos', ...
        'Location','best');

end

ylabel('Par (MN·m)');

title('(a) Esfuerzos de izaje');

formato_esfuerzos(gca,t,k0,kf);

%% Subgrafica B: descomposicion del empuje

nexttile;

plot(t,tauAct(:,2)/1e6, ...
    'k','LineWidth',1.5);

hold on;

plot(t,Fcable/1e6, ...
    '--','LineWidth',1.2);

plot(t,Fcrowd/1e6, ...
    '-.','LineWidth',1.2);

legend( ...
    'Fuerza generalizada', ...
    'Proyección del cable', ...
    'Accionamiento de empuje', ...
    'Location','best');

ylabel('Fuerza (MN)');

xlabel('Tiempo (s)');

title('(b) Descomposición del empuje');

formato_esfuerzos(gca,t,k0,kf);

%% EXPORTACION FIGURA 1

% Configuracion de impresion

set(f1,'PaperPositionMode','auto');

set(f1,'InvertHardcopy','off');

drawnow;

% EPS vectorial a color

print(f1, ...
    fullfile(carpetaOut,'Esfuerzos_Accionamientos.eps'), ...
    '-depsc2','-painters','-r600');

% PDF vectorial

exportgraphics(f1, ...
    fullfile(carpetaOut,'Esfuerzos_Accionamientos.pdf'), ...
    'ContentType','vector');

% PNG de alta resolucion

exportgraphics(f1, ...
    fullfile(carpetaOut,'Esfuerzos_Accionamientos.png'), ...
    'Resolution',300);

fprintf('\nFigura de esfuerzos exportada correctamente.\n');

%% 8. FIGURA 2: UTILIZACION DE LOS ACCIONAMIENTOS

f2 = figure( ...
    'Color','w', ...
    'Units','centimeters', ...
    'Position',[2 2 18 18], ...
    'Renderer','painters');

tiledlayout(3,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

nombres = {'Giro','Izaje','Empuje'};

for i = 1:3

    nexttile;

    plot(t,U(:,i), ...
        'LineWidth',1.25);

    hold on;

    plot(t,Upos(:,i), ...
        '--','LineWidth',1.1);

    plot(t,Uneg(:,i), ...
        '-.','LineWidth',1.1);

    % Limite de utilizacion del 100 %

    yline(100,'k:', ...
        'HandleVisibility','off');

    if i == 1

        legend( ...
            'Par solicitado/límite instantáneo', ...
            'Potencia motriz/límite', ...
            'Potencia frenado/límite', ...
            'Location','best');

    end

    title(nombres{i});

    ylabel('Utilización (%)');

    vmax = max( ...
        [100;U(:,i);Upos(:,i);Uneg(:,i)], ...
        [],'omitnan');

    ylim([0,1.10*vmax]);

    formato_esfuerzos(gca,t,k0,kf);

end

xlabel('Tiempo (s)');

%% EXPORTACION FIGURA 2

set(f2,'PaperPositionMode','auto');

set(f2,'InvertHardcopy','off');

drawnow;

% EPS vectorial a color

print(f2, ...
    fullfile(carpetaOut,'Limites_Accionamientos.eps'), ...
    '-depsc2','-painters','-r600');

% PDF vectorial

exportgraphics(f2, ...
    fullfile(carpetaOut,'Limites_Accionamientos.pdf'), ...
    'ContentType','vector');

% PNG de alta resolucion

exportgraphics(f2, ...
    fullfile(carpetaOut,'Limites_Accionamientos.png'), ...
    'Resolution',300);

fprintf('Figura de limites exportada correctamente.\n');

%% 9. EXPORTACION DE TABLA

writetable(Tabla, ...
    fullfile(carpetaOut,'Limites_Accionamientos.csv'));

%% RESUMEN FINAL

fprintf('\n');
fprintf('============================================\n');
fprintf('        VERIFICACION FINALIZADA\n');
fprintf('============================================\n');

fprintf('\nArchivos generados:\n');

fprintf(' - Esfuerzos_Accionamientos.eps\n');
fprintf(' - Esfuerzos_Accionamientos.pdf\n');
fprintf(' - Esfuerzos_Accionamientos.png\n');

fprintf(' - Limites_Accionamientos.eps\n');
fprintf(' - Limites_Accionamientos.pdf\n');
fprintf(' - Limites_Accionamientos.png\n');

fprintf(' - Limites_Accionamientos.csv\n');

fprintf('\nResultados exportados en:\n%s\n', ...
    carpetaOut);

n={'Corte maximo izaje (Nm)';'Cota izaje (Nm)';'Corte maximo empuje (N)';'Cota empuje (N)';'Residual suma fuerzas empuje (N)';'Diferencia izaje solicitado/efectivo (Nm)';'Residual par giro (Nm)';'Residual par izaje (Nm)';'Residual par empuje (Nm)';'Residual Pm giro (W)';'Residual Pm izaje (W)';'Residual Pm empuje (W)';'Banderas discrepantes'};
x=[max(abs(QcorteH(act)));TAU_CORTE_MAX;max(abs(QcorteC(act)));F_CROWD_MAX;max(abs(resCrowd(act)));max(abs(resHoist(act)));errT(:);errPm(:);nnz(xor(flagPred(act,:),lim(act,:)~=0))];
writetable(table(n,x,'VariableNames',{'Indicador','Valor'}),fullfile(carpetaOut,'Comprobaciones_Esfuerzos.csv'));
assert(max(abs(QcorteH(act)))<=TAU_CORTE_MAX*(1+1e-6)&&max(abs(QcorteC(act)))<=F_CROWD_MAX*(1+1e-6),'Cotas del corte no verificadas');
assert(all(errT<=1e-3)&&all(errPm<=1)&&nnz(xor(flagPred(act,:),lim(act,:)~=0))==0,'Reconstruccion de accionamientos no coincide con registros');
end
function cerrar_modelo(mdl,abierto)
if ~abierto&&bdIsLoaded(mdl), close_system(mdl,0); end
end

%% ============================================================
%                    FUNCIONES LOCALES
% =============================================================

%% Funcion para leer_esfuerzos las senales de Simulink

function [tt,Y] = leer_esfuerzos(out,nombre,nc)

    x = [];

    try
        ds = out.get('logsout');
    catch
        ds = [];
    end

    if isa(ds,'Simulink.SimulationData.Dataset')

        try
            x = ds.getElement(nombre);
        catch
            x = [];
        end

    end

    if isempty(x)

        try
            x = out.get(nombre);
        catch
            x = [];
        end

    end

    assert(~isempty(x), ...
        'No se encontro la señal %s en out/logsout.', ...
        nombre);

    while isa(x,'Simulink.SimulationData.Dataset') || ...
          isa(x,'Simulink.SimulationData.Signal')

        if isa(x,'Simulink.SimulationData.Dataset')

            assert(x.numElements==1, ...
                'Dataset ambiguo para %s.',nombre);

            x = x.getElement(1);

        else

            x = x.Values;

        end

    end

    if isa(x,'timeseries')

        tt = x.Time(:);

        A = x.Data;

        if x.IsTimeFirst

            Y = reshape(A,numel(tt),[]);

        else

            Y = reshape(A,[],numel(tt)).';

        end

    elseif istimetable(x)

        tt = seconds( ...
            x.Properties.RowTimes ...
            - x.Properties.RowTimes(1));

        A = table2array(x);

        Y = reshape(A,numel(tt),[]);

    elseif isstruct(x) && ...
           isfield(x,'time') && ...
           isfield(x,'signals')

        tt = x.time(:);

        A = x.signals.values;

        if size(A,1)==numel(tt)

            Y = reshape(A,numel(tt),[]);

        else

            Y = reshape(A,[],numel(tt)).';

        end

    else

        error( ...
            'Formato de señal no previsto para %s: %s', ...
            nombre,class(x));

    end

    tt = double(tt);

    Y = double(Y);

    assert(size(Y,2)==nc, ...
        ['La señal %s tiene %d componentes; ' ...
         'se esperaban %d.'], ...
        nombre,size(Y,2),nc);

end

%% Funcion de alineacion temporal

function Y = alinear_esfuerzos(out,nombre,nc,tref)

    [ts,Y] = leer_esfuerzos(out,nombre,nc);

    if numel(ts)==numel(tref) && ...
       all(abs(ts-tref)<=1e-8)

        return;

    end

    [ts,ia] = unique(ts,'last');

    Y = Y(ia,:);

    assert(numel(ts)>=2, ...
        'Señal %s con tiempo insuficiente.',nombre);

    assert( ...
        tref(1)>=ts(1)-1e-8 && ...
        tref(end)<=ts(end)+1e-8, ...
        'La señal %s no cubre toda la ventana.',nombre);

    warning(['Alineando %s por retencion de orden cero; ' ...
             'comprobar residuales.'],nombre);

    Y = interp1( ...
        ts,Y, ...
        min(max(tref,ts(1)),ts(end)), ...
        'previous');

end

%% Funcion de formato_esfuerzos grafico

function formato_esfuerzos(ax,t,k0,kf)

    grid(ax,'on');

    box(ax,'on');

    set(ax, ...
        'FontName','Times New Roman', ...
        'FontSize',10, ...
        'LineWidth',0.8);

    xlim(ax,[t(1),t(end)]);

    if ~isempty(k0)

        xline(ax,t(k0),'k:', ...
            'HandleVisibility','off');

    end

    if kf<numel(t)

        xline(ax,t(kf),'k:', ...
            'HandleVisibility','off');

    end

end