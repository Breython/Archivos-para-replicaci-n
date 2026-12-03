function [qd,dqd,ddqd,habilitado,fase,inicio_ciclo,t_ciclo,numero_ciclo,t_modelo,falla] = ...
 generador_trayectorias(t,q_real,dq_real,isNew,stamp_sec,stamp_nanosec, ...
 q2_fija,P_cero,P_inicio,P_excava,P_salida,P_camion, ...
 T_HOMING_TRAJ,T_ASENTAMIENTO,T_TRANSICION,T_CICLO, ...
 tol_pos_homing,tol_vel_homing,t_fases_ciclo,q_min_ros,q_max_ros, ...
 T_FRENADO_REF,T_TIMEOUT_ESTADO,V_REF_MAX,A_REF_MAX,T_DUMP)
%#codegen
% SIGNAL INPUTS: t (Simulink Clock), q_real(4), dq_real(4), isNew,
% stamp_sec, stamp_nanosec (from SAME JointState message).
% All remaining inputs: Scope=Parameter in Symbols pane.
% Outputs double. t_modelo: elapsed Gazebo time from first valid message.
% falla latched: 0 OK, 1 no fresh stamp, 2 clock reset, 3 invalid
% initial path/state, 4 malformed/nonfinite state. Restart both simulations
% after resolving a fault. Disabling control DOES NOT pause Gazebo.
% phase: 0 preparation, 1 approach/wait, 2 cut, 3 exit, 4 swing,
% 5 dump, 6 return. Cycle duration may exceed T_CICLO (arrival gates).

persistent init est q0 v0 qb ts te tgood wallprev rosbase rosprev
persistent seg ncycle tcstart fault qlast vlast alast tr_last announced
if isempty(init)
 init=false; est=0; q0=zeros(3,1); v0=zeros(3,1); qb=zeros(3,1);
 ts=0; te=-1; tgood=0; wallprev=0; rosbase=0; rosprev=0;
 seg=1; ncycle=0; tcstart=0; fault=0; announced=0;
 qlast=[0;q2_fija;0;0]; vlast=zeros(4,1); alast=zeros(4,1); tr_last=0;
end
qd=qlast; dqd=vlast; ddqd=alast;
habilitado=0.0; fase=0.0; inicio_ciclo=0.0;
t_ciclo=0.0; numero_ciclo=ncycle; t_modelo=tr_last; falla=fault;
if ~isfinite(t), fault=4; falla=fault; return; end
% Restart all persistent data by restarting the simulation, not ROS alone.
if t<wallprev, fault=2; end
wallprev=t;
if fault~=0, falla=fault; return; end
assert(T_FRENADO_REF>0 && T_TIMEOUT_ESTADO>0 && T_ASENTAMIENTO>0);
assert(T_HOMING_TRAJ>0 && T_TRANSICION>0 && T_DUMP>0);
assert(all(V_REF_MAX>0) && all(A_REF_MAX>0));
assert(all(diff(t_fases_ciclo)>0));
assert(abs(t_fases_ciclo(1))<1e-9 && abs(t_fases_ciclo(7)-T_CICLO)<1e-9);
lo=[q_min_ros(1);q_min_ros(3);q_min_ros(2)];
hi=[q_max_ros(1);q_max_ros(3);q_max_ros(2)];
assert(all(lo<hi));
assert(all(P_cero>=lo & P_cero<=hi));
assert(all(P_inicio>=lo & P_inicio<=hi));
assert(all(P_excava>=lo & P_excava<=hi));
assert(all(P_salida>=lo & P_salida<=hi));
assert(all(P_camion>=lo & P_camion<=hi));
newstate=false;
if isNew(1)
 if any(~isfinite(q_real(:))) || any(~isfinite(dq_real(:))) || ...
    ~isfinite(double(stamp_sec)) || ~isfinite(double(stamp_nanosec)) || ...
    double(stamp_sec)<0 || double(stamp_nanosec)<0 || double(stamp_nanosec)>=1e9
  fault=4; falla=fault; return;
 end
 rtime=double(stamp_sec)+1e-9*double(stamp_nanosec);
 if init && rtime<rosprev-1e-9
  fault=2; falla=fault; return;
 end
 if ~init || rtime>rosprev+1e-9
  newstate=true; tgood=t; rosprev=rtime;
 end
 if ~init
  qm=[q_real(1);q_real(3);q_real(4)];
  vm=[dq_real(1);dq_real(3);dq_real(4)];
  % Small allowance for numerical penetration at Gazebo joint stops.
  epsq=[0.001;0.001;0.002];
  q0=qm; v0=vm;
  qb=min(hi,max(lo,q0+0.5*T_FRENADO_REF*v0));
  % Bernstein convex hull bounds the ENTIRE quintic, not a sampled plot.
  if ~path_inside(q0,qb,v0,T_FRENADO_REF,lo-epsq,hi+epsq)
   fault=3; falla=fault; return;
  end
  rosbase=rtime; ts=0; est=0; te=-1; init=true;
 end
end
if ~init, return; end
if t-tgood>T_TIMEOUT_ESTADO
 fault=1; falla=fault; return;
end
tr=rosprev-rosbase;
t_modelo=tr; tr_last=tr;
qm=[q_real(1);q_real(3);q_real(4)];
vm=[dq_real(1);dq_real(3);dq_real(4)];
habilitado=1.0;
qa=qb; va=zeros(3,1); aa=zeros(3,1);
if est==0
 % Brake REFERENCE smoothly; actual deceleration still depends on actuators.
 [qa,va,aa]=quintica(tr-ts,T_FRENADO_REF,q0,qb,v0);
 if tr-ts>=T_FRENADO_REF, est=1; te=-1; end
elseif est==1
 qa=qb;
 [te,ready]=asentado(qm,vm,qb,tol_pos_homing,tol_vel_homing,tr,te,newstate,T_ASENTAMIENTO);
 if ready, est=2; ts=tr; te=-1; end
elseif est==2
 T=duracion(qb,P_cero,T_HOMING_TRAJ,V_REF_MAX,A_REF_MAX);
 [qa,va,aa]=quintica(tr-ts,T,qb,P_cero,zeros(3,1));
 if tr-ts>=T, est=3; te=-1; end
elseif est==3
 qa=P_cero;
 [te,ready]=asentado(qm,vm,P_cero,tol_pos_homing,tol_vel_homing,tr,te,newstate,T_ASENTAMIENTO);
 if ready, est=4; ts=tr; te=-1; end
elseif est==4
 fase=1;
 T=duracion(P_cero,P_inicio,T_TRANSICION,V_REF_MAX,A_REF_MAX);
 [qa,va,aa]=quintica(tr-ts,T,P_cero,P_inicio,zeros(3,1));
 if tr-ts>=T
  [te,ready]=asentado(qm,vm,P_inicio,tol_pos_homing,tol_vel_homing,tr,te,newstate,T_ASENTAMIENTO);
  if ready
   est=5; seg=1; ts=tr; tcstart=tr; ncycle=1; te=-1;
   % Publish the first cycle number next step, with its actual cut phase.
  end
 end
 else
  numero_ciclo=ncycle; t_ciclo=tr-tcstart;
  if ncycle>announced, inicio_ciclo=1.0; announced=ncycle; end

  if ncycle > 2
   % Ambos ciclos operacionales completados (ambos camiones cargados).
   % La pala permanece en reposo seguro en P_inicio.
   fase=1.0;
   qa=P_inicio; va=zeros(3,1); aa=zeros(3,1);
  else
   % Seleccion del camion segun el ciclo operacional:
   % Ciclo 1 (impar): Camion Izquierdo (+90 deg = +1.570796 rad)
   % Ciclo 2 (par):   Camion Derecho (-90 deg = -1.570796 rad)
   if mod(ncycle, 2) == 1
    P_camion_k = [ 1.570796; 0.45; -0.80];
   else
    P_camion_k = [-1.570796; 0.45; -0.80];
   end

   % Fixed-size tables, columns are consecutive motion endpoints.
   starts=[P_inicio,P_excava,P_salida,P_camion_k,P_camion_k,P_inicio];
   ends=[P_excava,P_salida,P_camion_k,P_camion_k,P_inicio,P_inicio];
   phases=[2,3,4,5,6,1];
   fase=phases(seg);
   Tnom=t_fases_ciclo(seg+1)-t_fases_ciclo(seg);
   T=duracion(starts(:,seg),ends(:,seg),Tnom,V_REF_MAX,A_REF_MAX);
   [qa,va,aa]=quintica(tr-ts,T,starts(:,seg),ends(:,seg),zeros(3,1));
   need=T_ASENTAMIENTO;
   if seg==4
    % Terrain can start unloading only at actual truck posture.
    need=T_ASENTAMIENTO+T_DUMP;
   end
   if tr-ts>=T
    [te,ready]=asentado(qm,vm,ends(:,seg),tol_pos_homing,tol_vel_homing,tr,te,newstate,need);
    if ready
     te=-1; ts=tr;
     if seg==6
      seg=1; ncycle=ncycle+1; tcstart=tr;
     else
      seg=seg+1;
     end
    end
   end
  end
 end
qd=[qa(1);q2_fija;qa(2);qa(3)];
dqd=[va(1);0;va(2);va(3)];
ddqd=[aa(1);0;aa(2);aa(3)];
qlast=qd; vlast=dqd; alast=ddqd;
falla=fault;
end

function [q,v,a]=quintica(t,T,q0,qf,v0)
if t>=T, q=qf; v=zeros(3,1); a=zeros(3,1); return; end
u=max(0,t/T); d=qf-q0; V=T*v0;
c3=10*d-6*V; c4=-15*d+8*V; c5=6*d-3*V;
q=q0+V*u+c3*u^3+c4*u^4+c5*u^5;
v=(V+3*c3*u^2+4*c4*u^3+5*c5*u^4)/T;
a=(6*c3*u+12*c4*u^2+20*c5*u^3)/(T*T);
end
function T=duracion(q0,qf,Tmin,vmax,amax)
% Exact peak bounds for rest-to-rest quintic: 1.875 and 10/sqrt(3).
d=abs(qf-q0);
T=max(Tmin,max(1.875*d./vmax));
T=max(T,max(sqrt((10/sqrt(3))*d./amax)));
end
function ok=path_inside(q0,qf,v0,T,lo,hi)
b=[q0,q0+T*v0/5,q0+2*T*v0/5,qf,qf,qf];
ok=true;
for j=1:6
 if any(b(:,j)<lo) || any(b(:,j)>hi), ok=false; end
end
end
function [te,ready]=asentado(q,v,target,ep,ev,t,te,newstate,T)
ready=false;
if ~all(abs(q-target)<=ep) || ~all(abs(v)<=ev)
 te=-1;
elseif newstate
 if te<0, te=t; end
 ready=(t-te>=T);
end
end
