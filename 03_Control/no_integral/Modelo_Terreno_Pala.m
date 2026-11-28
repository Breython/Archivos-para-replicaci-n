function [mload,F_crowd,tau_terreno,fase] = Modelo_Terreno_Pala( ...
 q,dq,t_sim,fase_ref,habilitado,ACTIVAR_PERTURBACION,g,M_MAX,T_DUMP, ...
 F_CROWD_MAX,TAU_CORTE_MAX,V_SUAVE_CROWD,V_SUAVE_IZAJE, ...
 p_carga_balde,p_d1_soporte,p_balde_mango,eje_d1, ...
 P_inicio,P_excava,P_camion,tol_pos_homing,tol_vel_homing)
%#codegen
% Signals: q(4), dq(4), t_sim=t_modelo, fase_ref, habilitado.
% Remaining inputs are Parameters. Generalized external forces WITH SIGN.
% Equivalent weight/cutting only: NO added payload inertia, no tooth model.
% Terrain phase: 1 empty/wait; 2 cut; 3 carrying; 4 unloading.
persistent masa pmax prevfase corte descargando mdump tdump tprev
if isempty(masa)
 masa=0; pmax=0; prevfase=0; corte=false;
 descargando=false; mdump=0; tdump=0; tprev=0;
end
mload=masa; F_crowd=0.0; tau_terreno=zeros(4,1); fase=1.0;
if masa>0, fase=3; end
if habilitado(1)==0, return; end
if ~isfinite(t_sim) || any(~isfinite(q(:))) || any(~isfinite(dq(:))), return; end
if t_sim<tprev
 masa=0; pmax=0; prevfase=0; corte=false; descargando=false;
end
tprev=t_sim;
if ~ACTIVAR_PERTURBACION
 masa=0; pmax=0; corte=false; descargando=false;
 mload=0; fase=1; prevfase=fase_ref; return;
end
assert(M_MAX>=0 && T_DUMP>0 && V_SUAVE_CROWD>0 && V_SUAVE_IZAJE>0);
assert(P_excava(2)>P_inicio(2));
qm=[q(1);q(3);q(4)]; vm=[dq(1);dq(3);dq(4)];
if fase_ref~=2, corte=false; end
if fase_ref==2 && prevfase~=2, pmax=0; end
% Activate cutting only in the commanded cutting phase, near start posture.
if fase_ref==2 && ~corte && all(abs(qm-P_inicio)<=tol_pos_homing)
 corte=true;
end
prevfase=fase_ref;
lo=min(P_inicio,P_excava)-tol_pos_homing;
hi=max(P_inicio,P_excava)+tol_pos_homing;
zona=all(qm>=lo & qm<=hi);
Q_corte=zeros(4,1);
if fase_ref==2 && corte && zona
 fase=2;
 s=(q(3)-P_inicio(2))/(P_excava(2)-P_inicio(2));
 s=min(1,max(0,s));
 if dq(3)>0
  pmax=max(pmax,s);
  masa=max(masa,M_MAX*pmax^2*(3-2*pmax));
 end
 intensidad=sin(pi*s)^2;
 Q_corte(4)=-F_CROWD_MAX*intensidad*tanh(dq(4)/V_SUAVE_CROWD);
 Q_corte(3)=-TAU_CORTE_MAX*intensidad*tanh(dq(3)/V_SUAVE_IZAJE);
 F_crowd=abs(Q_corte(4));
end
P_cam_izq = [ 1.570796; 0.45; -0.80];
P_cam_der = [-1.570796; 0.45; -0.80];
llego_izq = all(abs(qm - P_cam_izq) <= tol_pos_homing);
llego_der = all(abs(qm - P_cam_der) <= tol_pos_homing);
llego_camion = (llego_izq || llego_der || all(abs(qm - P_camion) <= tol_pos_homing)) && ...
             all(abs(vm)<=tol_vel_homing);
if fase_ref==5 && llego_camion && masa>0 && ~descargando
 descargando=true; mdump=masa; tdump=t_sim;
end
if descargando
 % Once unloading begins, complete it using Gazebo time.
 u=min(1,max(0,(t_sim-tdump)/T_DUMP));
 masa=mdump*(1-(10*u^3-15*u^4+6*u^5)); fase=4;
 if u>=1, masa=0; descargando=false; fase=1; end
end
masa=min(M_MAX,max(0,masa)); mload=masa;
u=eje_d1/norm(eje_d1);
r=p_d1_soporte+q(4)*u+p_balde_mango+p_carga_balde;
dz_dr2=-cos(q(3))*r(1)-sin(q(3))*r(3);
dz_dd1=-sin(q(3))*u(1)+cos(q(3))*u(3);
Q_peso=zeros(4,1);
Q_peso(3)=-masa*g*dz_dr2;
Q_peso(4)=-masa*g*dz_dd1;
tau_terreno=Q_corte+Q_peso;
end
