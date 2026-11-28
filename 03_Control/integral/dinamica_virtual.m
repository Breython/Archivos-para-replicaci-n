function [alpha,d_alpha,de0] = dinamica_virtual( ...
 e1,e0,dq,dqd,ddqd,Kp,Ki,habilitado,limitado_z1,t_modelo,e0_max,Ts_control)
%#codegen
% Signals: original inputs plus t_modelo. e0_max and Ts_control Parameters.
% Kp/Ki remain SIGNALS from existing Constant blocks.
% BLOCK MUST RUN discretely at Ts_control.
% e0 integrator: Discrete-Time Integrator, Forward Euler, Ts_control, IC=0.
% de0 is scaled so that Ts_control*de0 integrates in GAZEBO time.
% d_alpha uses the unscaled physical derivative of the integral error.
persistent tprev
if isempty(tprev), tprev=t_modelo; end
alpha=zeros(4,1); d_alpha=zeros(4,1); de0=zeros(4,1);
dt=max(0,t_modelo-tprev); tprev=t_modelo;
if habilitado(1)==0, return; end
assert(Ts_control>0);
e=e1; z=e0; v=dq; vd=dqd; ad=ddqd;
e(2)=0; z(2)=0; v(2)=0; vd(2)=0; ad(2)=0;
zi=e;
for i=1:4
 if (z(i)>=e0_max(i) && e(i)>0) || (z(i)<=-e0_max(i) && e(i)<0)
  zi(i)=0;
 end
end
if any(limitado_z1(:)>0.5), zi(:)=0; end
zi(2)=0;
alpha=vd-Kp*e-Ki*z;
d_alpha=ad-Kp*(v-vd)-Ki*zi;
de0=zi*(dt/Ts_control);
alpha(2)=0; d_alpha(2)=0; de0(2)=0;
end
