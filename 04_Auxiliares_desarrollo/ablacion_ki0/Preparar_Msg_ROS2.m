function [data_128,current_len,tau_envio_ros] = ...
 Preparar_Msg_ROS2(tau_act_ros,tau_ext,habilitado,falla)
%#codegen
% Signals: tau_act_ros(3), tau_ext(4), habilitado, falla.
% Output 3 is the ACTUAL net command for plotting, in ROS order.
% External forces are added ONCE, after actuator allocation/limits.
% On communication fault retain the last complete net command. This is
% a zero-order hold, NOT a mechanical brake or gravity-safe stop.
% Pause Gazebo and restart the experiment after resolving a latched fault.
persistent ultimo
if isempty(ultimo), ultimo=zeros(3,1); end
if habilitado(1)~=0 && falla(1)==0 && ...
 all(isfinite(tau_act_ros(:))) && all(isfinite(tau_ext(:)))
 ultimo=tau_act_ros+[tau_ext(1);tau_ext(4);tau_ext(3)];
end
tau_envio_ros=ultimo;
data_128=zeros(128,1);
data_128(1:3)=tau_envio_ros;
current_len=uint32(3);
end
