function [M_tot, C_tot, G_tot] = evaluador_dinamico(q, dq)
%#codegen
% Dinamica de los cuerpos representados en Gazebo.
%
% Entradas 4x1:
% q  = [r1; coordenada fija; r2; d1]
% dq = [dr1; 0; dr2; dd1]
%
% La carga adicional y el terreno actuan mediante tau_ext.
% El cable se representa en el bloque de actuadores.
% No se agregan esas fuerzas nuevamente en este evaluador.

q3  = [q(1);  q(3);  q(4)];
dq3 = [dq(1); dq(3); dq(4)];

M3 = Matriz_M3(q3);
C3 = Matriz_C3(q3, dq3);
G3 = Vector_G3(q3);

M_tot = zeros(4,4);
C_tot = zeros(4,4);
G_tot = zeros(4,1);

idx = [1,3,4];

M_tot(idx,idx) = M3;
C_tot(idx,idx) = C3;
G_tot(idx)     = G3;

end