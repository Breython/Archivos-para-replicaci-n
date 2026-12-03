function [tau_tot, terminos_r2] = ley_control( ...
    M_tot, C_tot, G_tot, alpha, d_alpha, ...
    e1, e2, Kd, dq_real, habilitado, tau_ext, D)
%#codegen
% Backstepping con compensacion de perturbaciones conocidas.
%
% Orden interno de los vectores 4x1:
%   [r1; coordenada fija; r2; d1]
%
% Convencion de la planta:
%   M*ddq + C*dq + G + D*dq = tau_act + tau_ext
%
% Por tanto, el esfuerzo solicitado al actuador es:
%   tau_tot = tau_backstepping - tau_ext
%
% tau_ext incluye las fuerzas externas CON SU SIGNO:
% peso adicional del mineral y resistencia de excavacion.
%
% La saturacion de actuadores se mantiene fuera de este bloque.
%
% terminos_r2: vector 6x1, todos sus componentes en N*m:
%   (1) M_tot*d_alpha
%   (2) C_tot*alpha
%   (3) G_tot
%   (4) D*dq_real
%   (5) -e1-Kd*e2
%   (6) -tau_ext
%
% La suma de los seis componentes es tau_tot(3).

tau_tot     = zeros(4, 1);
terminos_r2 = zeros(6, 1);

% Compatible con habilitado booleano o double 0/1.
if habilitado(1) == 0
    return;
end

% Amortiguamiento viscoso del Xacro:
% orden [r1; fija; r2; d1].
% D: parametro 4x4 del Model Workspace, igual al amortiguamiento Xacro.

% Copias de las señales.
a     = alpha;
da    = d_alpha;
e     = e1;
s     = e2;
v     = dq_real;
Q_ext = tau_ext;

% La coordenada fija no participa en el control.
a(2)     = 0.0;
da(2)    = 0.0;
e(2)     = 0.0;
s(2)     = 0.0;
v(2)     = 0.0;
Q_ext(2) = 0.0;

% Terminos de la ley de control.
aporte_M   = M_tot * da;
aporte_C   = C_tot * a;
aporte_G   = G_tot;
aporte_D   = D * v;
aporte_FB  = -e - Kd * s;

% Compensacion de las fuerzas externas conocidas.
aporte_EXT = -Q_ext;

% Esfuerzo solicitado antes de adaptacion y saturacion.
tau_tot = aporte_M + aporte_C + aporte_G ...
    + aporte_D + aporte_FB + aporte_EXT;

tau_tot(2) = 0.0;

% Diagnostico de elevacion r2.
terminos_r2(1) = aporte_M(3);
terminos_r2(2) = aporte_C(3);
terminos_r2(3) = aporte_G(3);
terminos_r2(4) = aporte_D(3);
terminos_r2(5) = aporte_FB(3);
terminos_r2(6) = aporte_EXT(3);

end