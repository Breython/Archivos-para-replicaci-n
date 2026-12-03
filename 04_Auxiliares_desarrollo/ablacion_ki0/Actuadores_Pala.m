function [tau_act_ros, F_H, limitado, P_motor, ...
          F_cable_crowd, F_crowd_act] = ...
    Actuadores_Pala(tau_sol, q_real, dq_real, habilitado, N_red, eta_tr, Tm_max, Pm_pos_max, Pm_neg_max, k_reeving, R_crowd, R_tambor, p_polea_cabina, p_pivote_cabina, p_offset_cable, p_bail_cable, eje_cable_d1)
%#codegen
% =========================================================================
% ASIGNACION DE ACTUADORES CON CINEMATICA DE CABLE Y POTENCIA INDUSTRIAL
% =========================================================================

tau_act_ros   = zeros(3, 1);
F_H           = 0.0;
F_cable_crowd = 0.0;
F_crowd_act   = 0.0;
limitado      = zeros(3, 1);
P_motor       = zeros(3, 1);

if ~all(isfinite(q_real(:))) || ~all(isfinite(dq_real(:))) || ~all(isfinite(tau_sol(:)))
    limitado(:) = 1.0;
    return;
end

r2 = q_real(3);
d1 = q_real(4);

P_polea = p_polea_cabina;
P_pivote = p_pivote_cabina;
P_offset = p_offset_cable;
P_bail = p_bail_cable;

u_d1 = eje_cable_d1;
u_d1 = u_d1 / norm(u_d1);

cr2 = cos(r2);
sr2 = sin(r2);
Ry  = [ cr2, 0.0,  sr2;
        0.0, 1.0,  0.0;
       -sr2, 0.0,  cr2];

r_anclaje = Ry * (P_offset + d1 * u_d1 + P_bail);
P_anclaje = P_pivote + r_anclaje;

v_cable = P_polea - P_anclaje;
L_cable = norm(v_cable);

if L_cable <= 1.0e-9
    limitado(:) = 1.0;
    return;
end

u_cable = v_cable / L_cable;
u_crowd = Ry * u_d1;

proy_crowd = dot(u_crowd, u_cable);
proy_crowd = min(1.0, max(-1.0, proy_crowd));

momento_unitario = cross(r_anclaje, u_cable);
brazo_r2 = momento_unitario(2);

if abs(brazo_r2) <= 1.0e-6
    limitado(:) = 1.0;
    return;
end

if habilitado(1) == 0
    return;
end

v_giro = dq_real(1);
v_r2   = dq_real(3);
v_d1   = dq_real(4);

k_giro  = N_red(1);
k_izaje = N_red(2) * k_reeving / R_tambor;
k_crowd = N_red(3) / R_crowd;

% Giro
[Q_giro, P_motor(1), limitado(1)] = limitar_accionamiento( ...
    tau_sol(1), v_giro, k_giro, eta_tr(1), ...
    Tm_max(1), Pm_pos_max(1), Pm_neg_max(1));

% Izaje (Hoist)
FH_solicitada = tau_sol(3) / brazo_r2;

% El cable tira; no aplica compresion ni un torque directo de descenso.
v_izaje = brazo_r2 * v_r2 + proy_crowd * v_d1;
[F_H, P_motor(2), limitado(2)] = limitar_accionamiento( ...
    max(0.0, FH_solicitada), v_izaje, k_izaje, eta_tr(2), ...
    Tm_max(2), Pm_pos_max(2), Pm_neg_max(2));
if FH_solicitada < 0.0
    limitado(2) = 1.0;
end
tau_act_ros(3) = brazo_r2 * F_H;
% F_H es fuerza RESULTANTE equivalente, no tension de un unico ramal.
% T_linea = F_H/k_reeving bajo la hipotesis de ramales equivalentes.

F_cable_crowd = proy_crowd * F_H;

% Empuje (Crowd)
FC_solicitada = tau_sol(4) - F_cable_crowd;

% Correccion fisica de accionamiento:
% Cuando la articulacion prismatica sube en contra de la gravedad (v_d1 > 0),
% el motor de empuje aporta esfuerzo motor (consumo). Si la componente del cable
% de izaje ya equilibra o supera la carga requerida (F_cable_crowd >= tau_sol(4)),
% el accionamiento de empuje queda aliviado (FC_solicitada = 0), evitando que el
% cable de izaje induzca una falsa regeneracion en contra de la gravedad.
if v_d1 > 0.0 && FC_solicitada < 0.0
    FC_solicitada = 0.0;
end

[F_crowd_act, P_motor(3), limitado(3)] = limitar_accionamiento( ...
    FC_solicitada, v_d1, k_crowd, eta_tr(3), ...
    Tm_max(3), Pm_pos_max(3), Pm_neg_max(3));

tau_act_ros(1) = Q_giro;
tau_act_ros(2) = tau_sol(4);

end

function [esf_aplicado, Pm, recortado] = limitar_accionamiento( ...
    esf_solicitado, vel_salida, k, eta, Tmax, Ppos, Pneg)
esf_aplicado = 0.0;
Pm = 0.0;
recortado = 0.0;

omega_m = k * vel_salida;
P_salida_solicitada = esf_solicitado * vel_salida;

if P_salida_solicitada >= 0.0
    T_solicitado = esf_solicitado / (eta * k);
else
    T_solicitado = eta * esf_solicitado / k;
end

T_limite = Tmax;
if abs(omega_m) > 1.0e-6
    if P_salida_solicitada >= 0.0
        T_limite = min(T_limite, Ppos / abs(omega_m));
    else
        T_limite = min(T_limite, Pneg / abs(omega_m));
    end
end

T_aplicado = min(T_limite, max(-T_limite, T_solicitado));

if P_salida_solicitada >= 0.0
    esf_aplicado = eta * k * T_aplicado;
else
    esf_aplicado = k * T_aplicado / eta;
end

Pm = T_aplicado * omega_m;
if abs(T_aplicado - T_solicitado) > (1.0e-6 * max(1.0, abs(T_solicitado)))
    recortado = 1.0;
end
end
