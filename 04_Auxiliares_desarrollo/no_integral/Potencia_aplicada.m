function [P4, P_bus, Econs_kWh, Ereg_kWh, R_por_eje, R_total, ciclo_medido, ciclo_terminado] = ...
    Potencia_aplicada(P_motor, eta_ed, t, numero_ciclo, fase)
%#codegen
%
% Entrada:
% P_motor: potencia mecanica en los ejes motores [W].
%          Vector 3x1: [giro; izaje; crowd].
% t: tiempo de simulacion/modelo [s].
% numero_ciclo: contador de ciclos de operacion (0 en homing, 1 en ciclo 1, 2 al terminar).
% fase: etiqueta de fase de la pala (0: homing, 1: aprox/espera, 2: corte, 3: salida, 4: giro, 5: descarga, 6: retorno).
%
% Parametro:
% eta_ed: rendimiento motor + variador, vector 3x1.
%         Orden: [giro; izaje; crowd].
%         Debe cumplir 0 < eta_ed <= 1.
%
% Salidas:
% P4: potencia electrica estimada de los accionamientos [W].
%     Vector 4x1: [giro; 0; izaje; crowd].
%
% P_bus: suma algebraica de las potencias electricas [W].
%        No incluye auxiliares, perdidas del AFE ni almacenamiento.
%
% Econs_kWh: energia consumida en kWh.
% Ereg_kWh: energia regenerada en kWh.
% R_por_eje: relacion de regeneracion porcentual por accionamiento [%].
% R_total: relacion de regeneracion porcentual total [%].
% ciclo_medido: numero del ciclo medido (0 hasta completar el primer ciclo).
% ciclo_terminado: bandera booleana (0 mientras opera, 1 al terminar el ciclo de excavacion).
%
% Signos:
% Positivo: consumo electrico.
% Negativo: energia devuelta por el accionamiento al bus.
%
% Modelo de rendimiento constante.

persistent anterior_t anterior_n anterior_P acumulado_pos acumulado_neg
persistent ultimo_pos ultimo_neg ultimo_ciclo en_operacion
if isempty(anterior_t)
    anterior_t = t;
    anterior_n = 0.0;
    anterior_P = zeros(4,1);
    acumulado_pos = zeros(4,1);
    acumulado_neg = zeros(4,1);
    ultimo_pos = zeros(4,1);
    ultimo_neg = zeros(4,1);
    ultimo_ciclo = 0.0;
    en_operacion = false;
end

if t < anterior_t || numero_ciclo < anterior_n
    anterior_n = 0.0;
    acumulado_pos(:) = 0.0;
    acumulado_neg(:) = 0.0;
    ultimo_pos(:) = 0.0;
    ultimo_neg(:) = 0.0;
    ultimo_ciclo = 0.0;
    anterior_t = t;
    en_operacion = false;
end

% DETECCION DE INICIO DE OPERACION USANDO LAS ETIQUETAS DE FASE Y CICLO:
% Excluye completamente la etapa inicial de homing (fase 0 y aproximacion previa).
% El balance de potencias recien comienza a computarse cuando inicia la operacion
% de excavacion (fase 2 = corte con numero_ciclo >= 1).
if numero_ciclo >= 1.0 && fase >= 2.0
    en_operacion = true;
end

% Si el doble ciclo ya termino (numero_ciclo >= 3 o ultimo_ciclo >= 2), detener la acumulacion
if numero_ciclo >= 3.0 || ultimo_ciclo >= 2.0
    en_operacion = false;
end

% Computo de potencias electricas: NULAS durante homing, ACTIVAS en operacion
P_elec = zeros(3,1);
if en_operacion
    for k = 1:3
        if P_motor(k) >= 0.0
            % Motorizacion: entrada electrica mayor que salida mecanica.
            P_elec(k) = P_motor(k) / eta_ed(k);
        else
            % Generacion: retorno electrico menor en magnitud
            % que la potencia mecanica absorbida.
            P_elec(k) = eta_ed(k) * P_motor(k);
        end
    end
end

% Conservar la interfaz 4D del circuito de energia existente.
P4 = [P_elec(1); 0.0; P_elec(2); P_elec(3)];

% Balance electrico simplificado en el bus comun.
P_bus = P_elec(1) + P_elec(2) + P_elec(3);

% Medicion del ciclo de excavacion. Excluye homing y aproximacion.
% Integral rectangular izquierda con dt medido, bloque discreto a Ts_control.
dt = max(0.0, t - anterior_t);
if en_operacion && anterior_n >= 1.0
    acumulado_pos = acumulado_pos + max(anterior_P, 0.0) * dt;
    acumulado_neg = acumulado_neg + max(-anterior_P, 0.0) * dt;
end

% Deteccion de doble ciclo terminado:
% Ocurre al finalizar la fase 6 del segundo ciclo y volver a inicio (numero_ciclo pasa a 3).
ciclo_terminado = 0.0;
if numero_ciclo ~= anterior_n
    if anterior_n >= 2.0 && numero_ciclo >= 3.0
        ultimo_pos = acumulado_pos;
        ultimo_neg = acumulado_neg;
        ultimo_ciclo = anterior_n;
        ciclo_terminado = 1.0;
        acumulado_pos(:) = 0.0;
        acumulado_neg(:) = 0.0;
    end
end

if ultimo_ciclo >= 2.0 || numero_ciclo >= 3.0
    ciclo_terminado = 1.0;
end

anterior_t = t;
anterior_n = numero_ciclo;
anterior_P = P4;

% Calculo de energias en kWh:
% Durante el ciclo activo muestra el acumulado en curso de la excavacion;
% al finalizar retiene el ultimo valor completo del ciclo.
if ultimo_ciclo > 0.0
    Econs_kWh = ultimo_pos / 3.6e6;
    Ereg_kWh = ultimo_neg / 3.6e6;
    pos_eval = ultimo_pos;
    neg_eval = ultimo_neg;
else
    Econs_kWh = acumulado_pos / 3.6e6;
    Ereg_kWh = acumulado_neg / 3.6e6;
    pos_eval = acumulado_pos;
    neg_eval = acumulado_neg;
end

R_por_eje = zeros(4,1);
for i = 1:4
    if pos_eval(i) > 1.0e-6
        R_por_eje(i) = 100.0 * neg_eval(i) / pos_eval(i);
    end
end

R_total = 0.0;
if sum(pos_eval) > 1.0e-6
    R_total = 100.0 * sum(neg_eval) / sum(pos_eval);
end

ciclo_medido = ultimo_ciclo;
end
