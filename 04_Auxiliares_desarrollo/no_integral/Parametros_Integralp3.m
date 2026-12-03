% =============================================================
% RESTAURAR PARAMETROS FISICOS Y DEL CONTROLADOR
% Agregar al codigo del Model Workspace.
% Conservar las posturas y tiempos del ciclo de 84 s.
%
% Parametros de accionamientos: estimaciones provisionales.
% =============================================================

%% Gravedad y coordenadas

g = 9.8;
gravedad_world = [0.0; 0.0; -g];

q2_fija = 0.9666;
idx_activos = [1; 3; 4];

% Orden interno: [r1; fija; r2; d1].
D = diag([50000.0, 0.0, 40000.0, 30000.0]);


%% Ganancias del controlador

Kp = diag([2.66, 5.00, 4.00, 8.50]);
Ki = diag([1.77, 5.00, 4.00, 7.00]);
Kd = diag([10.0, 10.0, 10.0, 65.0]);

% Limites del integral.
% La componente fija se anula en la dinamica virtual.
e0_max = [0.5; 0.5; 0.5; 10.0];


%% Limites articulares

% Orden ROS: [r1; d1; r2].
q_min_ros = [-2.443461; -4.9; -0.349066];
q_max_ros = [ 2.443461;  0.9;  0.872665];

dq_max_ros = [2.0; 2.0; 2.0];

% Limites generales anteriores.
% No sustituyen los limites de los accionamientos.
tau_ros_max_actual = [4.5e7; 1.5e7; 8.0e7];
tau_ros_min_actual = -tau_ros_max_actual;


%% Referencias de telemetria

% Orden de accionamientos: [giro; izaje; crowd].
% Extremos observados; no capacidades nominales certificadas.
Pelec_pos_ref = [1290.0e3; 2347.5e3; 650.0e3];
Pelec_neg_ref = [1290.0e3; 2080.6e3; 109.7e3];

n_abs_ref = [1509.8; 2062.6; 1690.6];
omega_abs_ref = n_abs_ref * (2*pi/60);

factor_par = [1.202; 1.394; 1.976];


%% Motores equivalentes

% Un motor equivalente por accionamiento.
Pm_nom = [1100.0e3; 1800.0e3; 400.0e3];

n_base = [1500.0; 1500.0; 1500.0];
omega_base = n_base * (2*pi/60);

Tm_nom = Pm_nom ./ omega_base;
Tm_max = factor_par .* Tm_nom;
Tm_min = -Tm_max;


%% Transmisiones y rendimientos

N_red = [560.0; 85.0; 125.0];

eta_tr = [0.94; 0.94; 0.94];
eta_ed = [0.93; 0.93; 0.93];

R_tambor = 0.924;
k_reeving = 4.0;
R_crowd = 0.65;


%% Limites provisionales de potencia mecanica

% Motorizacion: Pm = eta_ed * Pelec.
Pm_pos_max = eta_ed .* Pelec_pos_ref;

% Generacion: abs(Pelec) = eta_ed * abs(Pm).
Pm_neg_max = Pelec_neg_ref ./ eta_ed;


%% Cotas orientativas de esfuerzo en motorizacion

Q_giro_max = eta_tr(1) * N_red(1) * Tm_max(1);

FH_max = k_reeving * eta_tr(2) * N_red(2) ...
       * Tm_max(2) / R_tambor;

T_linea_max = FH_max / k_reeving;

FC_max = eta_tr(3) * N_red(3) * Tm_max(3) / R_crowd;


%% Terreno y carga util

ACTIVAR_PERTURBACION = true;

M_MAX = 70000.0;
T_DUMP = 2.0;

F_CROWD_MAX = 1.23e6;
F_CORTE_MAX = 2.11e6;
L_CORTE_EF = 8.5; % Brazo de palanca efectivo del cable de izaje sobre el shipper shaft [m]

TAU_CORTE_MAX = F_CORTE_MAX * L_CORTE_EF;

V_SUAVE_CROWD = 0.05;
V_SUAVE_IZAJE = 0.02;

R2_INICIO_CORTE = -0.10;
R2_FIN_CORTE = 0.35;


%% Geometria para el peso de la carga

p_d1_soporte = [-8.202175; 1.742524; -6.803165];

eje_d1 = [0.699442; -1.7e-05; 0.71469];
eje_d1 = eje_d1 / norm(eje_d1);

p_balde_mango = [8.997739; -1.873572; 7.205865];

p_carga_balde = [ ...
    -10.115374841580717;
      0.13133900134113752;
     -9.422708511959105];


%% Geometria equivalente del cable

p_polea_cabina = [-17.565; 0.030; 16.513];
p_pivote_cabina = [-10.150; 0.032; 8.170];

p_offset_cable = [0.796; -0.131; 0.403];
p_bail_cable = [-8.500; 0.000; -6.500];

eje_cable_d1 = [0.6994; 0.000; 0.7147];
eje_cable_d1 = eje_cable_d1 / norm(eje_cable_d1);


%% Conversiones

J_a_kWh = 1.0 / 3.6e6;
W_a_kW = 1.0 / 1000.0;


%% Comprobaciones basicas

assert(all(N_red > 0));
assert(R_tambor > 0 && R_crowd > 0 && k_reeving > 0);

assert(all(eta_tr > 0 & eta_tr <= 1));
assert(all(eta_ed > 0 & eta_ed <= 1));

assert(all(Tm_max > 0));
assert(all(Pm_pos_max > 0));
assert(all(Pm_neg_max > 0));

assert(M_MAX >= 0 && T_DUMP > 0);
assert(R2_FIN_CORTE > R2_INICIO_CORTE);
assert(V_SUAVE_CROWD > 0 && V_SUAVE_IZAJE > 0);
%% MUESTREO
Ts_control = 0.01;
Ts_terreno = 0.01;
Ts_ROS     = 0.01;

%% POSTURAS DEL GENERADOR (Carguío en doble lado / Double Backing)
% Orden: [r1; r2; d1]. Unidades: [rad; rad; m].
q2_fija = 0.9666;

P_cero       = [ 0.000000;  0.00;  0.00];
P_inicio     = [ 0.000000; -0.10; -2.50];
P_excava     = [ 0.000000;  0.35; -0.50];
P_salida     = [ 0.000000;  0.35; -1.00];
P_camion_izq = [ 1.570796;  0.45; -0.80]; % Camión Izquierdo (+90 deg = +pi/2 rad)
P_camion_der = [-1.570796;  0.45; -0.80]; % Camión Derecho (-90 deg = -pi/2 rad)
P_camion     = P_camion_izq;              % Postura inicial de compatibilidad

%% PREPARACION Y APROXIMACION
T_HOMING_TRAJ   = 10.0;
T_ASENTAMIENTO = 2.0;
T_TRANSICION   = 10.0;

%% CICLO OPERACIONAL
T_EXCAVACION    = 35.0;
T_SALIDA        = 4.0;
T_GIRO_CAMION   = 16.0;
T_ESPERA_CAMION = 8.0;
T_RETORNO       = 16.0;
T_ESPERA_INICIO = 5.0;

t_fases_ciclo = [0.0; cumsum([ ...
    T_EXCAVACION;
    T_SALIDA;
    T_GIRO_CAMION;
    T_ESPERA_CAMION;
    T_RETORNO;
    T_ESPERA_INICIO])];

T_CICLO = t_fases_ciclo(end);  % 84 segundos

%% TOLERANCIAS
% Orden: [r1; r2; d1].
tol_pos_homing = [0.08; 0.08; 0.20];
tol_vel_homing = [0.02; 0.02; 0.05];

%% SIMULACION
T_inicio_sim = 0.0;
T_fin_sim    = 210.0;

assert(abs(T_CICLO - 84.0) < 1e-9);
%% CORRECCION DE ARRANQUE: valores de planificacion, NO datos de placa
T_FRENADO_REF = 0.5; % frenado de referencia; no garantiza frenado fisico
T_TIMEOUT_ESTADO = 0.5; % segundos del Clock local con pacing 1
V_REF_MAX = [0.20;0.12;0.50]; % [rad/s;rad/s;m/s], solo referencia reposo-reposo
A_REF_MAX = [0.20;0.12;0.50]; % [rad/s^2;rad/s^2;m/s^2], solo referencia
T_fin_sim = 300.0; % permite observar mas de un ciclo; depende del asentamiento
