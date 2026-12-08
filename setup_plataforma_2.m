% =========================================================================
% CONFIGURACION STEWART 6-RUS - ANCLAJES Y CAJAS DE SERVOMOTORES
% =========================================================================
clear; clc;

% --- 1. BASE INFERIOR (Lado mayor 128.558 mm, Apotema 76.604 mm) ---
L_b = 0.128558;  % Ancho lado mayor [m] (128.558 mm)
y_b = 0.076604;  % Distancia del centro al borde mayor [m] (76.604 mm)
x_b = L_b / 2;   % 0.064279 m

V1_b = [ x_b,  y_b];
V2_b = [-x_b,  y_b];

theta_120 = 2*pi/3;
R120 = [cos(theta_120), -sin(theta_120); sin(theta_120), cos(theta_120)];

V3_b = (R120 * V1_b')';
V4_b = (R120 * V2_b')';
V5_b = (R120 * V3_b')';

V6_b = (R120 * V4_b')';

B_xy = [ V1_b; V2_b; V3_b; V4_b; V5_b; V6_b ];

% --- 2. DIMENSIONES Y GEOMETRÍA DE LAS CAJAS DE LOS SERVOMOTORES ---
W_servo = 0.0565; % Ancho paralelo a la arista [m] (56.5 mm)
H_servo = 0.0300; % Altura perpendicular a la base [m] (30 mm)
D_servo = 0.0350; % Profundidad hacia el interior [m] (35 mm)

W_box = W_servo; H_box = H_servo; D_box = D_servo;

d_box_edge = 0.006;                    % Borde a 6 mm del vértice hacia el brazo
d_box_center = d_box_edge + W_servo/2; % Centro a lo largo de la arista (34.25 mm)
d_arm_from_box = 0.018;                % Posición del eje del brazo
z_arm = 0.018;                         % Altura del eje del brazo [m]

d_anchor_b = d_box_edge + d_arm_from_box; % 24 mm desde el vértice

B = zeros(6,3);
S_box = zeros(6,3);

pairs_b = [1 2; 3 4; 5 6];
v_b = B_xy;

for p = 1:3
    i = pairs_b(p,1); j = pairs_b(p,2);
    vi = v_b(i,:); vj = v_b(j,:);
    edir = (vj - vi) / norm(vj - vi);

    % Vector normal unitario hacia el interior de la placa base
    nin = [-edir(2), edir(1)];
    mid = (vi + vj)/2;
    if dot(nin, -mid) < 0
        nin = -nin;
    end

    % Posición del eje del brazo (B_i)
    B(i,1:2) = vi + d_anchor_b * edir;
    B(j,1:2) = vj - d_anchor_b * edir;
    B(i,3)   = z_arm;
    B(j,3)   = z_arm;

    % Posición del centro geométrico de la caja (S_box)
    % edir: desplaza 6 mm + W_servo/2 a lo largo de la arista
    % nin: desplaza D_servo/2 hacia adentro para quedar pegada al borde
    pos_box_i = vi + d_box_center * edir + (D_servo / 2) * nin;
    pos_box_j = vj - d_box_center * edir + (D_servo / 2) * nin;

    % Coordenada Z para asentar el bloque SOBRE la cara superior
    z_box_center = H_servo / 2; % 15 mm de altura del centro

    S_box(i,:) = [pos_box_i, z_box_center];
    S_box(j,:) = [pos_box_j, z_box_center];
end

box_pos = S_box;
beta = [pi, 0, 5*pi/3, 2*pi/3, pi/3, 4*pi/3];
box_rot_z = rad2deg(beta);

% --- 3. PLATAFORMA SUPERIOR (Conexiones en las ARISTAS CORTAS) ---
R_p = 0.075;     % Radio del centro al vertice [m] (75 mm)
L_p = 0.096418;  % Ancho de lado mayor [m] (96.418 mm)
x_p = L_p / 2;               % 0.048209 m
y_p = sqrt(R_p^2 - x_p^2);   % ~0.057453 m (57.453 mm)

V1_p = [ x_p,  y_p];
V2_p = [-x_p,  y_p];

V3_p = (R120 * V1_p')';
V4_p = (R120 * V2_p')';
V5_p = (R120 * V3_p')';
V6_p = (R120 * V4_p')';

P_xy = [ V1_p; V2_p; V3_p; V4_p; V5_p; V6_p ];

pairs_p = [6 1; 2 3; 4 5];
d_anchor_p = 0.008; % 8 mm desde el vertice a lo largo de la arista corta
P = zeros(6,3);
v_p = P_xy;

for p = 1:3
    i = pairs_p(p,1); j = pairs_p(p,2);
    vi = v_p(i,:); vj = v_p(j,:);
    edir = (vj - vi) / norm(vj - vi);
    P(i,1:2) = vi + d_anchor_p * edir;
    P(j,1:2) = vj - d_anchor_p * edir;
end

% --- 4. DIMENSIONES DE SERVOMOTORES Y BIELAS ---
a = 0.020;       % Longitud brazo del servo [m] (20 mm)
b = 0.130;       % Longitud de la biela [m] (150 mm)
r_brazo = 0.003; % Radio visual brazo [m]
r_biela = 0.001; % Radio visual biela [m]

% --- 5. ORIENTACION DE LOS MOTORES (Los brazos se miran en reposo) ---
beta = [pi, 0, 5*pi/3, 2*pi/3, pi/3, 4*pi/3];

% --- 6. CALCULO DE LA ALTURA NEUTRA z0 EXACTA PARA theta_1..6 = 0 deg ---
z0_vals = zeros(6,1);
for i = 1:6
    H_x = B(i,1) + a * cos(beta(i));
    H_y = B(i,2) + a * sin(beta(i));
    dx_H = P(i,1) - H_x;
    dy_H = P(i,2) - H_y;
    z0_vals(i) = B(i,3) + sqrt(b^2 - dx_H^2 - dy_H^2);
end
z0 = mean(z0_vals); 

fprintf('Parametros cargados exitosamente:\n');
fprintf(' -> Anclas B (ejes de brazos) desplazadas a %.1f mm del vertice y a %.1f mm de altura\n', d_anchor_b*1000, z_arm*1000);
fprintf(' -> Cajas de servos: Ancho=%.1f mm, Altura=%.1f mm, Profundidad=%.1f mm (borde a %.1f mm del vertice)\n', W_servo*1000, H_servo*1000, D_servo*1000, d_box_edge*1000);
fprintf(' -> Altura neutra z0 para reposo en 0.00 deg = %.2f mm\n', z0*1000);

% % --- GEOMETRÍA EN L PARA EL BRAZO DEL SERVO ---
% L_offset = 0.003; % Tramo corto hacia el eje [m] (3 mm)
% a = 0.020;        % Longitud del brazo principal [m] (20 mm)
% w_arm = 0.006;    % Ancho del brazo [m] (6 mm)
% 
% % Puntos del perfil 2D de la "L" en el plano XY
% perfil_arm_L = [
%      0,          0;
%      0,          L_offset;
%      a,          L_offset;
%      a,          L_offset + w_arm;
%     -w_arm,      L_offset + w_arm;
%     -w_arm,      0
% ];