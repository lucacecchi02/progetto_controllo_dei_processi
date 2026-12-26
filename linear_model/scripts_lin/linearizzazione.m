%% ================================================
% Linearizzazione Ballbot 2D (8 stati)
% x = [px py vx vy thx thy wx wy]
% ================================================
clear; clc;

disp('Linearizzazione Ballbot 2D');

%% Stati (8)
syms px py vx vy thx thy wx wy real
syms u1 u2 real

% Parametri fisici
syms m g l Rs Jx Jy Jxy dx dy dxy c_v real

x = [px; py; vx; vy; thx; thy; wx; wy];
u = [u1; u2];

%% Matrici fisiche
J = [Jx Jxy; Jxy Jy];
D = [dx dxy; dxy dy];

theta = [thx; thy];
w     = [wx; wy];
v     = [vx; vy];

%% === Dinamica ===
tau_g = m*g*l * [sin(thx); sin(thy)];
tau_m = [u1; u2];

% Dinamica rotazionale accoppiata
w_dot = J \ (tau_g - D*w + tau_m);

% Cinematica
th_dot = w;

% Rotolamento accoppiato
k_roll_x = m*g*l / (m*Rs + Jx/Rs);
k_roll_y = m*g*l / (m*Rs + Jy/Rs);
Kroll = [k_roll_x 0;
         0       k_roll_y];

v_dot = Kroll * theta - c_v*v;
p_dot = v;

%% Stato completo
f = [p_dot;
     v_dot;
     th_dot;
     w_dot];

%% === Linearizzazione simbolica ===
A_sym = jacobian(f,x);
B_sym = jacobian(f,u);

vars_eq = [px py vx vy thx thy wx wy u1 u2];
vals_eq = zeros(size(vars_eq));

A8_sym = subs(A_sym, vars_eq, vals_eq);
B8_sym = subs(B_sym, vars_eq, vals_eq);

disp('--- A_sym ---'); disp(A_sym);
disp('--- B_sym ---'); disp(B_sym);

%% === Parametri numerici ===
m_val = 3.0;
g_val = 9.81;
l_val = 0.25;
Rs_val = 0.1;
Jx_val = 0.02;
Jy_val = 0.02;
Jxy_val = 0.002;
dx_val = 0.05;
dy_val = 0.05;
dxy_val = 0.01;
c_v_val = 0.2;

subs_list = [m g l Rs Jx Jy Jxy dx dy dxy c_v];
subs_vals = [m_val g_val l_val Rs_val Jx_val Jy_val Jxy_val ...
             dx_val dy_val dxy_val c_v_val];

A_num = double(subs(A8_sym, subs_list, subs_vals));
B_num = double(subs(B8_sym, subs_list, subs_vals));

disp('--- A_num ---'); disp(A_num);
disp('--- B_num ---'); disp(B_num);


%% === Salvataggio ===
save('linear_ballbot8_num.mat','A_num','B_num');
disp('💾 Salvato: linear_ballbot8_num.mat');
