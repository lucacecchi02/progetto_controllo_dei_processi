function dx = ballbot_nonlinear8(x,u)
% Ballbot 2D - Dinamica non lineare (8 stati)
% Stato: x = [px; py; vx; vy; thx; thy; wx; wy]
% Ingressi: u = [tau_x; tau_y]

%% --- PARAMETRI FISICI ---
m      = 3.0;
g      = 9.81;
l      = 0.25;
Rs     = 0.1;
Jx     = 0.02;
Jy     = 0.02;
Jxy    = 0.002;

dx_fric     = 0.05;
dy_fric     = 0.05;
dxy_fric    = 0.01;
c_v   = 0.2;

%% --- ESTRAZIONE STATI E INPUT ---
px   = x(1);
py   = x(2);
vx   = x(3);
vy   = x(4);
thx  = x(5);
thy  = x(6);
wx   = x(7);
wy   = x(8);

theta = [thx; thy];
omega = [wx; wy];
v     = [vx; vy];

tau = [u(1); u(2)];

%% --- MATRICI ACCOPPIATE ---
J = [Jx Jxy; Jxy Jy];
D = [dx_fric dxy_fric; dxy_fric dy_fric];

%% --- DINAMICA ROTAZIONALE ---
tau_g = m*g*l .* [sin(thx); sin(thy)];
omega_dot = J \ (tau_g - D*omega + tau);

theta_dot = omega;

%% --- DINAMICA TRASLAZIONALE ---
k_roll_x = m*g*l / (m*Rs + Jx/Rs);
k_roll_y = m*g*l / (m*Rs + Jy/Rs);
Kroll = [k_roll_x 0; 0 k_roll_y];

v_dot = Kroll * theta - c_v * v;

%% --- CINEMATICA POSIZIONE ---
px_dot = vx;
py_dot = vy;

%% --- USCITA DERIVATE DI STATO ---
dx = [px_dot;
      py_dot;
      v_dot(1);
      v_dot(2);
      theta_dot(1);
      theta_dot(2);
      omega_dot(1);
      omega_dot(2)];
end
