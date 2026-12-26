%% ================================================
%  MPC Controller setup for Ballbot
%  Stato: x = [px py vx vy thx thy wx wy]'
% ================================================
clear; clc; format compact;

%% --- Load model and LQR gain

% Ottiene il percorso della cartella dove si trova il file corrente
current_file_path = fileparts(mfilename('fullpath'));

% Si sposta di due livelli sopra in modo assoluto
root = fullfile(current_file_path, '..', '..');

% Aggiunge al path
addpath(genpath(root));

load('linear_ballbot8_num.mat','A_num','B_num');
load('lqr_gain_ballbot.mat','Kd');
disp('📌 Modello e Kd caricati.');

%% --- Discretization
Ts = 0.00468;
SysC = ss(A_num,B_num,[],[]);
SysD = c2d(SysC, Ts);
Ad = SysD.A;
Bd = SysD.B;
Cd = eye(8);
Dd = zeros(8,2);

%% ======================
% 1️⃣ MPC UNSTABLE
%% ======================

plant = ss(Ad, Bd, Cd, Dd, Ts);
plant.InputName  = {'u_x','u_y'};
plant.OutputName = {'px','py','vx','vy','thx','thy','wx','wy'};
plant.StateName  = plant.OutputName;

mpcobj_ballbot = mpc(plant, Ts);

% Orizzonte più corto per evitare l'errore numerico (Hessiana)
mpcobj_ballbot.PredictionHorizon = 60; 
mpcobj_ballbot.ControlHorizon    = 5;

% [px py vx vy thx thy wx wy]
mpcobj_ballbot.Weights.OutputVariables = [50 50 5 5 10 10 1 1];
mpcobj_ballbot.Weights.ManipulatedVariables = [0.1 0.1];
mpcobj_ballbot.Weights.ManipulatedVariablesRate = [10 10];
% limiti: la coppia non può variare più di 0.5 Nm ogni passo (Ts)
mpcobj_ballbot.MV(1).RateMin = -0.5;
mpcobj_ballbot.MV(1).RateMax = 0.5;
mpcobj_ballbot.MV(2).RateMin = -0.5;
mpcobj_ballbot.MV(2).RateMax = 0.5;
% Limiti ingressi
mpcobj_ballbot.MV(1).Min = -5;  mpcobj_ballbot.MV(1).Max = 5;
mpcobj_ballbot.MV(2).Min = -5;  mpcobj_ballbot.MV(2).Max = 5;

% rendi la violazione molto costosa
for i = 3:8
    mpcobj_ballbot.OV(i).MinECR = 0.001; % Quasi Hard
    mpcobj_ballbot.OV(i).MaxECR = 0.001;
end

% Limiti stati/uscite
mpcobj_ballbot.OV(1).Min = -7; mpcobj_ballbot.OV(1).Max = 7;    % px
mpcobj_ballbot.OV(2).Min = -5; mpcobj_ballbot.OV(2).Max = 5;    % py
mpcobj_ballbot.OV(3).Min = -2; mpcobj_ballbot.OV(3).Max = 2;    % vx
mpcobj_ballbot.OV(4).Min = -2; mpcobj_ballbot.OV(4).Max = 2;    % vy
mpcobj_ballbot.OV(5).Min = -0.45; mpcobj_ballbot.OV(5).Max = 0.45; % thx
mpcobj_ballbot.OV(6).Min = -0.45; mpcobj_ballbot.OV(6).Max = 0.45; % thy
mpcobj_ballbot.OV(7).Min = -4; mpcobj_ballbot.OV(7).Max = 4;    % wx
mpcobj_ballbot.OV(8).Min = -4; mpcobj_ballbot.OV(8).Max = 4;    % wy

mpcobj_ballbot.Model.Nominal.X = zeros(8,1);
mpcobj_ballbot.Model.Nominal.U = [0;0];
mpcobj_ballbot.Model.Noise = ss(zeros(8));

destinazione = fullfile(root, 'MPC', 'MPC_data');

% 1. Controlla se la cartella esiste, se no la crea (fondamentale!)
if ~exist(destinazione, 'dir')
    mkdir(destinazione);
end

% 2. Definisci il nome del file
file_mat = fullfile(destinazione, 'mpcobj_ballbot.mat');

% 3. Salva
save(file_mat, 'mpcobj_ballbot','Ad','Bd','Cd','Dd','Ts');


disp('Salvato in mpcobj_ballbot.mat');

