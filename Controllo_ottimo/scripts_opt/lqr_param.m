%% =====================================
%   LQR - Stabilizzazione Ballbot 2D
%   (8 stati: [px py vx vy thx thy wx wy])
% =====================================
clc; clear;
disp('⚙️  LQR per stabilizzazione Ballbot 2D (8 stati)');
% Ottiene il percorso della cartella dove si trova il file corrente
current_file_path = fileparts(mfilename('fullpath'));

% Si sposta di due livelli sopra in modo assoluto
root = fullfile(current_file_path, '..', '..');

% Aggiunge al path
addpath(genpath(root));
%% --- Caricamento modello 8x8 ---
load('linear_ballbot8_num.mat', 'A_num', 'B_num');   % A_num: 8x8, B_num: 8x2

A = A_num;
B = B_num;

n = size(A,1);
m = size(B,2);
fprintf('Sistema di ordine %d con %d ingressi.\n', n, m);

%% --- Definizione pesi LQR ---
% Stato: [px py vx vy thx thy wx wy]
%         1  2  3  4  5   6   7   8

% Idee:
% - penalizzo molto theta, omega (stabilità)
% - penalizzo v_x, v_y abbastanza (per fermare il robot)
% - penalizzo px, py meno (non voglio che il solo LQR faccia tracking "forte")

Q = diag([ 500,  500,  ...   % POSIZIONE: Alzata per dare un po' più di spinta
            1500, 1500, ...   % VELOCITÀ: Alzata 
            150,  150,  ...   % ANGOLO (theta): Abbassato per inclinarsi
            100,  100  ]);  % OMEGA: Abbassato per movimenti più fluidi

R = 0.04 * eye(2);           % R abbassata: i motori intervengono con più forza

%% --- Calcolo guadagno LQR continuo ---
[K, S, e_cl] = lqr(A, B, Q, R);

disp('Guadagno LQR continuo K = ');
disp(K);
disp('Autovalori chiusi (continuo):');
disp(e_cl);

A_cl = A - B*K;

%% --- Analisi stabilità (continuo) ---
if all(real(eig(A_cl)) < 0)
    disp('✅ Sistema stabilizzato con LQR (continuo).');
else
    warning('⚠️  Alcuni poli del sistema chiuso hanno parte reale ≥ 0!');
end

lam = eig(A_cl);
sigma = max(real(lam));
Tsettle = 4/abs(sigma);
fprintf('⏱️ Tempo di assestamento stimato (continuo) ≈ %.2f s\n', Tsettle);

%% --- Versione discreta per Simulink ---
Ts = 0.00468;  % stesso Ts usato per planner/MPC

SysC = ss(A,B,[],[]);
SysD = c2d(SysC, Ts, 'zoh');
Ad = SysD.A;
Bd = SysD.B;
% Stato: [px py vx vy thx thy wx wy]

Qd = diag([ 800,  800,  ...   % POSIZIONE: Alta per dimezzare il tempo
           120,  120,  ...   % VELOCITÀ: Leggermente abbassata  per non frenare troppo
           150,  150,  ...   % ANGOLO: Alzato per dare "rigidità" al corpo durante lo scatto
           40,   40   ]);  % OMEGA: Abbassata per non opporsi troppo al moto

Rd = 0.02 * eye(2);          % R abbassata: dà più "grinta" ai motori
[Kd, Sd, ed_cl] = dlqr(Ad, Bd, Qd, Rd);

disp('Autovalori chiusi (discreti):');
disp(ed_cl);

fprintf('✅ Guadagno discreto Kd calcolato per Ts = %.3f s\n', Ts);

%% --- Salvataggio ---

destinazione = fullfile(root, 'Controllo_ottimo', 'data_opt');

% 1. Controlla se la cartella esiste, se no la crea (fondamentale!)
if ~exist(destinazione, 'dir')
    mkdir(destinazione);
end

% 2. Definisci il nome del file
file_mat = fullfile(destinazione, 'lqr_gain_ballbot.mat');

% 3. Salva
save(file_mat, 'K', 'Kd', 'Q', 'R', 'Ts');

disp('💾 Guadagni LQR 8-stati salvati in "lqr_gain_ballbot.mat".');
