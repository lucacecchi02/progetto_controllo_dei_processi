%% ==========================================
%  Verifica disaccoppiamento Ballbot 2D
%  (Kv = inv(CB), Kx = Kv*CA)
% ==========================================
clc; clear;
% Ottiene il percorso della cartella dove si trova il file corrente
current_file_path = fileparts(mfilename('fullpath'));

% Si sposta di due livelli sopra in modo assoluto
root = fullfile(current_file_path, '..', '..');

% Aggiunge al path
addpath(genpath(root));
%% --- Caricamento dati ---
load('linear_ballbot8_num.mat','A_num','B_num');
C_inner = [0 0 0 0 1 0 0 0;
           0 0 0 0 0 1 0 0];

D = zeros(2,2);
sys = ss(A_num, B_num, C_inner, D);
sys = minreal(sys, 1e-9);      

%% --- Matrici del decoupler ---

Kv_inner = inv(C_inner*A_num*B_num);
disp("kvinner=")
disp(Kv_inner);
Kx_inner = Kv_inner*C_inner*A_num^2;
disp("kxinner=")
disp(Kx_inner);

A_cl = A_num - B_num*Kx_inner;
B_cl = B_num*Kv_inner;
C_cl = C_inner;
D_cl = zeros(2,2);

sys_dec = ss(A_cl, B_cl, C_cl, D_cl);
sys_dec = minreal(sys_dec, 1e-9);

%% --- Verifica condizioni teoriche ---
disp(' ');
disp('--- ✅ Verifica condizioni ideali ---');
fprintf('||C_inner*A_cl^2||_F = %.3e (≈0 se disaccoppiamento perfetto)\n', norm(C_inner*A_cl^2,'fro'));
disp('C_inner*A_cl*B_cl = '); disp(C_inner*A_cl*B_cl);


%% --- Analisi per canale SISO ---
Gd = tf(sys_dec);
G11 = minreal(Gd(1,1), 1e-6);
G22 = minreal(Gd(2,2), 1e-6);
G12 = minreal(Gd(1,2), 1e-6);
G21 = minreal(Gd(2,1), 1e-6);

disp(' ');
disp('--- G_dec(s) — canali principali ---');
fprintf('\nCanale 1→1:\n'); zpk(G11)
fprintf('\nCanale 2→2:\n'); zpk(G22)

disp('Canale 1→2 (G12):');
zpk(G12)
disp('Canale 2→1 (G21):');
zpk(G21)


%% --- Analisi poli principali ---
fprintf('\nPoli G11:\n'); disp(pole(G11));
fprintf('Poli G22:\n'); disp(pole(G22));

%% --- Errore rispetto modello ideale I/s ---
s = tf('s');
Gideal = eye(2)/s^2;
w = logspace(-3, 2, 300);
err_norm = norm(freqresp(Gd,w) - freqresp(Gideal,w), 'fro') / norm(freqresp(Gideal,w),'fro');
fprintf('\nErrore medio rispetto a I/s^2 (norma relativa): %.3e\n', err_norm);

%% --- Conclusione ---
disp(' ');
disp('RISULTATI ATTESI:');
disp('- ||C_inner*A_cl^2|| ≈ 0  →  ÿ ≈ r  →  G_dec(s) ≈ I/s²');
disp('- C_inner*A_cl*B_cl ≈ I  → guadagno unitario disaccoppiato.');
disp('- G12 e G21 trascurabili → disaccoppiamento efficace.');

