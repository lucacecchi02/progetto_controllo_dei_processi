%% ====================================
%% Raggiungibilità & Osservabilità - Ballbot 2D (8 stati)
%% ====================================
clear; clc;
disp('⚙️ Analisi raggiungibilità & osservabilità - Ballbot 8 stati');
% Ottiene il percorso della cartella dove si trova il file corrente
current_file_path = fileparts(mfilename('fullpath'));

% Si sposta di due livelli sopra in modo assoluto
root = fullfile(current_file_path, '..', '..');

% Aggiunge al path
addpath(genpath(root));
%% Caricamento matrici linearizzate
load('linear_ballbot8_num.mat','A_num','B_num');

A = A_num;
B = B_num;
n = size(A,1);

%% Matrice di uscita 
C = [1 0 0 0 0 0 0 0
     0 1 0 0 0 0 0 0];

D = zeros(size(C,1), size(B,2));

disp('Dimensioni matrici:');
disp(size(A)); disp(size(B)); disp(size(C));

sys = ss(A,B,C,D);

%% ====== Controllabilità ======
R = ctrb(sys);
rank_R = rank(R);
disp(['Rank(R) = ', num2str(rank_R), '/', num2str(n)]);
if rank_R == n
    disp('Sistema completamente controllabile ✔️');
else
    disp('Sistema NON completamente controllabile ❌');
end

%% ====== Osservabilità ======
O = obsv(sys);
rank_O = rank(O);
disp(['Rank(O) = ', num2str(rank_O), '/', num2str(n)]);
if rank_O == n
    disp('Sistema completamente osservabile ✔️');
else
    disp('Sistema NON completamente osservabile ❌');
end
disp('--- R ---'); disp(R);
disp('--- O ---'); disp(O);
%% ====== Salvataggio ======

destinazione = fullfile(root, 'linear_model', 'data_lin');

% 1. Controlla se la cartella esiste, se no la crea (fondamentale!)
if ~exist(destinazione, 'dir')
    mkdir(destinazione);
end

% 2. Definisci il nome del file
file_mat = fullfile(destinazione, 'reach_obsv_ballbot8.mat');

% 3. Salva
save(file_mat, 'C','D','R','O','rank_R','rank_O');

disp('📦 Risultati salvati in reach_obsv_ballbot8.mat');
