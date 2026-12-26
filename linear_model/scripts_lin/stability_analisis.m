clear; clc;

disp('===== ANALISI DI STABILITÀ E STABILIZZABILITÀ - BALLBOT 2D (8 STATI) =====');

%% ===============================
%% Caricamento matrici linearizzate
%% ===============================

% Ottiene il percorso della cartella dove si trova il file corrente
current_file_path = fileparts(mfilename('fullpath'));

% Si sposta di due livelli sopra in modo assoluto
root = fullfile(current_file_path, '..', '..');

% Aggiunge al path
addpath(genpath(root));

load('linear_ballbot8_num.mat','A_num','B_num');

A = double(A_num);
B = double(B_num);

n = size(A,1);
state_names = {'v_x','v_y','theta_x','theta_y','omega_x','omega_y','p_x','p_y'};

%% ===============================
%% AUTOVALORI
%% ===============================
disp(' ');
disp('--- AUTOVALORI DI A ---');
[V,D] = eig(A);
lambda = diag(D);
disp(lambda);

if any(real(lambda) > 0)
    disp('⚠️  Il sistema lineare è INSTABILE (almeno un autovalore con parte reale > 0).');
else
    disp('✅ Tutti gli autovalori hanno parte reale ≤ 0.');
end

%% ===============================
%% CONTROLLABILITÀ (RANK(CTRb))
%% ===============================
disp(' ');
disp('--- CONTROLLABILITÀ (CTRb) ---');

R = ctrb(A,B);
rank_R = rank(R,1e-8);
fprintf('rank(ctrb(A,B)) = %d/%d\n', rank_R, n);

if rank_R == n
    disp('✅ Il sistema è COMPLETAMENTE CONTROLLABILE e quindi STABILIZZABILE.');
    stabilizable=true
else
    disp('⚠️  Il sistema NON è completamente controllabile (ma può essere comunque stabilizzabile; vedi PBH).');
end

%% ===============================
%% MODI A λ = 0 (integratori / drift)
%% ===============================
disp(' ');
disp('--- VERIFICA AUTOVALORI NULLI ---');
tol_zero = 1e-6;
MA = sum(abs(lambda) < tol_zero);   % molteplicità algebrica di λ≈0
NS = null(A);                       % spazio nullo (molteplicità geometrica)
MG = size(NS,2);

fprintf('Molteplicità algebrica   (λ≈0): %d\n', MA);
fprintf('Molteplicità geometrica  (λ≈0): %d\n', MG);

if MA == 0
    disp('→ Nessun autovalore esattamente nullo.');
elseif MA == MG
    disp('→ λ=0 con blocchi di Jordan diagonali → integratori puri (niente drift polinomiale).');
else
    disp('⚠️  Blocchi di Jordan non diagonali a λ=0 → possibile divergenza polinomiale (t·e^{λt}).');
end

%% ===============================
%% ASSOCIAZIONE STATI ↔ AUTOVALORI
%% ===============================
disp(' ');
disp('--- STATI PIÙ COINVOLTI IN OGNI MODO ---');
[~, idx_sort] = sort(real(lambda), 'descend');  % prima i più "critici"

for i = 1:length(lambda)
    lam = lambda(idx_sort(i));
    v   = V(:, idx_sort(i));
    [~, top_idx] = maxk(abs(v), 3);  % 3 stati più significativi

    fprintf('λ = %+8.4f  →  ', lam);
    for k = 1:length(top_idx)
        s_id = top_idx(k);
        fprintf('%s (%.3f)  ', state_names{s_id}, v(s_id));
    end
    fprintf('\n');
end


%% ===============================
%% CONCLUSIONI
%% ===============================
disp(' ');
disp('===== CONCLUSIONI =====');

if rank_R == n
    disp('🔹 Controllabilità: COMPLETA (rank(ctrb) = n).');
else
    disp('🔹 Controllabilità: NON completa.');
end

if stabilizable
    disp('🔹 Stabilizzabilità: TUTTI i modi con Re(λ) ≥ 0 sono controllabili → il sistema è stabilizzabile.');
else
    disp('🔹 Stabilizzabilità: esiste almeno un modo instabile non controllabile → NON stabilizzabile.');
end

if MA > 0
    fprintf('🔹 Autovalori a 0: MA = %d, MG = %d → vedi commento sopra sulle dinamiche integrali.\n', MA, MG);
else
    disp('🔹 Nessun integratore (λ=0) nel modello linearizzato.');
end

%% ===============================
%% SALVATAGGIO DATI
%% ===============================
disp(' ');
disp('--- SALVATAGGIO DATI ---');

destinazione = fullfile(root, 'linear_model', 'data_lin');

% 1. Controlla se la cartella esiste, se no la crea (fondamentale!)
if ~exist(destinazione, 'dir')
    mkdir(destinazione);
end

% 2. Definisci il nome del file
file_mat = fullfile(destinazione, 'autovalori_ballbot.mat');

% 3. Salva
save(file_mat, 'lambda');

fprintf('✅ Autovalori e matrici salvati');
