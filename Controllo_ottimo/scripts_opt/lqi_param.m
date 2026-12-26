%% LQI = LQR + integratore esterno su posizione
clc; clear;
% Ottiene il percorso della cartella dove si trova il file corrente
current_file_path = fileparts(mfilename('fullpath'));

% Si sposta di due livelli sopra in modo assoluto
% (senza dipendere da dove ti trovi in quel momento)
root = fullfile(current_file_path, '..', '..');

% Aggiunge al path
addpath(genpath(root));
load('linear_ballbot8_num.mat','A_num','B_num');
A = A_num; B = B_num;

Q = diag([ 500,  500,  ...   % POSIZIONE: Alta per dare un po' più di spinta
            1500, 1500, ...   % VELOCITÀ: Molto alzata per tenere il limite sui 2.5 m/s
            150,  150,  ...   % ANGOLO (theta): Basso per permettere di inclinarsi pur restando nei limiti
            100,  100  ]);  % OMEGA: Basso per permettere movimenti più fluidi pur restando nei limiti

R = 0.04 * eye(2);           % R abbassata (da 0.08): i motori intervengono con più "carattere"

[K,~,~] = lqr(A,B,Q,R);  
C_p = [1 0 0 0 0 0 0 0;
       0 1 0 0 0 0 0 0];
Kx_lqi = K;
Ki      = 1.03* eye(2);  
A_cl_aug = [A - B*K,  -B*Ki;
            C_p,      zeros(2)];
lam = eig(A_cl_aug)

max_real = max(real(lam))

%% --- Salvataggio ---

destinazione = fullfile(root, 'Controllo_ottimo', 'data_opt');

% 1. Controlla se la cartella esiste, se no la crea (fondamentale!)
if ~exist(destinazione, 'dir')
    mkdir(destinazione);
end

% 2. Definisci il nome del file
file_mat = fullfile(destinazione, 'lqi_gain_ballbot.mat');

% 3. Salva
save(file_mat,'Kx_lqi','Ki');
