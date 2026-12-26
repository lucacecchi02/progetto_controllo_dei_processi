function setup_workspace()
%% ==============================
% SETUP WORKSPACE per Simulink
% Prepara tutte le variabili necessarie al modello
%% ==============================

clc;
disp('🔧 Inizializzazione workspace per Simulink...');
% 1. Configurazione Percorsi (Path)
% 'pwd' restituisce la cartella in cui ti trovi quando lanci il comando.
% Assicurati di essere nella cartella principale del progetto!
rootFolder = pwd; 
addpath(genpath(rootFolder)); 
fprintf('📂 Percorsi aggiunti: %s\n', rootFolder);

%% --- Carica matrici linearizzate ---
load('linear_ballbot8_num.mat','A_num','B_num');

load('reach_obsv_ballbot8.mat','C','D','R','O','rank_R','rank_O');

%% --- Disaccoppiamento ---
C_inner = [0 0 0 0 1 0 0 0;
           0 0 0 0 0 1 0 0];

CAB = C_inner*A_num* B_num;
rankCAB = rank(CAB);
disp('Rank(CAB) = '), disp(rankCAB)
disp(CAB)

sys = ss(A_num, B_num, C, D);

z = tzero(sys);       % calcola gli zeri invarianti
disp('Zeri invarianti del sistema (invariant zeros):');
disp(z);


Kv_inner = inv(C_inner*A_num*B_num);
disp("kvinner=")
disp(Kv_inner);
Kx_inner = Kv_inner*C_inner*A_num^2;
disp("kxinner=")
disp(Kx_inner);

load('lqr_gain_ballbot.mat', 'K','Kd')
load('lqi_gain_ballbot.mat', 'Kx_lqi','Ki')
load('optimal_param.mat', 'Ad','Bd','Cd','Dd','UxSim','Ts','x0','XtheoSim','t_sim','T_plan');
load('mpcobj_ballbot.mat', ...
     'mpcobj_ballbot');
%% --- Esporta nel base workspace ---
vars = {'A_num','B_num','C','D','R','O','rank_R','rank_O','C_inner','Kv_inner','Kx_inner', 'C', 'K','Kx_lqi','Ki', 'Kd', 'Ad', 'Bd', 'Cd', 'Dd','UxSim', 'Ts', 'x0', 'mpcobj_ballbot'}
for i = 1:length(vars)
    assignin('base', vars{i}, eval(vars{i}));
end

disp('✅ Workspace pronto per Simulink: variabili caricate.');

end
