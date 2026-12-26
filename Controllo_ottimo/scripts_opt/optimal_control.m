% =============================================
%  Optimal Planning - Ballbot 2D (8 stati)
%  
%  Stati:   x = [px py vx vy thx thy wx wy]'
%  Ingressi: u = [tau_x; tau_y]
%
%  Varianti:
%   1) pinv        (min-norm, single)
%   2) pinv + hold (reach & hold)
%   3) lsqlin no bounds   (x_N = x_f HARD)
%   4) lsqlin con bounds  (x_N = x_f HARD)
%
%  UxSim = [t, u1, u2] per Simulink
% =============================================
clear; close all; clc; format compact;
% Ottiene il percorso della cartella dove si trova il file corrente
current_file_path = fileparts(mfilename('fullpath'));

% Si sposta di due livelli sopra in modo assoluto
root = fullfile(current_file_path, '..', '..');

% Aggiunge al path
addpath(genpath(root));
%% --- Modello continuo linearizzato ---
load('linear_ballbot8_num.mat','A_num','B_num');

load('reach_obsv_ballbot8.mat','C','D','R','O','rank_R','rank_O');
A = A_num;
B = B_num;

Ns = size(A,1);   % 8 stati
Nu = size(B,2);   % 2 ingressi

%% --- Discretizzazione ---
Ts = 0.00468;        % più corretto/rigoroso


SysD = c2d(ss(A,B,C,D),Ts,'zoh');
Ad = SysD.A;
Bd = SysD.B;
Cd = SysD.C;
Dd = SysD.D;

%% --- Raggiungibilità ---
if rank(ctrb(A,B)) < Ns
    error('Sistema TC non raggiungibile');
end
if rank(ctrb(Ad,Bd)) < Ns
    warning('Raggiungibilità TD non piena');
else
    fprintf('Raggiungibilità TD piena');
end

%% --- Target e condizioni iniziali ---
x0  = zeros(Ns,1);   % Parto dall'equilibrio
pxf = 2; pyf = 1;
xf  = [pxf; pyf; 0; 0; 0; 0; 0; 0];

%% --- Parametri orizzonte e bounds ---
NoS_base = 180      % ~1.5s
Input_LB = -7.5;
Input_UB =  7.5;

fprintf('Orizzonte base single-segment: NoS = %d → T ≈ %.2f s\n',...
        NoS_base, NoS_base*Ts);

%% --- Scelta variante ---
fprintf('\n=== Varianti ===\n');
fprintf(' 1) pinv (min-norm, single)\n');
fprintf(' 2) pinv + hold (reach & hold)\n');
fprintf(' 3) lsqlin no bounds   (x_N = x_f HARD)\n');
fprintf(' 4) lsqlin con bounds  (x_N = x_f HARD)\n');

variant = input('Scelta: ');

if isempty(variant) || ~ismember(variant,1:4)
    error('Variante non valida.');
end


%% ========================= SWITCH VARIANTI =========================
switch variant
    case 1 % Variante 1: Calcola la sequenza di controllo ottimale utilizzando la pseudo-inversa.
        fprintf('\n▶ Variante 1: pinv (min-norm, single)\n');
        NoS = 180;
        Rci = build_Rci(Ad,Bd,Ns,Nu,NoS); % Costruisce la matrice di raggiungibilità estesa (Rci) per l'orizzonte NoS.
        beq = xf - Ad^NoS*x0;
        U_vec = pinv(Rci)*beq;
        [Xmat,t_sim,Umat] = simulate_segment(Ad,Bd,x0,U_vec,Ts); % Simula il movimento del Ballbot applicando la sequenza di comandi appena calcolata.
        T_plan = t_sim(end);
        modeStr = 'Var1 pinv single';
        

  case 2
    fprintf('\n▶ Variante 2: pinv + hold\n');
    NoS = 180;
    Rci = build_Rci(Ad,Bd,Ns,Nu,NoS);
    beq = xf - Ad^NoS*x0;
    U_reach = pinv(Rci)*beq;

    % Simulo la fase di reach
    [Xmat_reach, t_reach, Umat_reach] = simulate_segment(Ad,Bd,x0,U_reach,Ts);

    % Calcolo uf
    uf = pinv(Bd) * ((eye(Ns)-Ad)*xf);

    % FASE DI HOLD: Mantiene la posizione per Nhold passi (50 passi = ~0.23s)
    Nhold = 50;
    Umat_hold = repmat(uf', Nhold, 1);   % Uso uf' per convertire il vettore colonna in riga prima di replicarlo

    % Unisco reach + hold (stesso numero colonne Nu)
    Umat = [Umat_reach; Umat_hold];      % (NoS+Nhold) x Nu
    % Converte Umat in un vettore colonna (reshape) per la simulazione finale completa
    [Xmat, t_sim, ~] = simulate_segment(Ad,Bd,x0,reshape(Umat',[],1),Ts);
    T_plan = t_sim(end);

    modeStr = 'Var2 pinv+hold';


    case 3
        fprintf('\n▶ Variante 3: lsqlin no bounds\n'); % Minimi quadrati con vincoli lineari (lsqlin), senza limiti.
        NoS = 190;
        Rci = build_Rci(Ad,Bd,Ns,Nu,NoS);
        beq = xf - Ad^NoS*x0;
        NoV = size(Rci,2);
        opts = optimoptions('lsqlin','Display','off');
        [U_vec,~,~,exitflag] = lsqlin(eye(NoV),zeros(NoV,1),[],[],...
            Rci,beq,-inf(NoV,1),inf(NoV,1),[],opts);
        fprintf('  exitflag=%d, res=%.3e\n',exitflag,norm(Rci*U_vec-beq));
        [Xmat,t_sim,Umat] = simulate_segment(Ad,Bd,x0,U_vec,Ts);
        T_plan = t_sim(end);
        modeStr = 'Var3 no-bounds';

    case 4
        fprintf('\n▶ Variante 4: lsqlin con bounds su u + bounds su x\n');
        
        NoS = 220;   % orizzonte di predizione (numero di step)
        
        %% ============================================================
        % Vincolo finale sullo stato: Rci * U = beq
        % (serve a imporre x(NoS) = xf)
        %% ============================================================
        
        Rci = build_Rci(Ad,Bd,Ns,Nu,NoS);     % matrice che lega U allo stato finale
        beq = xf - Ad^NoS*x0;                 % termine noto del vincolo finale
        NoV = size(Rci,2);                    % numero variabili di decisione (ingressi)
        
        %% ============================================================
        % COSTRUZIONE VINCOLI SUGLI STATI (x_min <= x_k <= x_max)
        % x = Sx*x0 + Su*U   -->  vincoli lineari su U
        %% ============================================================
        
        nx = size(Ad,1);      % numero di stati
        nu = size(Bd,2);      % numero di ingressi
        
        % Costruzione matrici di predizione
        Sx = zeros(nx*NoS,nx);
        Su = zeros(nx*NoS,nu*NoS);
        
        for k = 1:NoS
            % contributo dello stato iniziale
            Sx((k-1)*nx+1:k*nx,:) = Ad^k;
        
            % contributo degli ingressi passati
            for j = 1:k
                Su((k-1)*nx+1:k*nx,(j-1)*nu+1:j*nu) = Ad^(k-j)*Bd;
            end
        end
        
        % Definizione dei limiti sugli stati (vincoli fisici reali)
        xmin = [-7  -5  -4  -4  -0.75  -0.75  -9  -9]';
        xmax = [ 7   5   4   4   0.75   0.75   9   9]';

        
        % Stati da vincolare
        idx = [1 2 3 4 5 6 7 8];  
        nx_c = length(idx);  
        
        % Preallocazione vincoli sugli stati
        Su_c = zeros(nx_c*NoS, nu*NoS);
        Sx_c = zeros(nx_c*NoS, nx);
        
        for k = 1:NoS
            rows = (k-1)*nx_c + (1:nx_c);
            Su_rows = (k-1)*nx + 1 : k*nx;
        
            % Selezione righe corrispondenti agli stati vincolati
            Su_c(rows, :) = Su(idx + Su_rows(1)-1, :);
            Sx_c(rows, :) = Sx(idx + Su_rows(1)-1, :);
        end
        
        % Vincoli sugli stati
        xmin_c = xmin(idx);
        xmax_c = xmax(idx);
        
        Xmin = repmat(xmin_c, NoS, 1);
        Xmax = repmat(xmax_c, NoS, 1);
        
        Aineq = [ Su_c; -Su_c ];
        bineq = [ Xmax - Sx_c*x0; -Xmin + Sx_c*x0 ];
        
        Aineq = sparse(Aineq);
        Rci   = sparse(Rci);
        
        %% ============================================================
        % RISOLUZIONE PROBLEMA LSQLIN
        %
        % min || U ||^2
        % s.t.
        %   Aineq * U <= bineq        (vincoli sugli stati)
        %   Rci * U   =  beq          (vincolo finale)
        %   Input_LB <= U <= Input_UB (vincoli sugli ingressi)
        %% ============================================================
        
opts = optimoptions('lsqlin', ...
    'Algorithm','interior-point', ...
    'Display','final', ... % Attiva per vedere se raggiunge il limite iterazioni
    'MaxIterations', 500, ... 
    'OptimalityTolerance', 1e-12, ... 
    'ConstraintTolerance', 1e-12);

        
        [U_vec,~,~,exitflag] = lsqlin( ...
            speye(NoV), zeros(NoV,1), ...
            Aineq, bineq, ...
            Rci, beq, ...
            Input_LB*ones(NoV,1), ...
            Input_UB*ones(NoV,1), ...
            [], opts);
        
        fprintf('  exitflag=%d, res=%.3e\n', ...
            exitflag, norm(Rci*U_vec - beq));
        
        %% ============================================================
        % Simulazione della traiettoria ottenuta
        %% ============================================================
        
        [Xmat,t_sim,Umat] = simulate_segment(Ad,Bd,x0,U_vec,Ts);
        
        T_plan = t_sim(end);        % tempo totale del piano
        modeStr = 'Var4 bounded';

        
        
end

%% ===================== REPORT UNICO =====================
px=Xmat(1,:); py=Xmat(2,:);
fprintf('\n=============== RISULTATI FINALI ===============\n');
disp(Xmat(:,end)');
fprintf('Errore finale su stato = %.3e\n', norm(Xmat(:,end)-xf));
fprintf('Errore finale su posizione = %.3e m\n', norm([px(end);py(end)]-[pxf;pyf]));
fprintf('max|u_ff| = %.3f\n', max(abs(Umat),[],'all'));
fprintf('T_plan = %.2f s (Ts=%.3f)\n',T_plan,Ts);
fprintf('Modalità: %s\n',modeStr);
fprintf('================================================\n');

%% ===================== PLOT =====================
figure; plot(px,py,'LineWidth',2); grid on; axis equal;
hold on; plot(px(1),py(1),'go'); plot(pxf,pyf,'rx');
title(modeStr); xlabel('p_x[m]'); ylabel('p_y[m]');
legend('Traiettoria','Start','Target');

figure; plot(t_sim,Xmat','LineWidth',1.1); grid on;
title('Stati'); xlabel('Tempo [s]');

figure; plot(t_sim(1:end-1),Umat,'LineWidth',1.2); grid on;
title('u_{ff}'); xlabel('Tempo [s]');

%% ===================== SALVATAGGIO =====================
UxSim=[t_sim(1:end-1),Umat]; XtheoSim=[t_sim Xmat'];


destinazione = fullfile(root, 'Controllo_ottimo', 'data_opt');

% 1. Controlla se la cartella esiste, se no la crea
if ~exist(destinazione, 'dir')
    mkdir(destinazione);
end

% 2. Definisci il nome del file
file_mat = fullfile(destinazione, 'optimal_param.mat');

% 3. Salva
save(file_mat, 'Ad','Bd','Cd', 'Dd', 'UxSim','Ts','x0','xf','XtheoSim','t_sim','T_plan','modeStr');

disp('💾 Salvato optimal_param.mat');

%% ===================== FUNZIONI LOCALI =====================
function Rci=build_Rci(Ad,Bd,Ns,Nu,NoS) % build_Rci: Costruisce la matrice di Raggiungibilità Estesa (Reachability Matrix)
    Rci=Bd;
    for k=1:NoS-1, Rci=[Ad*Rci,Bd]; end % A ogni passo moltiplica la matrice esistente per Ad e concatena un nuovo Bd
end

function [X,t,Umat]=simulate_segment(Ad,Bd,x_start,U_vec,Ts) % Simula l'evoluzione del sistema applicando una sequenza di input
    Ns=size(Ad,1); Nu=size(Bd,2);
    Nsteps=numel(U_vec)/Nu;
    Umat=reshape(U_vec,Nu,[])';
    X=zeros(Ns,Nsteps+1); X(:,1)=x_start;
    for k=1:Nsteps, X(:,k+1)=Ad*X(:,k)+Bd*Umat(k,:)'; end
    t=(0:Nsteps)'*Ts;
end
