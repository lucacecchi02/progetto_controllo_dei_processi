%% --- Plot pulito degli stati Ballbot (8 Stati) ---
% Stato atteso: x = [px py vx vy thx thy wx wy]'

%% --- Accesso robusto ai dati simulazione (compatibile SimulationOutput) ---
if exist('out','var')
    % Caso 1: variabile "out" esiste localmente
    try
        x_out = out.x_out;
    catch
        try
            x_out = out.get('x_out');   % metodo SimulationOutput
        catch
            error('⚠️ "out" esiste ma non contiene un campo o elemento x_out.');
        end
    end
elseif evalin('base','exist(''out'',''var'')')
    % Caso 2: "out" nel base workspace
    tmp = evalin('base','out');
    try
        x_out = tmp.x_out;
    catch
        try
            x_out = tmp.get('x_out');
        catch
            error('⚠️ Variabile "out" nel workspace ma senza elemento x_out.');
        end
    end
elseif evalin('base','exist(''x_out'',''var'')')
    % Caso 3: x_out diretto
    x_out = evalin('base','x_out');
elseif isfile('out.mat')
    % Caso 4: carica da file
    load('out.mat','out');
    try
        x_out = out.x_out;
    catch
        x_out = out.get('x_out');
    end
else
    % Caso 5: nessuna sorgente trovata
    error('Nessuna variabile x_out trovata (né come out.x_out né come elemento). Esegui prima la simulazione.');
end

%% --- Estrazione dati ---
t = x_out.time;
X = x_out.signals.values;

% Verifica della dimensione dello stato (dovrebbe essere 8)
if size(X,2) ~= 8
    error('Lo stato atteso è 8D ([px py vx vy thx thy wx wy]'') ma la simulazione ha %d dimensioni.', size(X,2));
end

% Assegnazione degli indici (coerenti con lo stato 8D)
px      = X(:,1);  % 1: Posizione x [m]
py      = X(:,2);  % 2: Posizione y [m]
vx      = X(:,3);  % 3: Velocità x [m/s]
vy      = X(:,4);  % 4: Velocità y [m/s]
theta_x = X(:,5);  % 5: Inclinazione x [rad]
theta_y = X(:,6);  % 6: Inclinazione y [rad]
omega_x = X(:,7);  % 7: Velocità angolare x [rad/s]
omega_y = X(:,8);  % 8: Velocità angolare y [rad/s]

%% --- Interpolazione per visualizzazione fluida ---
t_fine = linspace(t(1), t(end), 2000);
X_fine = interp1(t, X, t_fine, 'pchip');

% Ri-assegnazione degli stati interpolati
px_f = X_fine(:,1);
py_f = X_fine(:,2);
vx_f = X_fine(:,3);
vy_f = X_fine(:,4);
thx_f = X_fine(:,5);
thy_f = X_fine(:,6);
wx_f = X_fine(:,7);
wy_f = X_fine(:,8);

%% --- Grafico 1: Posizione e Velocità Lineari ---
figure('Name','Ballbot - Posizione e Velocità','Color','w');
subplot(2,1,1);
plot(t_fine, px_f, 'b', 'LineWidth', 1.4); hold on;
plot(t_fine, py_f, 'r', 'LineWidth', 1.4);
grid on;
xlabel('Tempo [s]'); ylabel('p_x, p_y [m]');
legend('p_x (Posizione)','p_y (Posizione)','Location','best');
title('Posizione Lineare');

subplot(2,1,2);
plot(t_fine, vx_f, 'b--', 'LineWidth', 1.4); hold on;
plot(t_fine, vy_f, 'r--', 'LineWidth', 1.4);
grid on;
xlabel('Tempo [s]'); ylabel('v_x, v_y [m/s]');
legend('v_x (Velocità)','v_y (Velocità)','Location','best');
title('Velocità Lineari');

%% --- Grafico 2: Angoli e Velocità Angolari ---
figure('Name','Ballbot - Stati Angolari','Color','w');
subplot(2,1,1);
plot(t_fine, thx_f, 'b', 'LineWidth', 1.4); hold on;
plot(t_fine, thy_f, 'r', 'LineWidth', 1.4);
grid on;
xlabel('Tempo [s]'); ylabel('\theta_x, \theta_y [rad]');
legend('\theta_x (Inclinazione)','\theta_y (Inclinazione)','Location','best');
title('Inclinazioni del Corpo');

subplot(2,1,2);
plot(t_fine, wx_f, 'b--', 'LineWidth', 1.4); hold on;
plot(t_fine, wy_f, 'r--', 'LineWidth', 1.4);
grid on;
xlabel('Tempo [s]'); ylabel('\omega_x, \omega_y [rad/s]');
legend('\omega_x (Vel. Angolare)','\omega_y (Vel. Angolare)','Location','best');
title('Velocità Angolari del Corpo');

%% --- Grafico 3: Traiettoria 2D ---
figure('Name','Ballbot - Traiettoria 2D','Color','w');
plot(px_f, py_f, 'k', 'LineWidth', 2.0);
hold on;
% Aggiungiamo un punto di inizio e fine per chiarezza
plot(px_f(1), py_f(1), 'go', 'MarkerFaceColor', 'g'); 
plot(px_f(end), py_f(end), 'rx', 'MarkerSize', 10, 'LineWidth', 2); 
grid on; axis equal;
xlabel('Posizione x [m]'); ylabel('Posizione y [m]');
title('Traiettoria 2D (p_x vs p_y)');
legend('Traiettoria', 'Start', 'End', 'Location', 'best');