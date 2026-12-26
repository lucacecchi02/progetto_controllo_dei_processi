% Ottiene il percorso della cartella dove si trova il file corrente
current_file_path = fileparts(mfilename('fullpath'));

% Si sposta di due livelli sopra in modo assoluto
root = fullfile(current_file_path, '..', '..');

% Aggiunge al path
addpath(genpath(root));

S = load('linear_ballbot8_num.mat');

A = double(S.A_num);
B = double(S.B_num);
%% Matrice di uscita
C = [1 0 0 0 0 0 0 0
     0 1 0 0 0 0 0 0];
D = zeros(size(C,1), size(B,2));

G = ss(A,B,C,D);

G0 = dcgain(G);  % static gain

% range di frequenze (rad/s) da 0.01 a 100 rad/s
omega = logspace(-2, 2, 500);

[n, m] = size(G);
ratio = zeros(n, length(omega));

% Calcolo G(jω) e la condizione di Freeman di dominanza diagonale
for k = 1:length(omega)
    Gjw = freqresp(G, omega(k));  % Gjw è n x m x 1
    Gjw = squeeze(Gjw);           
    for i = 1:n
        diag_abs = abs(Gjw(i,i));
        off_sum  = sum(abs(Gjw(i,:))) - diag_abs;
        if off_sum == 0
            ratio(i,k) = Inf;
        else
            ratio(i,k) = diag_abs / 1+off_sum;
        end
    end
end

% Plot
figure;
semilogx(omega, ratio', 'LineWidth', 1.5);
grid on;
xlabel('\omega [rad/s]');
ylabel('Diagonal dominance ratio |G_{ii}| / 1+sum_{j\neq i} |G_{ij}|');
title('Diagonal dominance in frequency');
legend(arrayfun(@(i) sprintf('Row %d', i), 1:n, 'UniformOutput', false));
ylim([0 max(ratio(:))*1.2]);
