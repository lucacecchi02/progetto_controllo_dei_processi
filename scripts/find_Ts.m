% --- copia/incolla --- (usa il tuo A)
clear; clc;
% Ottiene il percorso della cartella dove si trova il file corrente
current_file_path = fileparts(mfilename('fullpath'));

% Si sposta di due livelli sopra in modo assoluto
root = fullfile(current_file_path, '..', '..');

% Aggiunge al path
addpath(genpath(root));
%% Caricamento matrici linearizzate
load('linear_ballbot8_num.mat','A_num','B_num');
A = A_num;  % o A del tuo modello continuo
eigA = eig(A);
disp('Poli continui (eig(A)):'); disp(eigA.');

% tempi caratteristici e frequenze
tau = zeros(size(eigA));
f_nat = zeros(size(eigA));
for k=1:length(eigA)
    p = eigA(k);
    
    tau(k) = 1/abs(real(p)); % costante temporale
    
    f_nat(k) = abs(imag(p))/(2*pi); % frequenza naturale (Hz) da parte immaginaria
end

Tmin_tau = min(tau(~isinf(tau))); % % costante temporale più veloce
fmax = max(f_nat);

fprintf('Tau_min (fastest time constant) = %.4g s\n',Tmin_tau);
fprintf('f_max (dominant oscillatory freq) = %.4g Hz\n', fmax);

% suggerimenti Ts

Ts = Tmin_tau/10;  
fprintf('Ts = Tmin_tau/10 -> Ts = %.4g s\n', Ts);


% Stampa interpretazione rapida se trovi poli instabili
if any(real(eigA) >= 0)
    warning('Attenzione: il sistema continuo ha poli con Re>=0.');
end
