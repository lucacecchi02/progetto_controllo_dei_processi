# Ballbot 2D: modellazione e controllo

Progetto MATLAB/Simulink per la stabilizzazione e il movimento di un ballbot planare a 8 stati. Comprende linearizzazione, analisi strutturale, disaccoppiamento con PID, LQR/LQI, pianificazione ottima e MPC.

## Modello

- **Stato:** `x = [px py vx vy thx thy wx wy]'` (posizione, velocità, inclinazione, velocità angolare)
- **Ingressi:** `u = [tau_x; tau_y]`

```
J * w_dot = m*g*l*sin(theta) - D*w + tau
theta_dot = w
v_dot     = K_roll * theta - c_v * v
p_dot     = v
```

| Parametro | Valore | Parametro | Valore |
|---|---|---|---|
| `m` | 3.0 | `Jx`, `Jy` | 0.02 |
| `g` | 9.81 | `Jxy` | 0.002 |
| `l` | 0.25 | attrito `dx`, `dy` | 0.05 |
| `Rs` | 0.1 | attrito `dxy` | 0.01 |
| `c_v` | 0.2 | | |

Il sistema linearizzato è instabile in anello aperto (poli positivi a circa 17 e 19 rad/s). L'accoppiamento tra gli assi è dovuto a `Jxy` e `dxy`.

## Struttura

```
.
├── setup_workspace.m            # carica le variabili per Simulink
├── dinamica/
│   └── ballbot_nonlinear.m      # dinamica non lineare
├── linear_model/
│   ├── scripts_lin/             # linearizzazione e analisi
│   └── data_lin/                # risultati .mat
├── Controllo_ottimo/
│   ├── scripts_opt/             # LQR, LQI, pianificazione
│   ├── data_opt/                # guadagni e traiettorie
│   └── simulink_opt/            # lqr_control, optimal_control_sim
├── MPC/
│   ├── MPC_scripts/             # configurazione MPC
│   ├── MPC_data/
│   └── MPC_sim/                 # mpc_ballbot_sim
├── PID/
│   └── sim_PID/                 # linearized_control_decoupler_pid
└── scripts/                     # scelta di Ts e grafici
```

## Requisiti

MATLAB e Simulink con:
- Control System Toolbox
- Symbolic Math Toolbox (linearizzazione)
- Optimization Toolbox (`lsqlin`)
- Model Predictive Control Toolbox

## Esecuzione

Lanciare gli script in quest'ordine, partendo dalla cartella principale.

| # | Script | Cosa fa | Produce |
|---|---|---|---|
| 1 | `linearizzazione.m` | Linearizza attorno all'origine | `linear_ballbot8_num.mat` |
| 2 | `Ragg_e_oss_sym.m` | Controllabilità e osservabilità (uscite `px`, `py`) | `reach_obsv_ballbot8.mat` |
| 3 | `lqr_param.m` | Guadagni LQR continuo `K` e discreto `Kd` | `lqr_gain_ballbot.mat` |
| 4 | `lqi_param.m` | LQR con integratore sulla posizione (`Ki` scelto a mano) | `lqi_gain_ballbot.mat` |
| 5 | `optimal_control.m` | Traiettoria verso `(2, 1)` m | `optimal_param.mat` |
| 6 | `mpc_ballbot.m` | Oggetto MPC | `mpcobj_ballbot.mat` |
| 7 | `setup_workspace` | Esporta le variabili nel base workspace | |

Poi aprire il modello Simulink desiderato e avviare la simulazione.

**Nota:** `linearizzazione.m` salva il file nella cartella corrente. Spostarlo in `linear_model/data_lin/`, oppure lanciare lo script da lì. Alla prima esecuzione, aggiungere il progetto al path con `addpath(genpath(pwd))`.

### Script di analisi (facoltativi)

- `stability_analisis.m`: autovalori, controllabilità e modi nulli.
- `check_decoupling.m`: verifica che il disaccoppiamento sulle inclinazioni dia `I/s²`.
- `check_diagonality.m`: dominanza diagonale in frequenza.
- `find_Ts.m`: suggerisce `Ts = tau_min/10`.
- `show_results_optimal.m`: grafici di stati e traiettoria da `out.x_out`.

## Controllori

**Disaccoppiamento + PID.** Sulle uscite `thx`, `thy`, con `Kv = inv(C*A*B)` e `Kx = Kv*C*A²`.

**LQR / LQI.** Il progetto continuo e quello discreto usano pesi diversi (`Q, R` e `Qd, Rd`).

**Pianificazione ottima.** `optimal_control.m` chiede quale variante usare:

| Variante | Metodo | Passi | Durata |
|---|---|---|---|
| 1 | pseudo-inversa (norma minima) | 180 | 0.84 s |
| 2 | pseudo-inversa + mantenimento | 180 + 50 | 1.08 s |
| 3 | `lsqlin` senza limiti | 190 | 0.89 s |
| 4 | `lsqlin` con limiti su stati e ingressi | 220 | 1.03 s |

**MPC.** Orizzonte di predizione 60, di controllo 5.

Tempo di campionamento comune: `Ts = 0.00468 s`.

| Limite | Pianificazione (var. 4) | MPC |
|---|---|---|
| Coppia [Nm] | ±7.5 | ±5 (variazione ±0.5 per passo) |
| `px`, `py` [m] | ±7, ±5 | ±7, ±5 |
| `vx`, `vy` [m/s] | ±4 | ±2 |
| `thx`, `thy` [rad] | ±0.75 | ±0.45 |
| `wx`, `wy` [rad/s] | ±9 | ±4 |

## Problemi noti

- `setup_workspace.m` non esporta `XtheoSim`, che `optimal_control_sim` sembra richiedere.
- `check_diagonality.m`: `diag_abs / 1+off_sum` equivale a `diag_abs + off_sum`. Probabilmente si intendeva `diag_abs / (1+off_sum)`.
- `stability_analisis.m`: l'ordine di `state_names` non corrisponde allo stato (`px`, `py` sono in testa). Inoltre `stabilizable` resta indefinita se il rango non è pieno.
- `ballbot_nonlinear.m`: la funzione si chiama `ballbot_nonlinear8`, diversamente dal file.
