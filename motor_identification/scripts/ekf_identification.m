%% Motor parameter identification with an EKF
% Motor: JGB37-520 12 V 1590 rpm, test rig STM32 + BTS7960, Ts = 5 ms
%
% Reduced model (output shaft; electrical dynamics neglected, inductance not identified):
%   dtheta/dt = omega
%   domega/dt = -a*omega + c*V - d*sign(omega)
% with  a = b/J + ke*kt/(R*J),  c = kt/(R*J),  d = tau_c/J
%
% EKF states:   x = [theta; omega; a; c; d]
% Measurement:  theta (from encoder counts)
% Input:        V = duty/100 * vbus  (mean applied voltage, signed)

clear; clc; close all

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                 % motor_identification folder
dir_dat = fullfile(root, 'data');
dir_res = fullfile(root, 'results');

%% Data and measured parameters
load(fullfile(dir_dat, 'motor_id_data.mat'))     % tk, counts, duty, vbus, Ts

cpr = 275.2;                     % counts per output-shaft revolution
R   = 4.05;                      % armature resistance [ohm] (locked rotor, 2 V)
ke  = 0.0701;                    % back-EMF constant [V*s/rad] (output shaft, 100% duty)

% Sign convention: with the current wiring a positive duty DECREASES the counts.
% dir_sign = -1 flips the measurement so that positive duty gives positive speed.
dir_sign = -1;

%% Analysis window: driver enabled (enable between 14 and 76 s)
idx     = tk >= 14.5 & tk <= 75.9;
t       = tk(idx);  t = t - t(1);
theta_m = dir_sign * counts(idx) * 2*pi/cpr;  theta_m = theta_m - theta_m(1);   % measured position [rad]
V       = duty(idx)/100 .* vbus(idx);                                         % applied voltage [V]
N       = numel(t);

w_diff  = [0, diff(theta_m) ./ diff(t)];     % finite-difference speed (plots only)

%% Initial guesses from the characterization tests
tau0 = 0.068;            % measured time constant [s]
a0   = 1/tau0;           % [1/s]
K0   = 13.2;             % measured static gain [rad/s per V]
c0   = K0*a0;            % [rad/s^2 per V]
d0   = 20;               % Coulomb friction, rough guess [rad/s^2]

n = 5;
x = [0; 0; a0; c0; d0];
P = diag([1e-4, 1, (0.5*a0)^2, (0.5*c0)^2, d0^2]);

% Process noise: variance per step Ts, divided by Ts (spectral density)
Q = diag([1e-8, 0.5, (1e-4*a0)^2, (1e-4*c0)^2, (1e-4*d0)^2]) / Ts;

% Measurement noise: encoder quantization (1 count)
Rn = (2*pi/cpr)^2 / 12;

H     = [1 0 0 0 0];
eps_w = 0.5;             % width of the smooth sign(omega) transition [rad/s]

Nsub = 10;               % prediction sub-steps between measurements
Tp   = Ts/Nsub;

%% Filter
XX  = zeros(n, N);   PP = zeros(n, N);
E   = zeros(1, N);   NIS = zeros(1, N);
XX(:,1) = x;         PP(:,1) = diag(P);

for k = 1:N-1
    u = V(k);

    % Prediction: Nsub sub-steps with constant input
    for j = 1:Nsub
        A  = model_jacobian(x, u, eps_w);
        x  = x + Tp*model_f(x, u, eps_w);
        Ad = eye(n) + A*Tp + (A*Tp)^2/2;           % 2nd-order Taylor
        P  = Ad*P*Ad' + Q*Tp;
    end

    % Update with the position measurement
    S = H*P*H' + Rn;
    e = theta_m(k+1) - H*x;
    K = (P*H')/S;
    x = x + K*e;
    I_KH = eye(n) - K*H;
    P = I_KH*P*I_KH' + K*Rn*K';                    % Joseph form

    XX(:,k+1) = x;   PP(:,k+1) = diag(P);
    E(k+1)    = e;   NIS(k+1)  = e^2/S;
end

%% Results: model parameters
a_est = XX(3,end);  c_est = XX(4,end);  d_est = XX(5,end);
sig   = sqrt(PP(3:5,end));

fprintf('=== Estimated parameters (output shaft) ===\n');
fprintf('a = %8.3f 1/s       (sigma %.3f)   ->  tau = %.4f s\n', a_est, sig(1), 1/a_est);
fprintf('c = %8.3f rad/s^2/V (sigma %.3f)\n', c_est, sig(2));
fprintf('d = %8.3f rad/s^2   (sigma %.3f)\n', d_est, sig(3));
fprintf('Static gain c/a = %.2f rad/s/V   (measured about %.1f)\n', c_est/a_est, K0);

%% Physical parameters (kt = ke at the output shaft)
kt       = ke;
J_est    = kt / (R*c_est);                  % equivalent inertia [kg*m^2]
b_est    = J_est * (a_est - ke*c_est);      % viscous friction [N*m*s/rad]
tauc_est = d_est * J_est;                   % Coulomb friction torque [N*m]

fprintf('\n=== Physical parameters (output shaft) ===\n');
fprintf('R     = %.3f ohm      (measured)\n', R);
fprintf('ke=kt = %.4f V*s/rad (measured)\n', ke);
fprintf('J     = %.4e kg*m^2\n', J_est);
fprintf('b     = %.4e N*m*s/rad\n', b_est);
fprintf('tau_c = %.4e N*m\n', tauc_est);
if b_est < 0
    fprintf('WARNING: negative b (a < ke*c): data and measured parameters are inconsistent\n');
end

%% Filter consistency checks
k0 = find(t >= 2, 1);                    % skip the first 2 s (convergence)
fprintf('\n=== Checks ===\n');
fprintf('Mean NIS = %.2f (expected about 1)\n', mean(NIS(k0:end)));
e0 = E(k0:end) - mean(E(k0:end));
r  = zeros(1,5);
for lag = 1:5
    r(lag) = sum(e0(1+lag:end).*e0(1:end-lag)) / sum(e0.^2);
end
fprintf('Innovation autocorrelation, lags 1-5: %s\n', mat2str(r, 3));
fprintf('95%% confidence band: +/-%.3f\n', 1.96/sqrt(numel(e0)));

%% Open-loop simulation with the estimated parameters
xs = [0; 0];  TH = zeros(1,N);  WS = zeros(1,N);
for k = 1:N-1
    for j = 1:Nsub
        dw = -a_est*xs(2) + c_est*V(k) - d_est*tanh(xs(2)/eps_w);
        xs = xs + Tp*[xs(2); dw];
    end
    TH(k+1) = xs(1);  WS(k+1) = xs(2);
end
w_smooth = movmean(w_diff, 9);           % measured speed, 45 ms moving average
fit_w = 100*(1 - norm(w_smooth - WS)/norm(w_smooth - mean(w_smooth)));
fprintf('Fit of simulated vs measured speed: %.1f %%\n', fit_w);

%% Plots
figure(1)
subplot(2,1,1)
plot(t, V); grid on; ylabel('V [V]'); title('Input: applied voltage')
subplot(2,1,2); hold on; grid on
plot(t, w_diff, '.', 'Color', [0.75 0.75 0.75])
plot(t, XX(2,:), 'b')
plot(t, WS, 'r')
xlabel('t [s]'); ylabel('\omega [rad/s]')
legend('measured (finite differences)', 'EKF estimate', 'model simulation', 'Location', 'best')
title('Output-shaft speed')

figure(2)
names = {'a [1/s]', 'c [rad/s^2/V]', 'd [rad/s^2]'};
for j = 1:3
    subplot(3,1,j); hold on; grid on
    s = 2 + j;
    plot(t, XX(s,:), 'b')
    plot(t, XX(s,:) + 3*sqrt(PP(s,:)), 'r--')
    plot(t, XX(s,:) - 3*sqrt(PP(s,:)), 'r--')
    ylabel(names{j})
end
xlabel('t [s]'); sgtitle('Parameter estimates with \pm3\sigma bounds')

figure(3)
subplot(2,1,1); plot(t, E); grid on; ylabel('innovation [rad]')
title('Innovation (measurement - prediction)')
subplot(2,1,2); plot(t, NIS); grid on; ylabel('NIS'); xlabel('t [s]')

%% Save
save(fullfile(dir_res, 'motor_params.mat'), 'a_est', 'c_est', 'd_est', 'R', 'ke', 'kt', ...
     'J_est', 'b_est', 'tauc_est', 'cpr', 'eps_w', 'dir_sign');
fprintf('\nParameters saved to results/motor_params.mat\n');

%% Model functions
function f = model_f(x, u, eps_w)
    f = [x(2);
         -x(3)*x(2) + x(4)*u - x(5)*tanh(x(2)/eps_w);
         0; 0; 0];
end

function A = model_jacobian(x, u, eps_w)
    s2 = 1 - tanh(x(2)/eps_w)^2;                 % derivative of tanh
    A = zeros(5);
    A(1,2) = 1;
    A(2,2) = -x(3) - x(5)*s2/eps_w;
    A(2,3) = -x(2);
    A(2,4) = u;
    A(2,5) = -tanh(x(2)/eps_w);
end