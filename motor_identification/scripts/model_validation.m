%% Cross-validation of the identified motor model
% Uses the parameters estimated on the identification data (seed 1)
% and checks them on a DIFFERENT test (seed 2), without re-estimating anything.
%
% Model (output shaft):  domega/dt = -a*omega + c*V - d*sign(omega)

clear; clc; close all

%% Settings
param_file = 'motor_params_ml.mat';    % 'motor_params_ml.mat' (ML, final) or 'motor_params.mat' (EKF)
data_file  = 'motor_val_data.mat';     % validation data

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                 % motor_identification folder
dir_dat = fullfile(root, 'data');
dir_res = fullfile(root, 'results');

%% Estimated parameters and validation data
P = load(fullfile(dir_res, param_file));
if isfield(P, 'a_ml'), p = [P.a_ml P.c_ml P.d_ml];    p_lab = 'ML';
else,                  p = [P.a_est P.c_est P.d_est]; p_lab = 'EKF'; end
cpr = P.cpr;  eps_w = P.eps_w;  dir_sign = P.dir_sign;

load(fullfile(dir_dat, data_file))               % tk, counts, duty, vbus, Ts

%% Same window as the identification (driver enabled)
idx     = tk >= 14.5 & tk <= 75.9;
t       = tk(idx);  t = t - t(1);
theta_m = dir_sign * counts(idx) * 2*pi/cpr;  theta_m = theta_m - theta_m(1);
V       = duty(idx)/100 .* vbus(idx);
N       = numel(t);

w_diff   = [0, diff(theta_m) ./ diff(t)];
w_smooth = movmean(w_diff, 9);   % measured speed, 45 ms moving average

%% Open-loop simulation: voltage input only, no correction from measurements
Nsub = 10;  Tp = Ts/Nsub;

WS  = simulate_motor(p(1), p(2), p(3), V, N, Nsub, Tp, eps_w);   % full model
WS0 = simulate_motor(p(1), p(2), 0,    V, N, Nsub, Tp, eps_w);   % same model without Coulomb friction

fit    = @(w_sim) 100*(1 - norm(w_smooth - w_sim)/norm(w_smooth - mean(w_smooth)));
fit_v  = fit(WS);
fit_v0 = fit(WS0);
rmse   = sqrt(mean((w_smooth - WS).^2));
k_v    = (WS*w_smooth.')/(WS*WS.');              % best scale factor measured/model

fprintf('=== Validation on %s (%s parameters) ===\n', data_file, p_lab);
fprintf('Parameters: a = %.3f 1/s, c = %.3f rad/s^2/V, d = %.3f rad/s^2\n', p);
fprintf('Speed fit, full model:                %.1f %%\n', fit_v);
fprintf('Speed fit, without Coulomb friction:  %.1f %%\n', fit_v0);
fprintf('Speed RMSE:                           %.2f rad/s\n', rmse);
fprintf('Best scale factor measured/model:     %.3f\n', k_v);

%% Plots
figure(1)
subplot(3,1,1)
plot(t, V); grid on; xlim([t(1) t(end)]); ylabel('V [V]'); title('Validation input')

subplot(3,1,2); hold on; grid on
plot(t, w_diff, '.', 'Color', [0.75 0.75 0.75])
plot(t, WS, 'r')
ylabel('\omega [rad/s]')
xlim([t(1) t(end)])
title(sprintf('Speed: measured (grey) vs model with %s parameters (red), fit %.1f %%', p_lab, fit_v))

subplot(3,1,3)
plot(t, w_smooth - WS); grid on; xlim([t(1) t(end)])
xlabel('t [s]'); ylabel('error [rad/s]')
title('Error: measurement (moving average) - model')

%% Simulation function
function WS = simulate_motor(a, c, d, V, N, Nsub, Tp, eps_w)
    w = 0;  WS = zeros(1, N);
    for k = 1:N-1
        for j = 1:Nsub
            w = w + Tp*(-a*w + c*V(k) - d*tanh(w/eps_w));
        end
        WS(k+1) = w;
    end
end