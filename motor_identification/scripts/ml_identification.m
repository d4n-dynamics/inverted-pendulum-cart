%% Maximum-likelihood (output-error) identification of the motor model
% Model (output shaft):  domega/dt = -a*omega + c*V - d*sign(omega),  dtheta/dt = omega
% Output-error ML: white Gaussian noise on the measured output, no process noise,
% so the estimate minimizes the sum of squared residuals of the OPEN-LOOP simulation.
%   criterion = 'angle': output = encoder angle
%   criterion = 'speed': output = speed from finite differences of the encoder angle
% The EKF estimates are used as initial values.

clear; clc; close all

criterion = 'speed';                   % 'angle' or 'speed'

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                 % motor_identification folder
dir_dat = fullfile(root, 'data');
dir_res = fullfile(root, 'results');

%% EKF results and data
load(fullfile(dir_res, 'motor_params.mat'))      % a_est, c_est, d_est, R, ke, kt, cpr, eps_w, dir_sign
p_ekf = [a_est c_est d_est];

[t_id,  th_id,  V_id,  Ts] = prepare_data(fullfile(dir_dat, 'motor_id_data.mat'),  cpr, dir_sign);
[t_val, th_val, V_val]     = prepare_data(fullfile(dir_dat, 'motor_val_data.mat'), cpr, dir_sign);

Nsub = 10;  Tp = Ts/Nsub;
sim  = @(p, V) simulate_motor(p, V, Nsub, Tp, eps_w);

%% ML estimation (parameters normalized by the EKF values)
w_id = [0, diff(th_id) ./ diff(t_id)];          % measured speed, finite differences (no smoothing)
switch criterion
    case 'angle', cost = @(q) sum((th_id - sim(q.*p_ekf, V_id)).^2);
    case 'speed', cost = @(q) sum((w_id - sim_w(sim, q.*p_ekf, V_id)).^2);
end
opts = optimset('Display', 'iter', 'TolX', 1e-6, 'TolFun', 1e-8, ...
                'MaxFunEvals', 2000, 'MaxIter', 2000);
q_ml = fminsearch(cost, [1 1 1], opts);
p_ml = q_ml .* p_ekf;

%% Cramer-Rao lower bound (finite-difference output sensitivities)
switch criterion
    case 'angle', y = th_id;  out = @(p) sim(p, V_id);
    case 'speed', y = w_id;   out = @(p) sim_w(sim, p, V_id);
end
sigma2 = mean((y - out(p_ml)).^2);              % ML estimate of the measurement noise variance
S = zeros(numel(y), 3);
for i = 1:3
    dp = zeros(1,3);  dp(i) = 1e-4 * p_ml(i);
    S(:,i) = (out(p_ml + dp) - out(p_ml - dp)).' / (2*dp(i));
end
p_std = sqrt(diag(inv(S.'*S / sigma2))).';       % lower bound (optimistic if the residuals are coloured)

%% Residual analysis (same checks as for the EKF innovation)
res = y - out(p_ml);                             % output residual of the ML model
t_y = t_id;
r0  = res - mean(res);
lags = 1:20;  rho = zeros(size(lags));
for j = lags
    rho(j) = sum(r0(1+j:end).*r0(1:end-j)) / sum(r0.^2);
end
band = 1.96/sqrt(numel(r0));
fprintf('\nResidual std: %.2f, autocorrelation lags 1-5: %s (95%% band +/-%.3f)\n', ...
        sqrt(sigma2), mat2str(rho(1:5), 3), band);

figure(3)
subplot(2,1,1); plot(t_y, res); grid on
xlabel('t [s]'); ylabel(['residual (' criterion ')'])
title('ML output residual (identification run)')
subplot(2,1,2); hold on; grid on
stem(lags, rho, 'filled')
yline(band, 'r--'); yline(-band, 'r--')
xlabel('lag [samples]'); ylabel('autocorrelation')
title('Residual autocorrelation with 95% band')

%% Physical parameters (output shaft)
J_ml    = kt / (R * p_ml(2));
b_ml    = J_ml * (p_ml(1) - ke*kt/(R*J_ml));
tauc_ml = p_ml(3) * J_ml;
a_ml = p_ml(1);  c_ml = p_ml(2);  d_ml = p_ml(3);

%% Comparison EKF vs ML: open-loop speed fit and scale factor
fprintf('\n%-6s %10s %10s %10s\n', '', 'a [1/s]', 'c', 'd');
fprintf('%-6s %10.3f %10.2f %10.3f\n', 'EKF', p_ekf);
fprintf('%-6s %10.3f %10.2f %10.3f\n', 'ML',  p_ml);
fprintf('%-6s %10.3f %10.2f %10.3f\n', 'ML 1s', p_std);

fprintf('\n%-22s %8s %8s %8s %8s\n', '', 'fit id', 'k id', 'fit val', 'k val');
for m = {'EKF', 'ML'}
    if strcmp(m{1}, 'EKF'), p = p_ekf; else, p = p_ml; end
    [~, w_id]  = sim(p, V_id);
    [~, w_val] = sim(p, V_val);
    [f_id,  k_id]  = speed_metrics(t_id,  th_id,  w_id);
    [f_val, k_val] = speed_metrics(t_val, th_val, w_val);
    fprintf('%-22s %7.1f%% %8.3f %7.1f%% %8.3f\n', [m{1} ' parameters'], f_id, k_id, f_val, k_val);
end

fprintf('\nML physical parameters: J = %.3g kg*m^2, b = %.3g N*m*s/rad, tau_c = %.3g N*m\n', ...
        J_ml, b_ml, tauc_ml);

%% Plots: open-loop angle error on the identification and validation runs
figure
plot(t_id, (sim(p_ekf, V_id) - th_id)/(2*pi), t_id, (sim(p_ml, V_id) - th_id)/(2*pi)); grid on
xlabel('t [s]'); ylabel('model - measured [rev]')
legend('EKF parameters', ['ML parameters (' criterion ')'], 'Location', 'best')
title('Open-loop angle error on the identification run')

th_val_ekf = sim(p_ekf, V_val);
th_val_ml  = sim(p_ml,  V_val);
figure
plot(t_val, (th_val_ekf - th_val)/(2*pi), t_val, (th_val_ml - th_val)/(2*pi)); grid on
xlabel('t [s]'); ylabel('model - measured [rev]')
legend('EKF parameters', ['ML parameters (' criterion ')'], 'Location', 'best')
title('Open-loop angle error on the validation run')

%% Save (the EKF results in motor_params.mat are not modified)
save(fullfile(dir_res, 'motor_params_ml.mat'), 'criterion', 'a_ml', 'c_ml', 'd_ml', 'p_std', ...
     'J_ml', 'b_ml', 'tauc_ml', 'sigma2', 'R', 'ke', 'kt', 'cpr', 'eps_w', 'dir_sign');
fprintf('Saved to results/motor_params_ml.mat\n');

%% Functions
function w = sim_w(sim, p, V)
    [~, w] = sim(p, V);                          % simulated speed only
end

function [t, theta, V, Ts] = prepare_data(file, cpr, dir_sign)
    % Same window and conventions as ekf_identification.m and model_validation.m
    S   = load(file);                            % tk, counts, duty, vbus, Ts
    idx = S.tk >= 14.5 & S.tk <= 75.9;
    t   = S.tk(idx);  t = t - t(1);
    theta = dir_sign * S.counts(idx) * 2*pi/cpr;  theta = theta - theta(1);
    V   = S.duty(idx)/100 .* S.vbus(idx);
    Ts  = S.Ts;
end

function [theta, WS] = simulate_motor(p, V, Nsub, Tp, eps_w)
    % Open-loop Euler simulation of angle and speed
    a = p(1);  c = p(2);  d = p(3);
    N = numel(V);
    w = 0;  th = 0;  theta = zeros(1, N);  WS = zeros(1, N);
    for k = 1:N-1
        for j = 1:Nsub
            th = th + Tp*w;
            w  = w + Tp*(-a*w + c*V(k) - d*tanh(w/eps_w));
        end
        theta(k+1) = th;  WS(k+1) = w;
    end
end

function [fit, k] = speed_metrics(t, theta_meas, w_sim)
    % Speed fit (same definition as model_validation.m) and best scale factor measured/model
    w_meas = movmean([0, diff(theta_meas) ./ diff(t)], 9);
    fit = 100*(1 - norm(w_meas - w_sim)/norm(w_meas - mean(w_meas)));
    k   = (w_sim*w_meas.')/(w_sim*w_sim.');
end