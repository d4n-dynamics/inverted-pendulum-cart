%% Comparison of the EKF and ML parameter sets on all test runs
% Open-loop simulation driven by the measured voltage, no feedback from the encoder.
% Metrics: speed fit, scale factor measured/model (all, positive and negative speeds),
% maximum and final angle difference model - measured.

clear; clc; close all

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                 % motor_identification folder
dir_dat = fullfile(root, 'data');
dir_res = fullfile(root, 'results');

%% Parameter sets and runs
E = load(fullfile(dir_res, 'motor_params.mat'));
M = load(fullfile(dir_res, 'motor_params_ml.mat'));
sets  = {'EKF', [E.a_est E.c_est E.d_est];  'ML', [M.a_ml M.c_ml M.d_ml]};
runs  = {'identification', 'motor_id_data.mat';
         'validation',     'motor_val_data.mat';
         'filmed',         'motor_video_data.mat'};
cpr = E.cpr;  eps_w = E.eps_w;  dir_sign = E.dir_sign;

%% Table
fprintf('%-15s %-4s %7s %7s %7s %7s %10s %10s\n', 'run', 'set', 'fit', 'k', 'k pos', 'k neg', 'max|dth|', 'final dth');
fprintf('%-15s %-4s %7s %7s %7s %7s %10s %10s\n', '', '', '[%]', '', '', '', '[rev]', '[rev]');
for r = 1:size(runs, 1)
    [t, theta, V, Ts] = prepare_data(fullfile(dir_dat, runs{r,2}), cpr, dir_sign);
    w_meas = movmean([0, diff(theta) ./ diff(t)], 9);
    for s = 1:size(sets, 1)
        [th_sim, w_sim] = simulate_motor(sets{s,2}, V, 10, Ts/10, eps_w);
        fit  = 100*(1 - norm(w_meas - w_sim)/norm(w_meas - mean(w_meas)));
        k    = scale(w_sim, w_meas, true(size(w_sim)));
        kpos = scale(w_sim, w_meas, w_sim >  5);
        kneg = scale(w_sim, w_meas, w_sim < -5);
        dth  = (th_sim - theta)/(2*pi);
        fprintf('%-15s %-4s %7.1f %7.3f %7.3f %7.3f %10.2f %10.2f\n', ...
                runs{r,1}, sets{s,1}, fit, k, kpos, kneg, max(abs(dth)), dth(end));
    end
end

%% Functions
function k = scale(w_sim, w_meas, m)
    k = (w_sim(m)*w_meas(m).') / (w_sim(m)*w_sim(m).');
end

function [t, theta, V, Ts] = prepare_data(file, cpr, dir_sign)
    S   = load(file);                            % tk, counts, duty, vbus, Ts
    idx = S.tk >= 14.5 & S.tk <= 75.9;
    t   = S.tk(idx);  t = t - t(1);
    theta = dir_sign * S.counts(idx) * 2*pi/cpr;  theta = theta - theta(1);
    V   = S.duty(idx)/100 .* S.vbus(idx);
    Ts  = S.Ts;
end

function [theta, WS] = simulate_motor(p, V, Nsub, Tp, eps_w)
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