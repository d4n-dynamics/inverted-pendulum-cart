%% pend_free_osc.m  -  Free oscillation of the pendulum: period and damping
% Pendulum moved away from the hanging position by hand and released, motor off; angle from the
% E6B2-CWZ1X encoder on the pivot (TIM4), logged as pend_counts_log by pend_enc_test.slx.
% Data source: file data/pend_free_osc.mat (default), or, with use_sdi = true, the last run in
% the Simulation Data Inspector right after a new free-oscillation test (pend_hw.slx also logs a
% pend_counts_log, so the Data Inspector is used only when asked, to avoid overwriting the saved
% test with another run).
% Estimates the small-amplitude period and the damping (viscous and Coulomb fits of the
% amplitude decay) and compares them with the values computed from the parts of the pendulum.
% Results in results/pend_free_osc.mat, figure in docs/images/pend_free_osc.png.

%% Settings
use_sdi   = false;                % true: read a new test from the Data Inspector
save_data = true;                 % with use_sdi = true: save the new test in data/pend_free_osc.mat
save_figs = true;                 % save the figure in docs/images
t_win = [75.5 115];               % s    free-oscillation window of the saved test (after release)
A_min = 2;                        % deg  cycles with a smaller amplitude are discarded
cpr   = 4*2500;                   % counts per revolution of the pivot (2500 P/R, x4)
g     = 9.81;
% Pendulum computed from its parts (par.m_p, par.l, par.Jt_calc in pend_params.m, before the
% correction of Jt obtained from this test)
m_p = 0.033;  l = 0.185;  Jt = 1.457e-3;

% Colors (the same as in the other modules)
c_th  = [0.85 0.33 0.10];         % angle: orange
c_vis = [0.00 0.45 0.74];         % viscous fit: blue
c_cou = [0.47 0.67 0.19];         % Coulomb fit: green
c_pt  = [0.20 0.20 0.20];         % measured points: dark grey

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root     = fileparts(script_dir);                         % pendulum_bringup folder
dat_file = fullfile(root, 'data', 'pend_free_osc.mat');

%% Data: last run of the Data Inspector or saved file
% (variable not called "run", to avoid hiding the run() function)
sig = [];
if use_sdi && ~isempty(Simulink.sdi.getAllRunIDs)
    sdi_run = Simulink.sdi.Run.getLatest;
    sig = sdi_run.getSignalsByName('pend_counts_log');
end
if ~isempty(sig)
    ts = sig(1).Values;
    t  = ts.Time(:);
    c  = double(ts.Data(:));
    fprintf('Data from the last run of the Data Inspector\n');
    if save_data
        if ~exist(fileparts(dat_file), 'dir'), mkdir(fileparts(dat_file)); end
        save(dat_file, 't', 'c', 't_win');
        fprintf('Data saved to data/pend_free_osc.mat\n');
    end
elseif exist(dat_file, 'file')
    S = load(dat_file);  t = S.t;  c = S.c;
    if isfield(S, 't_win'), t_win = S.t_win; end
    fprintf('Data loaded from data/pend_free_osc.mat\n');
else
    error('No data: run a free-oscillation test, or provide data/pend_free_osc.mat.');
end

c_rest = mean(c(t > t(end) - 2));                        % rest position (last 2 s)
k  = t >= t_win(1) & t <= t_win(2);
tt = t(k);
th = (c(k) - c_rest)*360/cpr;                            % deg around the rest position

%% Cycles: upward zero crossings (linear interpolation)
iz = find(th(1:end-1) < 0 & th(2:end) >= 0);
tz = tt(iz) - th(iz).*(tt(iz+1) - tt(iz))./(th(iz+1) - th(iz));

nc = numel(iz) - 1;
A  = zeros(nc,1);  Tn = zeros(nc,1);
for i = 1:nc
    A(i)  = max(th(iz(i):iz(i+1)));                      % cycle amplitude [deg]
    Tn(i) = tz(i+1) - tz(i);                             % cycle period [s]
end
ok = A > A_min;
A = A(ok);  Tn = Tn(ok);  n = (0:numel(A)-1).';

%% Period
small = A < 15;                                          % small-amplitude cycles
if nnz(small) >= 3, T0 = mean(Tn(small)); else, T0 = median(Tn); end
w0     = 2*pi/T0;
w_mod  = sqrt(m_p*g*l/Jt);
Jt_est = m_p*g*l/w0^2;           % Jt that gives the measured period, with m_p*l fixed

%% Damping: two fits of the amplitude decay
% viscous: ln(A) linear in the cycle number
p     = polyfit(n, log(A), 1);
delta = -p(1);                                           % logarithmic decrement
zeta  = delta/sqrt(4*pi^2 + delta^2);
b_p   = 2*zeta*w0*Jt;                                    % N*m*s/rad (with Jt computed from the parts)
res_v = A - exp(polyval(p, n));
% Coulomb: A linear in the cycle number
q     = polyfit(n, A, 1);
dA    = -q(1);                                           % deg/cycle
Tf    = deg2rad(dA)*m_p*g*l/4;                           % N*m  equivalent dry friction
res_c = A - polyval(q, n);

%% Results
fprintf('Valid cycles          : %d (A from %.1f to %.1f deg)\n', numel(A), A(1), A(end));
fprintf('Measured period T0    : %.4f s  (w0 = %.3f rad/s)\n', T0, w0);
fprintf('Model period          : %.4f s  (w  = %.3f rad/s), Jt computed from the parts\n', 2*pi/w_mod, w_mod);
fprintf('Jt from the period    : %.4e kg m^2 (computed %.4e)\n', Jt_est, Jt);
fprintf('Viscous fit  : zeta = %.4f, b_p = %.3e N m s/rad, RMS res = %.3f deg\n', zeta, b_p, sqrt(mean(res_v.^2)));
fprintf('Coulomb fit  : dA = %.3f deg/cycle, Tf = %.3e N m, RMS res = %.3f deg\n', dA, Tf, sqrt(mean(res_c.^2)));

res = struct('T0', T0, 'T_model', 2*pi/w_mod, 'Jt_est', Jt_est, 'Jt_calc', Jt, ...
             'zeta', zeta, 'b_p', b_p, 'rms_viscous', sqrt(mean(res_v.^2)), ...
             'dA_deg', dA, 'Tf', Tf, 'rms_coulomb', sqrt(mean(res_c.^2)), ...
             'n_cycles', numel(A));
dir_res = fullfile(root, 'results');
if ~exist(dir_res, 'dir'), mkdir(dir_res); end
save(fullfile(dir_res, 'pend_free_osc.mat'), 'res');

%% Figure
f = figure('Name', 'Pendulum free oscillation', 'Color', 'w', 'Position', [100 100 900 650]);
tl = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile([1 2]);
plot(tt, th, 'Color', c_th, 'LineWidth', 1.0);  grid on
xlabel('t [s]');  ylabel('\theta - \theta_{rest} [deg]');
xlim([tt(1) tt(end)]);
title(sprintf('Free oscillation: T_0 = %.4f s', T0));

nexttile;  hold on;  grid on
plot(n, A, 'o', 'Color', c_pt, 'MarkerSize', 4);
plot(n, exp(polyval(p, n)), '-',  'Color', c_vis, 'LineWidth', 1.2);
plot(n, polyval(q, n),      '--', 'Color', c_cou, 'LineWidth', 1.2);
xlabel('cycle');  ylabel('A [deg]');
legend('measured', sprintf('viscous, RMS %.2f deg', sqrt(mean(res_v.^2))), ...
       sprintf('Coulomb, RMS %.2f deg', sqrt(mean(res_c.^2))), 'Location', 'northeast');
title('Amplitude decay');

nexttile;  grid on
plot(A, Tn, 'o', 'Color', c_pt, 'MarkerSize', 4);
xlabel('A [deg]');  ylabel('T [s]');
title('Cycle period vs amplitude');

if save_figs
    dir_img = fullfile(root, 'docs', 'images');
    if ~exist(dir_img, 'dir'), mkdir(dir_img); end
    exportgraphics(f, fullfile(dir_img, 'pend_free_osc.png'), 'Resolution', 150);
    fprintf('Figure saved to docs/images/pend_free_osc.png\n');
end