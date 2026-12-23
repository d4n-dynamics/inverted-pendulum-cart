%% plot_sim_results.m  -  Results of the last simulation of pend_pil.slx (swing-up + balance)
% Run right after a simulation (Run, not by section). Reads from the Simulink Data Inspector:
%   z          = plant state [x; xdot; theta; thetadot; i]
%   telemetry  = controller telemetry [x; v; theta; omega; d; v_ref; mode] (EKF estimates)
%   V          = voltage applied to the motor (name the signal "V" in pend_pil.slx)
% Computes catch time, cart travel, and voltage/current/power in balance, makes the figures
% for the report and saves them in docs/images; the numbers are saved in results.

%% Settings
save_figs = true;                 % save the figures in docs/images
t_settle  = 1.5;                  % s  balance window starts t_settle after the catch

% Colors (one per quantity, the same in all figures)
c_x  = [0.00 0.45 0.74];          % cart position: blue
c_th = [0.85 0.33 0.10];          % pendulum angle: orange
c_V  = [0.47 0.67 0.19];          % voltage: green
c_i  = [0.49 0.18 0.56];          % current: purple
c_ev = [0.40 0.40 0.40];          % event lines (catch): grey

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                          % pendulum_control folder
dir_img = fullfile(root, 'docs', 'images');
dir_res = fullfile(root, 'results');
if ~exist(dir_img, 'dir'), mkdir(dir_img); end
if ~exist(dir_res, 'dir'), mkdir(dir_res); end

%% Read the last run (variable not called "run", to avoid hiding the run() function)
sdi_run = Simulink.sdi.Run.getLatest;
get_ts  = @(name) sdi_run.getSignalsByName(name);

s = get_ts('z');          tsZ = s(1).Values;
t = tsZ.Time(:);
Z = double(squeeze(tsZ.Data));   if size(Z,1) == 5 && size(Z,2) ~= 5, Z = Z.'; end   % N x 5
s = get_ts('telemetry');  tsT = s(1).Values;
T = double(squeeze(tsT.Data));   if size(T,1) == 7 && size(T,2) ~= 7, T = T.'; end   % N x 7
mode = interp1(tsT.Time, T(:,7), t, 'previous', 0);
s = get_ts('V');
if isempty(s), error('Signal "V" not found: name the voltage signal "V" in pend_pil.slx.'); end
V = interp1(s(1).Values.Time, double(squeeze(s(1).Values.Data)), t, 'previous', 0);

x  = Z(:,1);  th = Z(:,3);  i_m = Z(:,5);
th_up = th - 2*pi*round(th/(2*pi));                       % distance from the upright position

%% Parameters used (from pend_params, run by the InitFcn)
Rm   = evalin('base', 'par.Rm');
Vmax = evalin('base', 'par.Vmax');
if evalin('base', 'exist(''true_system'', ''var'')'), sys_name = evalin('base', 'true_system');
else, sys_name = 'unknown'; end

%% Metrics
k_catch = find(mode > 0.5, 1);
if isempty(k_catch), error('The pendulum was not caught in this run.'); end
t_catch = t(k_catch);
bal = t >= t_catch + t_settle;                            % balance window

res.system      = sys_name;
res.t_catch     = t_catch;                                % s
res.x_max       = max(x(t <= t_catch));                   % m  cart travel during the swing-up
res.x_min       = min(x(t <= t_catch));
res.I_rms       = sqrt(mean(i_m(bal).^2));                % A  in balance
res.P_joule     = mean(Rm*i_m(bal).^2);                   % W  Joule losses in the motor
res.V_rms       = sqrt(mean(V(bal).^2));                  % V
res.V_sat_pct   = 100*mean(abs(V(bal)) > 0.99*Vmax);      % % of samples at saturation
res.th_std_deg  = rad2deg(std(th_up(bal)));               % deg
res.x_std_mm    = 1e3*std(x(bal));                        % mm

fprintf('System: %s\n', res.system);
fprintf('Catch at %.2f s; cart travel during the swing-up: %+.3f / %+.3f m\n', ...
        res.t_catch, res.x_max, res.x_min);
fprintf('Balance (from %.1f s): I rms %.3f A, Joule power %.2f W, V rms %.2f V, saturation %.1f %%\n', ...
        t_catch + t_settle, res.I_rms, res.P_joule, res.V_rms, res.V_sat_pct);
fprintf('                       theta std %.3f deg, x std %.2f mm\n', res.th_std_deg, res.x_std_mm);

%% Helper: y limits with a margin around the data
pad_lim = @(y, frac) [min(y) - frac*max(range(y), eps), max(y) + frac*max(range(y), eps)];

%% Figure 1: swing-up and balance
f1 = figure('Name', 'Simulation: swing-up and balance', 'Color', 'w', 'Position', [100 100 850 750]);
tl = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile;
plot(t, x, 'Color', c_x, 'LineWidth', 1.2); grid on
ylabel('x [m]'); ylim(pad_lim(x, 0.12));
xline(t_catch, '--', 'catch', 'Color', c_ev, 'LabelVerticalAlignment', 'bottom');

ax2 = nexttile;
plot(t, th, 'Color', c_th, 'LineWidth', 1.2); grid on
ylabel('\theta [rad]'); ylim([-0.4, 2*pi + 0.6]);
yticks([0 pi 2*pi]); yticklabels({'0', '\pi (hanging)', '2\pi (up)'});
yline([0 2*pi], ':', 'Color', c_ev); xline(t_catch, '--', 'Color', c_ev);

ax3 = nexttile;
plot(t, V, 'Color', c_V, 'LineWidth', 0.8); grid on
ylabel('V [V]'); ylim(1.2*Vmax*[-1 1]);
yline([-Vmax Vmax], ':', 'Color', c_ev); xline(t_catch, '--', 'Color', c_ev);

ax4 = nexttile;
plot(t, i_m, 'Color', c_i, 'LineWidth', 0.8); grid on
ylabel('i [A]'); xlabel('t [s]'); ylim(pad_lim(i_m, 0.12));
xline(t_catch, '--', 'Color', c_ev);

linkaxes([ax1 ax2 ax3 ax4], 'x');  xlim([t(1) t(end)]);
title(tl, sprintf('Simulated swing-up and balance (%s system): catch at %.2f s', sys_name, t_catch));

%% Figure 2: balance detail
tb = t(bal);
f2 = figure('Name', 'Simulation: balance detail', 'Color', 'w', 'Position', [150 150 850 600]);
tl = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

bx1 = nexttile;
plot(tb, 1e3*x(bal), 'Color', c_x, 'LineWidth', 1.2); grid on
ylabel('x [mm]'); ylim(pad_lim(1e3*x(bal), 0.15));

bx2 = nexttile;
plot(tb, rad2deg(th_up(bal)), 'Color', c_th, 'LineWidth', 1.2); grid on
ylabel('\theta from upright [deg]'); ylim(pad_lim(rad2deg(th_up(bal)), 0.15));

bx3 = nexttile;
plot(tb, V(bal), 'Color', c_V, 'LineWidth', 0.8); grid on
ylabel('V [V]'); xlabel('t [s]'); ylim(pad_lim(V(bal), 0.15));

linkaxes([bx1 bx2 bx3], 'x');  xlim([tb(1) tb(end)]);
title(tl, sprintf('Balance: V rms %.2f V, Joule power %.2f W, \\theta std %.3f deg, x std %.2f mm', ...
      res.V_rms, res.P_joule, res.th_std_deg, res.x_std_mm));

%% Save
if save_figs
    exportgraphics(f1, fullfile(dir_img, sprintf('sim_swingup_%s.png', sys_name)), 'Resolution', 150);
    exportgraphics(f2, fullfile(dir_img, sprintf('sim_balance_%s.png', sys_name)), 'Resolution', 150);
end
save(fullfile(dir_res, sprintf('sim_metrics_%s.mat', sys_name)), 'res');
fprintf('Figures saved in docs/images, metrics in results/sim_metrics_%s.mat\n', sys_name);