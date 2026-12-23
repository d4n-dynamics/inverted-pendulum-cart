%% cart_pi_plot.m  -  Test of the cart velocity PI: plots, friction estimate and saved data
% Run right after a test of cart_pi_test.slx (Monitor & Tune), or without hardware to
% replot the saved test. Data source, in this order:
%   1. last run in the Simulation Data Inspector, if it contains the signal "tel";
%   2. file data/cart_pi_test.mat, saved by this script after a test.
% Signals logged at 100 Hz: tel = [x; v; d; v_ref; V; stop], counts_log, vbus_log, duty_log
% (x, v, d: Kalman filter estimates; v_ref: reference; V: voltage commanded by the PI;
%  stop: safety stop).

%% Settings
test_tag  = '';                   % suffix of the file names: '' for the reference test
                                  % (cart_pi_test.mat, cart_pi_test.png, cart_friction.mat),
                                  % e.g. '_qd100' for a comparison test
save_data = true;                 % save a new test in data/cart_pi_test<test_tag>.mat
save_figs = true;                 % save the figure in docs/images
test_info = '';        % optional note saved with the data (e.g. 'wc_vel = 50 rad/s')

% Colors (the same as in pendulum_control)
c_x   = [0.00 0.45 0.74];         % position: blue
c_v   = [0.85 0.33 0.10];         % speed: orange
c_V   = [0.47 0.67 0.19];         % voltage: green
c_d   = [0.49 0.18 0.56];         % disturbance force: purple
c_ref = [0.20 0.20 0.20];         % reference: dark grey

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root     = fileparts(script_dir);                         % cart_bringup folder
dir_dat  = fullfile(root, 'data');
dir_img  = fullfile(root, 'docs', 'images');
dat_file = fullfile(dir_dat, ['cart_pi_test' test_tag '.mat']);

%% Data: last run of the Data Inspector or saved file
new_data = false;
sdi_run  = [];
if ~isempty(Simulink.sdi.getAllRunIDs)
    sdi_run = Simulink.sdi.Run.getLatest;
end
% The run must contain "tel" with 6 rows (pend_hw.slx also logs a "tel", with 7 rows)
is_cart_run = false;
if ~isempty(sdi_run) && ~isempty(sdi_run.getSignalsByName('tel'))
    s = sdi_run.getSignalsByName('tel');  tsT = s(1).Values;
    T = double(squeeze(tsT.Data));  if size(T,1) ~= 6, T = T.'; end   % rows = signals
    is_cart_run = size(T,1) == 6;
end
if is_cart_run
    get_ts = @(name) sdi_run.getSignalsByName(name);
    t = tsT.Time(:).';
    x = T(1,:);  v = T(2,:);  d = T(3,:);  v_ref = T(4,:);  V = T(5,:);  stop = T(6,:);
    s = get_ts('counts_log');  counts = [];  if ~isempty(s), counts = double(squeeze(s(1).Values.Data)).'; end
    s = get_ts('vbus_log');    vbus   = [];  if ~isempty(s), vbus   = double(squeeze(s(1).Values.Data)).'; end
    s = get_ts('duty_log');    duty   = [];  if ~isempty(s), duty   = double(squeeze(s(1).Values.Data)).'; end
    new_data = true;
    fprintf('Data from the last run of the Data Inspector\n');
elseif exist(dat_file, 'file')
    load(dat_file, 't', 'x', 'v', 'd', 'v_ref', 'V', 'stop', 'counts', 'vbus', 'duty', ...
                   'test_date', 'test_info');
    fprintf('Data loaded from %s (test of %s)\n', dat_file, test_date);
else
    error('No data: run a test of cart_pi_test.slx, or provide %s.', dat_file);
end

if new_data && save_data
    if ~exist(dir_dat, 'dir'), mkdir(dir_dat); end
    test_date = char(datetime('today', 'Format', 'yyyy-MM-dd'));
    save(dat_file, 't', 'x', 'v', 'd', 'v_ref', 'V', 'stop', 'counts', 'vbus', 'duty', ...
                   'test_date', 'test_info');
    fprintf('Data saved to %s\n', dat_file);
end

%% Summary
fprintf('Position min/max: %.1f / %.1f cm\n', 100*min(x), 100*max(x));
fprintf('Voltage min/max: %.2f / %.2f V\n', min(V), max(V));
if any(stop > 0.5)
    fprintf('WARNING: safety stop at t = %.2f s\n', t(find(stop > 0.5, 1)));
end

%% Figure
f = figure('Name', 'Cart velocity PI test', 'Color', 'w', 'Position', [100 100 850 750]);
tl = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile;  hold on;  grid on
plot(t, v_ref, 'Color', c_ref, 'LineWidth', 1.0);
plot(t, v, 'Color', c_v, 'LineWidth', 1.0);
ylabel('v [m/s]');  legend('v_{ref}', 'v (estimate)', 'Location', 'northeast');

ax2 = nexttile;  grid on
plot(t, 100*x, 'Color', c_x, 'LineWidth', 1.2);
ylabel('x [cm]');

ax3 = nexttile;  grid on
plot(t, V, 'Color', c_V, 'LineWidth', 0.8);
ylabel('V [V]');

ax4 = nexttile;  grid on
plot(t, d, 'Color', c_d, 'LineWidth', 0.8);
ylabel('d [N]');  xlabel('t [s]');

linkaxes([ax1 ax2 ax3 ax4], 'x');  xlim([t(1) t(end)]);
title(tl, 'Cart velocity PI test: speed, position, voltage and estimated disturbance force');

%% Disturbance force at constant speed (Coulomb friction estimate)
% Mean of d in the steady part of each constant-speed level (last 60 % of the level),
% separately for the two halves of the profile: in the first half the steps start
% towards +x, in the second half towards -x (cart_pi_params.m: T_wait = 15 s, each half 18.6 s).
lv   = [0.10 -0.10 0.20 -0.20 0.05 -0.05];               % speed levels [m/s]
half = {'first half',  15,   33.6;
        'second half', 33.6, 52.2};                      % time windows [s]
R = nan(2, numel(lv));
for h = 1:2
    in_h = t >= half{h,2} & t < half{h,3};
    for i = 1:numel(lv)
        idx = find(in_h & abs(v_ref - lv(i)) < 1e-4);
        if isempty(idx), continue, end                   % level not present in this window
        idx = idx(max(1, round(0.4*numel(idx))):end);    % steady part only
        R(h,i) = mean(d(idx));
    end
end
fprintf('\nMean d at constant speed [N]:\n');
fprintf('%-12s %8s %8s %8s %8s %8s %8s\n', '', '+0.10', '-0.10', '+0.20', '-0.20', '+0.05', '-0.05');
for h = 1:2
    fprintf('%-12s %8.2f %8.2f %8.2f %8.2f %8.2f %8.2f\n', half{h,1}, R(h,:));
end
fprintf('\nMean |d| with v > 0: first half %.2f N, second half %.2f N\n', mean(R(1,lv>0)), mean(R(2,lv>0)));
fprintf('Mean |d| with v < 0: first half %.2f N, second half %.2f N\n', -mean(R(1,lv<0)), -mean(R(2,lv<0)));

%% Save the figure
if save_figs
    if ~exist(dir_img, 'dir'), mkdir(dir_img); end
    exportgraphics(f, fullfile(dir_img, ['cart_pi_test' test_tag '.png']), 'Resolution', 150);
    fprintf('Figure saved to docs/images/cart_pi_test%s.png\n', test_tag);
end

%% Save the friction estimate
dir_res = fullfile(root, 'results');
if ~exist(dir_res, 'dir'), mkdir(dir_res); end
friction.levels      = lv;                           % speed levels [m/s]
friction.d_mean      = R;                            % mean d [N]: rows = halves, columns = levels
friction.halves      = half(:,1);
friction.mean_abs_d  = mean(abs(R(:)), 'omitnan');   % N  mean |d| over all levels and halves
friction.test_date   = test_date;
save(fullfile(dir_res, ['cart_friction' test_tag '.mat']), 'friction');
fprintf('Mean |d| over all levels: %.2f N (saved to results/cart_friction%s.mat)\n', friction.mean_abs_d, test_tag);