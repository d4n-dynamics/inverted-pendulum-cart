%% pend_sim_vs_hw.m  -  Swing-up and balance: simulation (pendulum_control) vs hardware
% 1) Right after a simulation of pend_pil.slx (pendulum_control), with save_sim = true, the
%    curves of the last run of the Data Inspector are saved, resampled at 100 Hz as the
%    hardware data, in data/pend_sim_<true_system>.mat ('nominal' or 'perturbed').
% 2) The hardware test data/pend_<hw_test>.mat is compared with the saved simulations, with
%    the same definitions for all: catch time and cart travel from the start of the swing-up,
%    balance statistics in the same window after the start of the swing-up.
% Table in results/pend_sim_vs_hw.mat, figure in docs/images/pend_sim_vs_hw.png.

%% Settings
save_sim  = false;                % true: right after a pend_pil simulation, save its curves
                                  % (the saved files are then used without simulating again)
hw_test   = 'swingup_lqr15Hz';    % hardware test (reference: filter at 15 Hz)
sims      = {'nominal'};          % simulations to compare, if their files exist
                                  % ({'nominal', 'perturbed'} to add the cart friction x 0.5)
t_swing   = [-0.5 6];             % s  swing-up plots (time from the start of the swing-up)
t_bal     = [5 15];               % s  balance window (for the hardware test: 20-30 s)
save_figs = true;
Ts_out    = 0.01;                 % s  resampling of the simulation (as the hardware logging)

% Colors
c_hw  = [0.00 0.45 0.74];         % hardware: blue
c_nom = [0.85 0.33 0.10];         % simulation, nominal: orange
c_per = [0.47 0.67 0.19];         % simulation, perturbed (cart friction x 0.5): green
c_ev  = [0.40 0.40 0.40];         % reference lines: grey

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                         % pendulum_bringup folder
dir_dat = fullfile(root, 'data');

%% 1) Save the last simulation (if the last run is a pend_pil run: it contains the signal z)
if save_sim && ~isempty(Simulink.sdi.getAllRunIDs)
    sdi_run = Simulink.sdi.Run.getLatest;
    s = sdi_run.getSignalsByName('z');
    if ~isempty(s)
        if ~evalin('base', 'exist(''true_system'', ''var'')')
            error(['true_system not found in the workspace: run pend_pil.slx again (its InitFcn ' ...
                   'runs pend_params.m), or set save_sim = false to use the saved files.']);
        end
        sys_name = evalin('base', 'true_system');
        tsZ = s(1).Values;
        tz  = tsZ.Time(:);
        Z   = double(squeeze(tsZ.Data));  if size(Z,1) == 5 && size(Z,2) ~= 5, Z = Z.'; end
        s   = sdi_run.getSignalsByName('telemetry');  tsT = s(1).Values;
        T   = double(squeeze(tsT.Data));  if size(T,1) == 7 && size(T,2) ~= 7, T = T.'; end
        s   = sdi_run.getSignalsByName('V');          tsV = s(1).Values;
        [tz, iu] = unique(tz);  Z = Z(iu, :);
        t    = (0 : Ts_out : tz(end)).';
        x    = interp1(tz, Z(:,1), t);
        th   = interp1(tz, Z(:,3), t);
        V    = interp1(tsV.Time, double(squeeze(tsV.Data)), t, 'previous', 0);
        mode = interp1(tsT.Time, T(:,7), t, 'previous', 0);
        cmd  = 2*ones(size(t));                          % swing-up enabled from t = 0 in pend_pil
        info = struct('source', 'pend_pil.slx (pendulum_control)', 'true_system', sys_name, ...
                      'saved', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
        save(fullfile(dir_dat, ['pend_sim_' sys_name '.mat']), 't', 'x', 'th', 'V', 'mode', 'cmd', 'info');
        fprintf('Simulation (%s) saved to data/pend_sim_%s.mat\n', sys_name, sys_name);
    end
end

%% 2) Load hardware test and simulations
names = {};  labels = {};  cols = {};  R = {};
H = load(fullfile(dir_dat, ['pend_' hw_test '.mat']));
names{end+1} = hw_test;  labels{end+1} = 'hardware';  cols{end+1} = c_hw;
R{end+1} = prepare(H.t, H.x, H.th, H.V, H.mode, H.cmd);
for j = 1:numel(sims)
    f_sim = fullfile(dir_dat, ['pend_sim_' sims{j} '.mat']);
    if ~exist(f_sim, 'file')
        fprintf('Simulation %s not found (data/pend_sim_%s.mat): skipped\n', sims{j}, sims{j});
        continue
    end
    S = load(f_sim);
    names{end+1} = ['sim_' sims{j}];  %#ok<SAGROW>
    if strcmp(sims{j}, 'nominal')
        labels{end+1} = 'simulation, nominal';  cols{end+1} = c_nom;            %#ok<SAGROW>
    else
        labels{end+1} = 'simulation, cart friction x 0.5';  cols{end+1} = c_per; %#ok<SAGROW>
    end
    R{end+1} = prepare(S.t, S.x, S.th, S.V, S.mode, S.cmd);                      %#ok<SAGROW>
end

%% Metrics, with the same definitions for all
n = numel(R);
tab = struct('name', names, 'label', labels, 't_catch', [], 'x_max', [], 'x_min', [], ...
             'th_std_deg', [], 'x_std_mm', [], 'V_rms', []);
for j = 1:n
    r = R{j};
    k_c = find(r.t >= 0 & r.mode > 0.5, 1);
    sw  = r.t >= 0 & r.t <= r.t(k_c);
    bal = r.t >= t_bal(1) & r.t <= t_bal(2);
    tab(j).t_catch    = r.t(k_c);
    tab(j).x_max      = max(r.x(sw));
    tab(j).x_min      = min(r.x(sw));
    tab(j).th_std_deg = rad2deg(std(r.th_up(bal)));
    tab(j).x_std_mm   = 1e3*std(r.x(bal));
    tab(j).V_rms      = sqrt(mean(r.V(bal).^2));
end
fprintf('\nSwing-up from t = 0; balance window %g-%g s after the start of the swing-up\n', t_bal);
fprintf('%-34s %8s %18s %12s %9s %8s\n', '', 'catch', 'travel (swing-up)', 'theta std', 'x std', 'V rms');
for j = 1:n
    fprintf('%-34s %6.2f s %+7.3f / %+6.3f m %8.3f deg %6.2f mm %6.2f V\n', tab(j).label, ...
            tab(j).t_catch, tab(j).x_max, tab(j).x_min, tab(j).th_std_deg, tab(j).x_std_mm, tab(j).V_rms);
end
dir_res = fullfile(root, 'results');
if ~exist(dir_res, 'dir'), mkdir(dir_res); end
save(fullfile(dir_res, 'pend_sim_vs_hw.mat'), 'tab', 't_bal');

%% Figure: swing-up (left) and balance (right)
f = figure('Name', 'Simulation vs hardware', 'Color', 'w', 'Position', [100 100 1000 720]);
tl = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
h = gobjects(1, n);
for row = 1:3
    for col = 1:2
        ax = nexttile;  hold on;  grid on
        if col == 1, tw = t_swing; else, tw = t_bal; end
        y_lo = Inf;  y_hi = -Inf;
        for j = n:-1:1                                    % hardware drawn last, on top
            r = R{j};  k = r.t >= tw(1) & r.t <= tw(2);
            switch row
                case 1, y = r.x;     if col == 2, y = 1e3*y; end
                case 2, y = r.th;    if col == 2, y = rad2deg(r.th_up); end
                case 3, y = r.V;
            end
            lw = 1.0 + 0.4*(j == 1);
            h(j) = plot(r.t(k), y(k), 'Color', cols{j}, 'LineWidth', lw);
            y_lo = min(y_lo, min(y(k)));  y_hi = max(y_hi, max(y(k)));
        end
        xlim(tw);
        ylim([y_lo y_hi] + 0.15*(y_hi - y_lo)*[-1 1]);  % margin of 15 % above and below the data
        switch row
            case 1
                if col == 1, ylabel('x [m]'); title('Swing-up'); else, ylabel('x [mm]'); title('Balance'); end
            case 2
                if col == 1
                    ylabel('\theta [rad]');  yticks([0 pi 2*pi]);  yticklabels({'0', '\pi', '2\pi'});
                else
                    ylabel('\theta from upright [deg]');
                end
            case 3
                ylabel('V [V]');  xlabel('t from the start of the swing-up [s]');
                yline([-12 12], ':', 'Color', c_ev, 'HandleVisibility', 'off');
        end
    end
end
lgd = legend(h, labels, 'Orientation', 'horizontal');
lgd.Layout.Tile = 'north';
title(tl, 'Swing-up and balance: simulation (pendulum\_control) vs hardware');

if save_figs
    dir_img = fullfile(root, 'docs', 'images');
    if ~exist(dir_img, 'dir'), mkdir(dir_img); end
    exportgraphics(f, fullfile(dir_img, 'pend_sim_vs_hw.png'), 'Resolution', 150);
    fprintf('Figure saved to docs/images/pend_sim_vs_hw.png\n');
end

%% ===================== Local function =====================
function r = prepare(t, x, th, V, mode, cmd)
% Column vectors, time from the start of the swing-up (first cmd = 2) and angle from upright.
t = t(:);  x = x(:);  th = th(:);  V = V(:);  mode = mode(:);  cmd = cmd(:);
t_on = t(find(cmd > 1.5, 1));
r = struct('t', t - t_on, 'x', x, 'th', th, 'V', V, 'mode', mode, ...
           'th_up', th - 2*pi*round(th/(2*pi)));
end