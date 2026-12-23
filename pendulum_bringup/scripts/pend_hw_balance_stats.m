%% pend_hw_balance_stats.m  -  Swing-up and balance on the hardware: metrics and figure
% Reads a test saved by pend_save_test_data.m (data/pend_<test_name>.mat) and computes:
%   - swing-up: catch time from the start of the swing-up and cart travel before the catch;
%   - balance: statistics of the EKF estimates and of the motor voltage in a window after
%     the catch (by default from t_settle after the catch to 0.5 s before the end of the
%     swing-up command; it can also be set by hand, e.g. to exclude pushes by hand).
% tel = [x; v; theta; omega; d; v_ref; mode] (EKF estimates at 100 Hz), V = voltage [V].
% Results in results/pend_<test_name>_stats.mat, figure in docs/images (see plot_range).

%% Settings
test_name = 'swingup_nofilter';    % file data/pend_<test_name>.mat
win       = [20 30];              % s  balance window [t1 t2]; [] = automatic. Test protocol:
                                  %    swing-up from 15 s, catch at about 18 s, balance without
                                  %    disturbances until 30 s, pushes by hand on the tip from
                                  %    30 to 45 s, controller off at 50 s
t_settle  = 1.5;                  % s  automatic window: start t_settle after the catch
plot_range = 'full';           % 'balance': from the start of the swing-up to the end of the
                                  %   balance window (no pushes) -> pend_<test_name>_balance.png
                                  % 'full': whole test, with the pushes by hand (robustness)
                                  %   -> pend_<test_name>_full.png
push_win  = [30 48];              % s  window of the pushes by hand (test protocol: 30-45 s)
th_push   = 0.5;                  % deg  a push starts when |theta from upright| exceeds this value
save_figs = true;                 % save the figure in docs/images
Rm   = 4.05;                      % Ohm  armature resistance (motor_identification)
Vmax = 12;                        % V    supply voltage

% Colors (the same as in pendulum_control)
c_x  = [0.00 0.45 0.74];          % cart position: blue
c_th = [0.85 0.33 0.10];          % pendulum angle: orange
c_V  = [0.47 0.67 0.19];          % voltage: green
c_ev = [0.40 0.40 0.40];          % events: grey
c_bw = [0.80 0.80 0.80];          % balance window: grey, drawn semi-transparent

%% Data
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root = fileparts(script_dir);                            % pendulum_bringup folder
S = load(fullfile(root, 'data', ['pend_' test_name '.mat']));
t = S.t(:);  x = S.x(:);  th = S.th(:);  om = S.om(:);  d = S.d(:);  V = S.V(:);
v = S.v(:);  v_ref = S.v_ref(:);  mode = S.mode(:);  cmd = S.cmd(:);
th_up = th - 2*pi*round(th/(2*pi));                      % distance from the upright position

% Gaps in the logged data (missing samples, e.g. pauses of the External Mode communication)
gap = find(diff(t) > 0.05);
for k = 1:numel(gap)
    fprintf('Gap in the logged data: %.2f-%.2f s\n', t(gap(k)), t(gap(k)+1));
end

%% Events: start of the swing-up, catch, end of the swing-up command
k_on    = find(cmd > 1.5, 1);                            % cmd = 2: swing-up enabled
if isempty(k_on), error('No swing-up command (cmd = 2) in this test.'); end
k_catch = k_on - 1 + find(mode(k_on:end) > 0.5, 1);      % first catch after the start
if isempty(k_catch), error('The pendulum was not caught in this test.'); end
k_off   = k_catch - 1 + find(cmd(k_catch:end) < 1.5, 1); % end of the swing-up command
if isempty(k_off), k_off = numel(t); end
t_on = t(k_on);  t_catch = t(k_catch);  t_off = t(k_off);

if isempty(win), win = [t_catch + t_settle, t_off - 0.5]; end
bal = t >= win(1) & t <= win(2);
swg = t >= t_on & t <= t_catch;

%% Metrics
res.test_name    = test_name;
res.t_catch      = t_catch - t_on;                       % s  from the start of the swing-up
res.x_max_swing  = max(x(swg));                          % m  cart travel before the catch
res.x_min_swing  = min(x(swg));
res.window       = win;
res.x_mean       = mean(x(bal));        res.x_std  = std(x(bal));
res.v_std        = std(v(bal));
res.th_mean_deg  = rad2deg(mean(th_up(bal)));  res.th_std_deg = rad2deg(std(th_up(bal)));
res.om_std       = std(om(bal));
res.d_mean       = mean(d(bal));        res.d_std  = std(d(bal));
res.v_ref_std    = std(v_ref(bal));
res.V_rms        = sqrt(mean(V(bal).^2));
res.V_sat_pct    = 100*mean(abs(V(bal)) > 0.99*Vmax);
res.P_upper      = mean(V(bal).^2)/Rm;  % W  upper estimate of the motor losses (V^2/R)

fprintf('Test %s\n', test_name);
fprintf('Swing-up : catch %.2f s after the start; cart travel before the catch %+.3f / %+.3f m\n', ...
        res.t_catch, res.x_max_swing, res.x_min_swing);
fprintf('Balance  : window %.1f-%.1f s (%d samples)\n', win(1), win(2), nnz(bal));
fprintf('x     : mean %+7.4f m,       std %.4f m\n',   res.x_mean, res.x_std);
fprintf('v     : std %.4f m/s\n',   res.v_std);
fprintf('theta : mean %+7.3f deg,     std %.3f deg (from the upright position)\n', ...
        res.th_mean_deg, res.th_std_deg);
fprintf('omega : std %.4f rad/s\n', res.om_std);
fprintf('d     : mean %+6.2f N,       std %.2f N\n',   res.d_mean, res.d_std);
fprintf('v_ref : std %.4f m/s\n',   res.v_ref_std);
fprintf('V     : RMS %.2f V, saturated samples %.0f %%\n', res.V_rms, res.V_sat_pct);
fprintf('Motor losses, upper estimate (V^2/R): %.1f W\n', res.P_upper);

%% Pushes by hand (robustness): peak angle, peak cart displacement, recovery time
% A push starts when |theta_up| exceeds th_push inside push_win; samples above the threshold
% closer than 1 s belong to the same push. Recovery: first instant after which |theta_up| stays
% below 0.2 deg and |x| below 5 mm for at least 0.5 s.
in_w  = t >= push_win(1) & t <= min(push_win(2), t_off);
above = in_w & abs(rad2deg(th_up)) > th_push;
k_ab  = find(above);
push  = struct('t', {}, 'th_max', {}, 'x_max', {}, 'V_max', {}, 't_rec', {});
if ~isempty(k_ab)
    starts = k_ab([true; diff(t(k_ab)) > 1]);
    for i = 1:numel(starts)
        k0 = starts(i);
        if i < numel(starts), k1 = starts(i+1) - 1; else, k1 = find(t <= t_off, 1, 'last'); end
        seg = k0:k1;
        ok_band = abs(rad2deg(th_up(seg))) < 0.2 & abs(x(seg)) < 0.005;
        n_hold  = round(0.5/median(diff(t)));
        k_rec   = NaN;
        for m = 1:numel(seg) - n_hold
            if all(ok_band(m:m+n_hold)), k_rec = seg(m); break, end
        end
        push(i).t      = t(k0) - t_on;                   % s  from the start of the swing-up
        push(i).th_max = max(abs(rad2deg(th_up(seg))));  % deg
        push(i).x_max  = max(abs(x(seg)));               % m
        push(i).V_max  = max(abs(V(seg)));               % V
        push(i).t_rec  = t(k_rec) - t(k0);               % s  (NaN if not recovered in the segment)
    end
end
res.push = push;
fprintf('\nPushes by hand: %d\n', numel(push));
if ~isempty(push)
    fprintf('%6s %10s %14s %12s %10s %12s\n', 'push', 't [s]', 'max |theta|', 'max |x|', 'max |V|', 'recovery');
    for i = 1:numel(push)
        fprintf('%6d %10.2f %10.2f deg %9.3f m %8.1f V %9.2f s\n', i, push(i).t, ...
                push(i).th_max, push(i).x_max, push(i).V_max, push(i).t_rec);
    end
end

dir_res = fullfile(root, 'results');
if ~exist(dir_res, 'dir'), mkdir(dir_res); end
save(fullfile(dir_res, ['pend_' test_name '_stats.mat']), 'res');

%% Figure: whole test, with the balance window shaded
f = figure('Name', ['Hardware test: ' test_name], 'Color', 'w', 'Position', [100 100 850 700]);
tl = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
t_rel = t - t_on;                                        % time from the start of the swing-up
% NaN after each gap, so that the plots do not join the points across the missing data
brk = @(y) insert_nan(y, gap);
t_rel = brk(t_rel);  xp = brk(x);  thp = brk(th);  Vp = brk(V);
w_rel = win - t_on;
shade = @(yl) patch([w_rel(1) w_rel(2) w_rel(2) w_rel(1)], yl([1 1 2 2]), c_bw, ...
                    'EdgeColor', 'none', 'FaceAlpha', 0.35, 'HandleVisibility', 'off');

ax1 = nexttile;  hold on;  grid on
yl = [min(x) max(x)] + 0.12*range(x)*[-1 1];  shade(yl);
plot(t_rel, xp, 'Color', c_x, 'LineWidth', 1.2);
ylim(yl);  ylabel('x [m]');
xline(t_catch - t_on, '--', 'catch', 'Color', c_ev, 'LabelVerticalAlignment', 'bottom');
set(ax1, 'Layer', 'top');

ax2 = nexttile;  hold on;  grid on
yl = [min(th) max(th)] + 0.1*range(th)*[-1 1];  shade(yl);
plot(t_rel, thp, 'Color', c_th, 'LineWidth', 1.2);
ylim(yl);  ylabel('\theta [rad]');
yticks(pi*(-2:2));  yticklabels({'-2\pi', '-\pi', '0', '\pi', '2\pi'});
xline(t_catch - t_on, '--', 'Color', c_ev);
set(ax2, 'Layer', 'top');

ax3 = nexttile;  hold on;  grid on
yl = 1.2*Vmax*[-1 1];  shade(yl);
plot(t_rel, Vp, 'Color', c_V, 'LineWidth', 0.8);
yline([-Vmax Vmax], ':', 'Color', c_ev);
ylim(yl);  ylabel('V [V]');  xlabel('t from the start of the swing-up [s]');
xline(t_catch - t_on, '--', 'Color', c_ev);
set(ax3, 'Layer', 'top');

switch plot_range
    case 'balance'
        t_end = w_rel(2);                                % stop at the end of the balance window
        ttl = sprintf(['Hardware (%s): catch at %.2f s; balance (shaded): \\theta std %.3f deg, ' ...
                       'V rms %.2f V'], strrep(test_name, '_', '\_'), res.t_catch, ...
                       res.th_std_deg, res.V_rms);
    case 'full'
        t_end = t_off - t_on + 1;                        % whole test, with the pushes
        ttl = sprintf(['Hardware (%s): swing-up, balance (shaded) and %d pushes by hand ' ...
                       'on the tip (dotted lines)'], strrep(test_name, '_', '\_'), numel(push));
    otherwise
        error('plot_range must be ''balance'' or ''full''.');
end
if strcmp(plot_range, 'full')
    for i = 1:numel(push)                                % start of each push
        for axk = [ax1 ax2 ax3]
            xline(axk, push(i).t, ':', 'Color', c_ev, 'HandleVisibility', 'off');
        end
    end
end
linkaxes([ax1 ax2 ax3], 'x');  xlim([-1, t_end]);
% y limits from the plotted interval only
in_p = t >= t_on - 1 & t <= t_on + t_end;
ylim(ax1, [min(x(in_p)) max(x(in_p))] + 0.12*range(x(in_p))*[-1 1]);
title(tl, ttl);

if save_figs
    dir_img = fullfile(root, 'docs', 'images');
    if ~exist(dir_img, 'dir'), mkdir(dir_img); end
    exportgraphics(f, fullfile(dir_img, ['pend_' test_name '_' plot_range '.png']), 'Resolution', 150);
    fprintf('Figure saved to docs/images/pend_%s_%s.png\n', test_name, plot_range);
end

%% ===================== Local function =====================
function y = insert_nan(y, gap)
% Inserts a NaN after each index in gap (vector y as a column).
y = y(:);
for k = numel(gap):-1:1
    y = [y(1:gap(k)); NaN; y(gap(k)+1:end)];
end
end