%% pend_hw_filter_compare.m  -  Balance on the hardware with and without the filter on the LQR output
% Compares two tests with the same protocol (pend_save_test_data.m) in the balance window,
% without pushes by hand:
%   data/pend_swingup_nofilter.mat  f_lqr = Inf (no filter)
%   data/pend_swingup_lqr15Hz.mat   f_lqr = 15 Hz (first-order low-pass filter on v_ref)
% Prints the statistics of both and saves docs/images/pend_filter_comparison.png.

%% Settings
tests  = {'swingup_nofilter', 'swingup_lqr15Hz'};
labels = {'no filter', 'filter 15 Hz'};
win    = [20 30];                 % s  balance window (test protocol: no pushes before 30 s)
save_figs = true;

% Colors
c_A = [0.85 0.33 0.10];           % no filter: orange
c_B = [0.00 0.45 0.74];           % filter: blue

%% Data
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root = fileparts(script_dir);                            % pendulum_bringup folder
D = cell(1, 2);  st = cell(1, 2);
for j = 1:2
    S = load(fullfile(root, 'data', ['pend_' tests{j} '.mat']));
    t = S.t(:);  bal = t >= win(1) & t <= win(2);
    th_up = S.th(:) - 2*pi*round(S.th(:)/(2*pi));
    D{j} = struct('t', t(bal), 'x', S.x(bal).', 'th', rad2deg(th_up(bal)), ...
                  'v_ref', S.v_ref(bal).', 'V', S.V(bal).');
    D{j}.x = D{j}.x(:);  D{j}.v_ref = D{j}.v_ref(:);  D{j}.V = D{j}.V(:);
    st{j} = struct('th_std', std(D{j}.th), 'x_std', 1e3*std(D{j}.x), ...
                   'v_ref_std', std(D{j}.v_ref), 'V_rms', sqrt(mean(D{j}.V.^2)));
end

fprintf('Balance window %.0f-%.0f s\n', win(1), win(2));
fprintf('%-14s %12s %10s %14s %8s\n', '', 'theta std', 'x std', 'v_ref std', 'V rms');
for j = 1:2
    fprintf('%-14s %9.3f deg %7.2f mm %10.4f m/s %6.2f V\n', labels{j}, ...
            st{j}.th_std, st{j}.x_std, st{j}.v_ref_std, st{j}.V_rms);
end

%% Figure: the two tests overlaid in the balance window
f = figure('Name', 'Filter on the LQR output', 'Color', 'w', 'Position', [100 100 850 750]);
tl = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
sig = {'th', 'x', 'v_ref', 'V'};
scl = [1, 1e3, 1, 1];
ylb = {'\theta from upright [deg]', 'x [mm]', 'v_{ref} [m/s]', 'V [V]'};
ax = gobjects(1, 4);
for i = 1:4
    ax(i) = nexttile;  hold on;  grid on
    yA = scl(i)*D{1}.(sig{i});  yB = scl(i)*D{2}.(sig{i});
    plot(D{1}.t, yA, 'Color', c_A, 'LineWidth', 0.8);
    plot(D{2}.t, yB, 'Color', c_B, 'LineWidth', 1.0);
    ym = max(abs([yA; yB]));
    ylim([-1.35 2]*ym);                                % room above the curves for the legend
    ylabel(ylb{i});
    legend(labels{1}, labels{2}, 'Location', 'northwest', 'FontSize', 7);
end
xlabel(ax(4), 't [s]');
linkaxes(ax, 'x');  xlim(win);
title(tl, {'Balance on the hardware, with and without the filter on the LQR output', ...
           sprintf('V rms: %.2f V (no filter), %.2f V (filter 15 Hz)', st{1}.V_rms, st{2}.V_rms)});

if save_figs
    dir_img = fullfile(root, 'docs', 'images');
    if ~exist(dir_img, 'dir'), mkdir(dir_img); end
    exportgraphics(f, fullfile(dir_img, 'pend_filter_comparison.png'), 'Resolution', 150);
    fprintf('Figure saved to docs/images/pend_filter_comparison.png\n');
end