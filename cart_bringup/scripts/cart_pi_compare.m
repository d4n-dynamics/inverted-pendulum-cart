%% cart_pi_compare.m  -  Speed estimate with two tunings of the Kalman filter (q_d = 1000 and 100)
% Compares two tests of the cart velocity PI with the same reference and the same PI, run with
% different process noise of the disturbance force in the filter:
%   data/cart_pi_test.mat        q_d = 1000 (reference test, as in the pendulum controller)
%   data/cart_pi_test_qd100.mat  q_d = 100  (comparison test)
% For each constant-speed level it prints the standard deviation of the fluctuations of:
%   - v_est : speed estimated by the filter (the one used by the PI);
%   - v_enc : speed computed directly from the encoder counts over a centered window of 40 ms,
%             which does not depend on the filter.
% The figure shows two steps of both tests and the spectrum of the fluctuations at 0.05 m/s.
% Saved in docs/images/cart_pi_qd_comparison.png.

%% Settings
save_figs = true;
files  = {'cart_pi_test.mat', 'cart_pi_test_qd100.mat'};
labels = {'q_d = 1000', 'q_d = 100'};
n_win  = 5;                       % samples of the window for v_enc (centered: 4 x 10 ms = 40 ms)
cpr    = 275.2;                   % counts per revolution of the output shaft
r      = 40*2e-3/(2*pi);          % m  pulley pitch radius
dir_sign = -1;                    % positive duty -> decreasing counts
lv     = [0.05 0.10 0.20];        % speed levels [m/s]
steps  = {[14.8 17.5], [24.0 27.0]};   % time windows of two steps: 0.10 m/s and 0.05 m/s

% Colors
c_ref = [0.20 0.20 0.20];         % reference: dark grey
c_A   = [0.85 0.33 0.10];         % q_d = 1000: orange
c_B   = [0.00 0.45 0.74];         % q_d = 100: blue
c_enc = [0.47 0.67 0.19];         % from the encoder: green

%% Data
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root = fileparts(script_dir);
D = cell(1, 2);
for j = 1:2
    S = load(fullfile(root, 'data', files{j}), 't', 'v', 'v_ref', 'counts');
    t = S.t(:);  Ts_log = median(diff(t));
    x_enc = dir_sign*double(S.counts(:))*2*pi*r/cpr;
    v_enc = nan(size(t));  h = floor(n_win/2);
    v_enc(1+h:end-h) = (x_enc(1+2*h:end) - x_enc(1:end-2*h)) / (2*h*Ts_log);
    D{j} = struct('t', t, 'v', S.v(:), 'v_ref', S.v_ref(:), 'v_enc', v_enc, 'Ts', Ts_log);
end

%% Standard deviation of the fluctuations at constant speed
std_est = nan(2, numel(lv));  std_enc = nan(2, numel(lv));
spec = cell(2, 2);                % spectrum at the first level: {test, est/enc}
for j = 1:2
    for i = 1:numel(lv)
        [s1, s2, f, A1, A2] = level_stats(D{j}, lv(i));
        std_est(j,i) = s1;  std_enc(j,i) = s2;
        if i == 1, spec{j,1} = A1;  spec{j,2} = A2;  f_spec = f; end
    end
end
fprintf('Standard deviation of the speed fluctuations at constant speed [m/s]\n');
fprintf('%-12s %-8s %10s %10s %10s\n', 'test', 'signal', '0.05 m/s', '0.10 m/s', '0.20 m/s');
for j = 1:2
    fprintf('%-12s %-8s %10.4f %10.4f %10.4f\n', labels{j}, 'v_est', std_est(j,:));
    fprintf('%-12s %-8s %10.4f %10.4f %10.4f\n', labels{j}, 'v_enc', std_enc(j,:));
end

%% Figure
fig = figure('Name', 'Filter tuning comparison', 'Color', 'w', 'Position', [100 100 900 750]);
tl = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
for k = 1:2
    nexttile;  hold on;  grid on
    plot(D{1}.t, D{1}.v_ref, 'Color', c_ref, 'LineWidth', 1.2);
    plot(D{1}.t, D{1}.v, 'Color', c_A, 'LineWidth', 0.9);
    plot(D{2}.t, D{2}.v, 'Color', c_B, 'LineWidth', 1.1);
    xlim(steps{k});  ylabel('v [m/s]');  xlabel('t [s]');
    vmax = max(abs(D{1}.v_ref(D{1}.t >= steps{k}(1) & D{1}.t <= steps{k}(2))));
    ylim([-0.3 1.6]*vmax);
    title(sprintf('Step at %.2f m/s', vmax));
    legend('v_{ref}', ['v_{est}, ' labels{1}], ['v_{est}, ' labels{2}], ...
           'Location', 'northwest', 'FontSize', 7);
end
nexttile;  hold on;  grid on
plot(f_spec, spec{1,1}, 'Color', c_A, 'LineWidth', 1.0);
plot(f_spec, spec{2,1}, 'Color', c_B, 'LineWidth', 1.0);
plot(f_spec, spec{2,2}, 'Color', c_enc, 'LineWidth', 1.0);
xlim([0 1/(2*D{1}.Ts)]);  xlabel('frequency [Hz]');  ylabel('amplitude [m/s]');
title(sprintf('Spectrum of the speed fluctuations at %.2f m/s', lv(1)));
legend(['v_{est}, ' labels{1}], ['v_{est}, ' labels{2}], ['v_{enc}, ' labels{2} ' test'], ...
       'Location', 'northwest', 'FontSize', 8);
title(tl, 'Speed estimate with two tunings of the Kalman filter');

if save_figs
    dir_img = fullfile(root, 'docs', 'images');
    if ~exist(dir_img, 'dir'), mkdir(dir_img); end
    exportgraphics(fig, fullfile(dir_img, 'cart_pi_qd_comparison.png'), 'Resolution', 150);
    fprintf('Figure saved to docs/images/cart_pi_qd_comparison.png\n');
end

%% ===================== Local function =====================
function [s_est, s_enc, f, A_est, A_enc] = level_stats(D, level)
% Fluctuations of v_est and v_enc in the steady part (last 60 %) of all the segments at
% +level and -level: mean standard deviation and mean amplitude spectrum (Hann window).
on    = abs(abs(D.v_ref) - level) < 1e-4;
i_on  = find(on & ~[false; on(1:end-1)]);
i_off = find(on & ~[on(2:end); false]);
s1 = [];  s2 = [];  A_est = 0;  A_enc = 0;  n_seg = 0;
for k = 1:numel(i_on)
    idx = i_on(k):i_off(k);
    idx = idx(max(1, round(0.4*numel(idx))):end);
    idx = idx(~isnan(D.v_enc(idx)));
    e1 = D.v(idx) - mean(D.v(idx));   e2 = D.v_enc(idx) - mean(D.v_enc(idx));
    s1(end+1) = std(e1);   s2(end+1) = std(e2);                         %#ok<AGROW>
    n = 256;                                                            % same length for all
    m = numel(idx);  w = 0.5*(1 - cos(2*pi*(0:m-1).'/(m-1)));
    A1 = abs(fft(e1.*w, n))/sum(w)*2;   A2 = abs(fft(e2.*w, n))/sum(w)*2;
    A_est = A_est + A1(1:n/2);   A_enc = A_enc + A2(1:n/2);   n_seg = n_seg + 1;
end
s_est = mean(s1);  s_enc = mean(s2);
A_est = A_est/n_seg;  A_enc = A_enc/n_seg;
f = (0:n/2-1).'/(n*D.Ts);
end