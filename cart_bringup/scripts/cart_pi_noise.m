%% cart_pi_noise.m  -  Analysis of the fluctuations of the speed in the cart velocity PI test
% Uses only the saved data (data/cart_pi_test.mat). For each constant-speed level it compares:
%   - v_est : speed estimated by the Kalman filter (the one used by the PI);
%   - v_enc : speed computed directly from the encoder counts, as the mean over a window of
%             n_win logged samples (difference of positions / time). It does not depend on the
%             filter: if it shows the same fluctuations, they are likely a real motion of the cart.
% and plots the spectrum of both, with the frequencies of the rotating parts at that speed
% (pulley/output shaft, motor rotor, belt teeth), to look for peaks linked to the mechanics.

%% Settings
test_tag = '';                    % '' for data/cart_pi_test.mat, e.g. '_qd100' for a comparison test
n_win  = 5;                       % samples of the window for v_enc (centered: 4 x 10 ms = 40 ms)
cpr    = 275.2;                   % counts per revolution of the output shaft
r      = 40*2e-3/(2*pi);          % m  pulley pitch radius
N_gear = 6.25;                    % gear ratio of the gearbox (motor rotor / output shaft)
p_belt = 2e-3;                    % m  pitch of the GT2 belt
dir_sign = -1;                    % positive duty -> decreasing counts
c_est = [0.85 0.33 0.10];         % estimate: orange
c_enc = [0.00 0.45 0.74];         % from the encoder: blue

%% Data
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root = fileparts(script_dir);
S = load(fullfile(root, 'data', ['cart_pi_test' test_tag '.mat']), 't', 'v', 'v_ref', 'counts');
fprintf('Data: data/cart_pi_test%s.mat\n', test_tag);
t = S.t(:);  v = S.v(:);  v_ref = S.v_ref(:);  counts = double(S.counts(:));
if numel(counts) ~= numel(t)
    error('counts and tel have different lengths (%d vs %d).', numel(counts), numel(t));
end
Ts_log = median(diff(t));                                % logging period (about 10 ms)
x_enc  = dir_sign*counts*2*pi*r/cpr;                     % m
v_enc  = nan(size(t));                                   % centered window of n_win samples
h = floor(n_win/2);
v_enc(1+h:end-h) = (x_enc(1+2*h:end) - x_enc(1:end-2*h)) / (2*h*Ts_log);

%% Constant-speed segments (steady part: last 60 % of each level)
lv = [0.05 0.10 0.20];
fprintf('Logging period %.1f ms, window of v_enc %.0f ms\n\n', 1e3*Ts_log, 1e3*2*h*Ts_log);
fprintf('%8s %6s %14s %14s\n', '|v| [m/s]', 'segm.', 'std v_est', 'std v_enc');
figure('Name', 'Speed fluctuations', 'Color', 'w', 'Position', [100 100 900 750]);
tl = tiledlayout(numel(lv), 1, 'TileSpacing', 'compact', 'Padding', 'compact');
for i = 1:numel(lv)
    % all the segments at +lv and -lv (both halves of the profile)
    on  = abs(abs(v_ref) - lv(i)) < 1e-4;
    i_on  = find(on & ~[false; on(1:end-1)]);
    i_off = find(on & ~[on(2:end); false]);
    s_est = [];  s_enc = [];  P_est = 0;  P_enc = 0;  nP = 0;
    for k = 1:numel(i_on)
        idx = i_on(k):i_off(k);
        idx = idx(max(1, round(0.4*numel(idx))):end);    % steady part only
        idx = idx(~isnan(v_enc(idx)));
        e1 = v(idx) - mean(v(idx));      e2 = v_enc(idx) - mean(v_enc(idx));
        s_est(end+1) = std(e1);          s_enc(end+1) = std(e2);          %#ok<SAGROW>
        % amplitude spectrum (Hann window), averaged over the segments
        n  = 2^nextpow2(numel(idx));
        m  = numel(idx);  w = 0.5*(1 - cos(2*pi*(0:m-1).'/(m-1)));   % Hann window (no toolbox)
        A1 = abs(fft(e1.*w, n))/sum(w)*2;    A2 = abs(fft(e2.*w, n))/sum(w)*2;
        P_est = P_est + A1(1:n/2);           P_enc = P_enc + A2(1:n/2);
        nP = nP + 1;
        f  = (0:n/2-1).'/(n*Ts_log);
    end
    fprintf('%8.2f %6d %11.4f m/s %11.4f m/s\n', lv(i), nP, mean(s_est), mean(s_enc));

    % frequencies of the rotating parts at this speed
    f_pul  = lv(i)/(2*pi*r);                             % pulley = gearbox output shaft
    f_rot  = N_gear*f_pul;                               % motor rotor
    f_belt = lv(i)/p_belt;                               % belt teeth
    nexttile;  hold on;  grid on
    plot(f, P_est/nP, 'Color', c_est, 'LineWidth', 1.0);
    plot(f, P_enc/nP, 'Color', c_enc, 'LineWidth', 1.0);
    fmax = 1/(2*Ts_log);
    for fr = [f_pul 2*f_pul f_rot f_belt]
        if fr < fmax, xline(fr, ':', 'Color', [0.4 0.4 0.4]); end
    end
    xlim([0 fmax]);
    ylabel('amplitude [m/s]');
    title(sprintf('|v| = %.2f m/s: pulley %.2f Hz, rotor %.1f Hz, belt teeth %.0f Hz', ...
          lv(i), f_pul, f_rot, f_belt));
    if i == 1, legend('v_{est} (filter)', sprintf('v_{enc} (encoder, %.0f ms)', 1e3*2*h*Ts_log), 'Location', 'northeast'); end
end
xlabel(tl, 'frequency [Hz]');
title(tl, 'Spectrum of the speed fluctuations at constant speed');