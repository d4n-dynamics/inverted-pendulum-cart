%% Motor characterization - JGB37-520 12 V 1590 rpm
% Bench tests on the motor test rig (STM32 + BTS7960, Ts = 5 ms, 12.0 V bench supply).
% Run one section at a time (Ctrl+Enter). Sections marked [live] read the last
% run from the Simulink Data Inspector and must be run right after the test.
% All quantities refer to the gearbox OUTPUT shaft.

%% Encoder resolution
cpr = 275.2;         % counts per output-shaft revolution (x4 decoding)
                     % weighted mean of hand-turned tests: 274.55 (20 rev) and 275.67 (30 rev)

%% [live] Steady-state speed of the last run
runIDs = Simulink.sdi.getAllRunIDs;
r = Simulink.sdi.getRun(runIDs(end));
for k = 1:r.SignalCount
    s = r.getSignalByIndex(k);
    if strcmp(s.Name, 'counts'), ts = s.Values; end
end
t = ts.Time;  c = double(squeeze(ts.Data));

idx = t >= 18 & t <= 20;                        % steady-state window (after the rate-limiter ramp)
p   = polyfit(t(idx), c(idx), 1);               % slope = counts/s
rpm = abs(p(1)) / cpr * 60

%% Static characteristic: duty -> speed
% Tests of 12/11/2026, mean speed between 18 and 20 s
d        = [30      50      75      100];     % duty [%]
w        = [440.76  738.55  1140.6  1498.4];  % output-shaft speed [rpm]
i_supply = [0.081   0.138   0.212   0.260];   % supply current read on the bench supply [A]
i_motor  = i_supply ./ (d/100);               % estimated motor current [A] (equal to i_supply at 100%)

p = polyfit(d, w, 1);
fprintf('Fit: speed = %.2f * duty %+.1f rpm\n', p(1), p(2));
fprintf('Zero crossing at duty = %.1f %%\n', -p(2)/p(1));
fprintf('Residuals [rpm]: %s\n', mat2str(round(w - polyval(p, d), 1)));
fprintf('Estimated motor current [A]: %s\n', mat2str(round(i_motor, 3)));

dd = 0:100;
figure
subplot(1,2,1)
plot(d, w, 'o', dd, polyval(p, dd), '-'); grid on
xlabel('Duty [%]'); ylabel('Output-shaft speed [rpm]')
legend('measured', 'linear fit', 'Location', 'northwest')
title('Static characteristic')
subplot(1,2,2)
plot(w, i_motor, 'o-'); grid on
xlabel('Speed [rpm]'); ylabel('Estimated motor current [A]')
title('No-load current')

%% [live] Time constant from a step response (rate limiter disabled)
runIDs = Simulink.sdi.getAllRunIDs;
r = Simulink.sdi.getRun(runIDs(end));
for k = 1:r.SignalCount
    s = r.getSignalByIndex(k);
    if strcmp(s.Name, 'counts'), ts = s.Values; end
end
t = ts.Time;  c = double(squeeze(ts.Data));
Ts = median(diff(t));

w  = [0; diff(c) ./ diff(t)] / cpr * 2*pi;      % output-shaft speed [rad/s]
w  = abs(w);                                    % direction is irrelevant for tau

w_ss = mean(w(t >= 18 & t <= 20));              % steady-state speed
idx_step = find(t >= 15);                       % step applied at 15 s
k63 = idx_step(find(w(idx_step) >= 0.632*w_ss, 1));
tau = t(k63) - 15;

fprintf('Steady-state speed: %.2f rad/s (%.1f rpm)\n', w_ss, w_ss*60/(2*pi));
fprintf('Time constant: %.3f s (%d samples of %.0f ms)\n', tau, round(tau/Ts), Ts*1000);

figure; plot(t, w, '.-'); grid on; xlim([14.8 16]);
xline(15, 'k--'); yline(0.632*w_ss, 'r--', '63%');
xlabel('t [s]'); ylabel('\omega [rad/s]'); title('Step response')

%% [live] Sampling period check
fprintf('Sample period min/max: %.4f / %.4f s\n', min(diff(t)), max(diff(t)));

%% Measured time constants (step responses, Ts = 5 ms)
% Tests of 12-13/11/2026 (supply limit 2 A; at 50% also checked with 5 A: same result)
d_tau    = [30     50     75      100];      % step amplitude [% duty]
w_tau    = [46.54  77.71  117.72  153.91];   % steady-state speed [rad/s]
tau_meas = [0.070  0.065  0.070   0.070];    % time constant [s] (resolution: 1 sample = 5 ms)

tau_mean = mean(tau_meas);
fprintf('Mean tau = %.3f s  ->  a = 1/tau = %.1f 1/s\n', tau_mean, 1/tau_mean);

figure; plot(d_tau, tau_meas*1000, 'o-'); grid on
ylim([0 100]); xlabel('Step amplitude [% duty]'); ylabel('\tau [ms]')
title('Time constant vs step amplitude')

%% Armature resistance R (locked-rotor test, 13/11/2026)
% Motor connected directly to the supply, shaft held still,
% voltage measured at the motor terminals, current from the supply display.
V_1V = [0.98  0.98  0.99  0.98  0.99  0.98  0.99];          % tests at 1 V [V]
I_1V = [0.250 0.249 0.230 0.230 0.233 0.235 0.220];         % [A]
V_2V = [1.96  1.97  1.96  1.97];                            % tests at 2 V [V]
I_2V = [0.50  0.48  0.49  0.47];                            % [A]

R_1V = V_1V ./ I_1V;
R_2V = V_2V ./ I_2V;
fprintf('R at 1 V: mean %.2f ohm, std %.2f ohm (min %.2f, max %.2f)\n', ...
        mean(R_1V), std(R_1V), min(R_1V), max(R_1V));
fprintf('R at 2 V: mean %.2f ohm, std %.2f ohm (min %.2f, max %.2f)\n', ...
        mean(R_2V), std(R_2V), min(R_2V), max(R_2V));

R = mean(R_2V);          % adopted value: 2 V tests (less affected by brush contact)
fprintf('Adopted R = %.2f ohm  ->  stall current at 12 V about %.2f A\n', R, 12/R);

%% [live] Back-EMF constant ke from a steady-state run at 100% duty
% Run right after a 100% test. Enter the supply current read between 18 and 20 s.
i_100 = 0.300;           % [A]

runIDs = Simulink.sdi.getAllRunIDs;
r = Simulink.sdi.getRun(runIDs(end));
for k = 1:r.SignalCount
    s = r.getSignalByIndex(k);
    switch lower(s.Name)
        case 'counts', tsC = s.Values;
        case 'vbus',   tsV = s.Values;
    end
end
tC = tsC.Time;  c = double(squeeze(tsC.Data));
tV = tsV.Time;  v = double(squeeze(tsV.Data));

idx  = tC >= 18 & tC <= 20;
pc   = polyfit(tC(idx), c(idx), 1);
w100 = abs(pc(1)) / cpr * 2*pi;                 % output-shaft speed [rad/s]
V100 = mean(v(tV >= 18 & tV <= 20));            % supply voltage [V]

ke = (V100 - R*i_100) / w100;                   % [V*s/rad]
fprintf('V = %.3f V, i = %.3f A, w = %.2f rad/s (%.1f rpm)\n', V100, i_100, w100, w100*60/(2*pi));
fprintf('ke (output shaft) = %.4f V*s/rad  (kt = ke = %.4f N*m/A)\n', ke, ke);