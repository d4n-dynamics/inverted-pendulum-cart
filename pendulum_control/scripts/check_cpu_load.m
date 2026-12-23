%% check_cpu_load.m  -  Execution time of the controller on the board (PIL execution profiling)
% The profiling data are produced by a PIL simulation of pend_pil.slx with execution profiling
% enabled (Configuration Parameters -> Code Generation -> Verification -> Measure task execution time).
% Data source, in this order:
%   1. variable executionProfile in the base workspace (right after a PIL simulation);
%   2. out.executionProfile (simulation output);
%   3. file data/pil_execution_profile.mat, saved by this script after a PIL simulation.
% Result (06/12/2026, STM32F411 at 84 MHz, 5 s of swing-up and balance): controller step
% 82.4 us on average and 92.5 us at most, against the 200 us available at 5 kHz
% (CPU utilization 41% on average, 46% at most).

save_profile = true;              % save the profile of a new PIL simulation in data/
open_report  = true;              % also open the Simulink profiling report
save_fig     = true;              % save the figure in docs/images/pil_cpu_time.png

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root      = fileparts(script_dir);                        % pendulum_control folder
dir_dat   = fullfile(root, 'data');
prof_file = fullfile(dir_dat, 'pil_execution_profile.mat');

%% Profiling data
new_data = true;
if evalin('base', 'exist(''executionProfile'', ''var'')')
    executionProfile = evalin('base', 'executionProfile');
elseif evalin('base', 'exist(''out'', ''var'') && isprop(out, ''executionProfile'')')
    executionProfile = evalin('base', 'out.executionProfile');
elseif exist(prof_file, 'file')
    S = load(prof_file, 'executionProfile');  executionProfile = S.executionProfile;
    new_data = false;
    fprintf('Profiling data loaded from data/pil_execution_profile.mat\n');
else
    error(['No profiling data: run a PIL simulation of pend_pil.slx with execution ' ...
           'profiling enabled, or provide data/pil_execution_profile.mat.']);
end
if new_data && save_profile
    if ~exist(dir_dat, 'dir'), mkdir(dir_dat); end
    save(prof_file, 'executionProfile');
    fprintf('Profiling data saved to data/pil_execution_profile.mat\n');
end
ep = executionProfile;

f_timer = 84e6;                                           % Hz, timer frequency (from the profiling report)

%% Section of the controller step (the one called at every sample)
fprintf('Profiled sections:\n');
k_ctl = 0;
for k = 1:numel(ep.Sections)
    fprintf('  %d: %s\n', k, ep.Sections(k).Name);
    if contains(ep.Sections(k).Name, '_step'), k_ctl = k; end
end
if k_ctl == 0, error('Section of the controller step not found: choose it from the list above.'); end
s = ep.Sections(k_ctl);
fprintf('Analysed section: %s\n', s.Name);

%% Statistics
t   = double(s.ExecutionTimeInTicks)/f_timer*1e6;         % us, one value per call
bad = t > 1e4;                                            % artifacts (> 10 ms), excluded
fprintf('Artifacts: %d, at calls %s\n', sum(bad), mat2str(find(bad)));
tv = t(~bad);  ts = sort(tv);
fprintf('Mean %.1f us | median %.1f us | 99%% %.1f us | max %.1f us (period 200 us)\n', ...
        mean(tv), median(tv), ts(ceil(0.99*numel(ts))), max(tv));

n = 1:numel(t);
lqr_step = mod(n-1, 5) == 0 & ~bad;                       % steps with LQR / swing-up (1 kHz)
fprintf('Steps with LQR/swing-up: mean %.1f us | other steps: mean %.1f us\n', ...
        mean(t(lqr_step)), mean(t(~lqr_step & ~bad)));

%% Figure
f = figure('Name', 'Controller execution time', 'Color', 'w');
plot(n(lqr_step), t(lqr_step), '.', 'Color', [0.85 0.33 0.10]); hold on
plot(n(~lqr_step & ~bad), t(~lqr_step & ~bad), '.', 'Color', [0 0.45 0.74]);
yline(mean(t(lqr_step)), '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2);
yline(mean(t(~lqr_step & ~bad)), '-', 'Color', [0 0.45 0.74], 'LineWidth', 1.2);
yline(200, 'r--', 'LineWidth', 1.2);
grid on; ylim([0 210]); xlim([0 numel(t)]);
xlabel('call'); ylabel('execution time [\mus]');
legend(sprintf('steps with LQR / swing-up (1 kHz), mean %.1f \\mus', mean(t(lqr_step))), ...
       sprintf('other steps, mean %.1f \\mus', mean(t(~lqr_step & ~bad))), ...
       '', '', 'sample period (200 \mus)', 'Location', 'northeast');
title(sprintf('Controller execution time on the STM32F411 (PIL): mean %.1f \\mus, max %.1f \\mus', ...
      mean(tv), max(tv)));

if save_fig
    dir_img = fullfile(root, 'docs', 'images');
    if ~exist(dir_img, 'dir'), mkdir(dir_img); end
    exportgraphics(f, fullfile(dir_img, 'pil_cpu_time.png'), 'Resolution', 150);
    fprintf('Figure saved to docs/images/pil_cpu_time.png\n');
end

%% Simulink profiling report
if open_report
    report(executionProfile);
end