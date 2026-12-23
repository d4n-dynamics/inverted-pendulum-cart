%% Duty-cycle sequence for system identification
% Motor: JGB37-520 12 V 1590 rpm (measured mechanical time constant about 65-70 ms)
%
% The sequence is saved to firmware/seq_id.mat, loaded by the Simulink model
% (InitFcn) and played back by a Repeating Sequence Stair block.

clear; clc

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root   = fileparts(script_dir);                  % motor_identification folder
dir_fw = fullfile(root, 'firmware');

%% Parameters
seed   = 1;                     % random seed: same seed = same sequence
                                % seed = 1 -> identification sequence
                                % seed = 2 -> cross-validation sequence
rng(seed)

Tblk   = 0.05;                  % time resolution of the levels [s]
T_wait = 15;                    % initial zero-duty wait [s] (time to switch the supply on)
T_seq  = 60;                    % duration of the excitation [s]

dur_min = 0.2;                  % minimum level duration [s] (about 3 tau)
dur_max = 1.0;                  % maximum level duration [s] (about 15 tau)
amp_min = 20;                   % minimum absolute amplitude [%]
amp_max = 80;                   % maximum absolute amplitude [%]
p_zero  = 0.15;                 % probability of a zero level (pause)

%% Level generation
nblk  = round(T_seq/Tblk);
n_min = round(dur_min/Tblk);
n_max = round(dur_max/Tblk);

lev = [];
while numel(lev) < nblk
    dur = randi([n_min n_max]);                             % duration in Tblk blocks
    if rand < p_zero
        level = 0;                                          % pause
    else
        level = sign(rand - 0.5) * (amp_min + (amp_max - amp_min)*rand);   % +/-(20..80) %
    end
    lev = [lev, level*ones(1, dur)];
end
lev = lev(1:nblk);

seq_duty = [zeros(1, round(T_wait/Tblk)), lev, 0];         % initial zeros + excitation + final zero
T_end    = T_wait + T_seq;                                  % end of the excitation [s]

%% Statistics and save
fprintf('Total duration: %.1f s (excitation ends at %.1f s)\n', numel(seq_duty)*Tblk, T_end);
fprintf('Positive levels: %.0f %% of time, negative: %.0f %%, zero: %.0f %%\n', ...
        100*mean(lev > 0), 100*mean(lev < 0), 100*mean(lev == 0));
fprintf('Direction changes: %d\n', sum(diff(sign(lev(lev ~= 0))) ~= 0));

save(fullfile(dir_fw, 'seq_id.mat'), 'seq_duty', 'Tblk', 'T_wait', 'T_seq', 'T_end', 'seed');
fprintf('Sequence (seed %d) saved to firmware/seq_id.mat\n', seed);

%% Plot
t_seq = (0:numel(seq_duty)-1) * Tblk;
figure
stairs(t_seq, seq_duty); grid on
xline(T_wait, 'k--', 'start'); xline(T_end, 'k--', 'end');
xlabel('t [s]'); ylabel('duty [%]')
title(sprintf('Identification duty sequence (seed %d)', seed))