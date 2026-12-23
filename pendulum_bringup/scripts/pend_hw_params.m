%% pend_hw_params.m  -  Parameters for pend_hw.slx (pendulum control on the board)
%  Run by the model pend_hw.slx (InitFcn). No "clear all" in here.
%  Runs pend_params.m (pendulum_control): same parameters and same ctl structure used in
%  simulation, SIL and PIL. Only what concerns the hardware is added here.

here = fileparts(mfilename('fullpath'));
run(fullfile(here, '..', '..', 'pendulum_control', 'scripts', 'pend_params.m'));

% Base step of the board model: the blocks of the model (derived from pend_enc_test)
% and the fixed-step size use cp.Ts. It is set equal to the controller period.
cp.Ts = par.Ts;                  % s  (5 kHz)

%% ===================== ENCODER DIRECTIONS (pend_enc_test, 04/12/2026) =====================
% Convention of pend_params: x positive towards the side opposite the motor (positive duty),
% theta = 0 up, positive towards +x, theta = pi with the pendulum hanging.
% Measured: cart towards the motor (-x) -> motor counts increasing;
%           tip of the pendulum towards the motor (-x) -> pendulum counts negative,
%           while the convention requires theta > pi. Both counts must be inverted.
hw.dir_x  = -1;                  % sign of the cart counts
hw.dir_th = -1;                  % sign of the pendulum counts

%% ===================== SAFETY =====================
% Usable travel about +/-0.266 m from the center; par.x_lim = 0.20 m is the control limit.
hw.x_stop   = 0.22;              % m  beyond this |x| the voltage goes to zero (latched)
hw.vbus_min = 6;                 % V  below this value the power supply is considered off

%% ===================== STRUCTURE FOR THE SAFETY CODE (single) =====================
hwc = struct();
hwc.dx_count = single(par.dx_count);
hwc.x_stop   = single(hw.x_stop);
hwc.vbus_min = single(hw.vbus_min);
hwc.Vmax     = single(par.Vmax);

fprintf('pend_hw_params: dir_x = %d, dir_th = %d, x_stop = %.2f m, vbus_min = %g V\n', ...
        hw.dir_x, hw.dir_th, hw.x_stop, hw.vbus_min);