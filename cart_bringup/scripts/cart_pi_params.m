%% cart_pi_params.m  -  Parameters for the test of the cart velocity PI (without pendulum)
%  Run by the model cart_pi_test.slx (InitFcn). No "clear all" in here.
%  The PI is designed with the SAME formula and the SAME bandwidth as pend_params.m
%  (pendulum_control), so the test checks the inner loop of the pendulum controller.
%  Convention: x positive towards the side opposite the motor, as in pendulum_control
%  (positive duty moves the cart in this direction; the encoder counts decrease).
%  Checked in the test of 10/12/2026: with the first positive step the cart moves away
%  from the motor.

%% ===================== PHYSICAL PARAMETERS (as in pend_params.m) =====================
cp.Vmax    = 12;                 % V
cp.Rm      = 4.05;               % Ohm
cp.L       = 1.0e-3;             % H     (not identified)
cp.ke_out  = 0.0701;             % V*s/rad
cp.kt_out  = cp.ke_out;          % N*m/A
cp.J_out   = 8.31e-5;            % kg*m^2   ML
cp.b_out   = 1.25e-4;            % N*m*s/rad ML
cp.Tc_out  = 1.42e-3;            % N*m      ML
cp.cpr_out = 275.2;              % counts per revolution of the output shaft
cp.dir_sign = -1;                % positive duty -> decreasing counts (as in motor_identification)

cp.r       = 40*2e-3/(2*pi);     % m   GT2 pulley, 40 teeth
m_trans    = (35 + 35 + 2 + 60 + 7 + 16)*1e-3;          % kg  weighed cart (with coupling)
J_pulley   = 0.5*0.015*0.0127^2;                         % kg*m^2 (estimate)
cp.m_c     = m_trans + 2*J_pulley/cp.r^2;                % kg
cp.m_p     = 0.033;              % kg  pendulum mass: used ONLY in the PI design,
                                 %     to get the same gains as pend_params.m
cp.Fc      = 3.6;                % N   Coulomb friction of rail + belt, the same value as in
                                 %     pend_params.m (not used by the controller of this test).
                                 %     Estimated with the disturbance d of the filter: 3.5-3.8 N
                                 %     in the first tests (wc_vel = 100 rad/s), 2.9-3.4 N (mean
                                 %     3.14 N) in the test of 10/12/2026 (wc_vel = 50 rad/s). The
                                 %     difference may be due to changes in the setup between the
                                 %     tests, such as the lubrication of the rail.
cp.bc      = 0.1;                % N*s/m (assumed)

% Quantities seen by the cart
cp.M    = cp.m_c + cp.J_out/cp.r^2;
cp.Beq  = cp.bc  + cp.b_out/cp.r^2;
cp.FC   = cp.Fc  + cp.Tc_out/cp.r;
cp.Kf   = cp.kt_out/cp.r;
cp.Kv   = cp.ke_out/cp.r;
cp.dx_count = 2*pi*cp.r/cp.cpr_out;                      % m per count

%% ===================== TIMING =====================
cp.Ts = 2e-4;                    % s  controller period (5 kHz, as for the pendulum)

%% ===================== VELOCITY PI (same formula as pend_params.m) =====================
Mtot = cp.M + cp.m_p;
A_c  = [0  1             0;
        0 -cp.Beq/Mtot   cp.Kf/Mtot;
        0 -cp.Kv/cp.L   -cp.Rm/cp.L];
B_c  = [0; 0; 1/cp.L];
Gv   = minreal(tf(ss(A_c, B_c, [0 1 0], 0)));          % speed / voltage
tau_m  = -1/max(real(pole(Gv)));
Kv0    = dcgain(Gv);
wc_vel = 50;                                            % rad/s, as in pend_params.m (the first
                                                        % tests on the cart were done with 100)
pi_c.Kp = wc_vel*tau_m/Kv0;
pi_c.Ti = tau_m;
pi_c.Tt = pi_c.Ti;

%% ===================== KALMAN FILTER ON [x; v; d] =====================
% Model of the cart without pendulum (L ~ 0):
%   dx/dt = v,   dv/dt = (Kf/Rm*V - Beq2*v - d)/M,   dd/dt = 0 (random walk)
% d is the disturbance force on the cart (Coulomb friction + unmodelled forces).
Beq2 = cp.Beq + cp.Kf*cp.Kv/cp.Rm;
A_kf = [0  1           0;
        0 -Beq2/cp.M  -1/cp.M;
        0  0           0];
B_kf = [0; cp.Kf/cp.Rm/cp.M; 0];
H_kf = [1 0 0];
Phi  = eye(3) + cp.Ts*A_kf;                              % Euler, as in pend_ctrl
Gam  = cp.Ts*B_kf;
q_v = 0.1;  q_d = 1000;                                  % as in pend_params.m
% Comparison test with q_d = 100 (data/cart_pi_test_qd100.mat, scripts/cart_pi_compare.m):
% at constant speed the std of the estimated speed goes from 0.013 to 0.005 m/s at 0.05 m/s,
% about the same as the speed computed directly from the encoder; friction estimate and step
% responses practically unchanged. q_d = 1000 is kept, as in the pendulum controller.
Qk  = diag([0, (q_v*cp.Ts)^2, (q_d*cp.Ts)^2]);
Rk  = cp.dx_count^2/12;                                  % encoder quantization

% Steady-state gain: iteration of the Riccati equation
P = diag([cp.dx_count^2, 1e-2, 2^2]);
K_old = zeros(3,1);
for it = 1:200000
    P  = Phi*P*Phi' + Qk;                                % prediction
    K  = P*H_kf'/(H_kf*P*H_kf' + Rk);                    % gain
    P  = (eye(3) - K*H_kf)*P;                            % update
    if it > 10 && max(abs(K - K_old)./abs(K)) < 1e-9, break, end   % steady-state gain reached
    K_old = K;
end
K_kf = K;

%% ===================== VELOCITY REFERENCE PROFILE =====================
% Symmetric steps: each positive step is followed by an equal negative one,
% so that the cart returns to its starting point. Maximum travel about 0.18 m
% (measured: +/-0.173 m), within the safety limit of 0.22 m.
Tblk   = 0.05;                   % s  time resolution of the levels
T_wait = 15;                     % s  initial wait at zero speed (time to switch the supply on)
lev = [  0.10*ones(1,36), zeros(1,20), -0.10*ones(1,36), zeros(1,20), ...   % 0.10 m/s for 1.8 s
         0.20*ones(1,18), zeros(1,20), -0.20*ones(1,18), zeros(1,20), ...   % 0.20 m/s for 0.9 s
         0.05*ones(1,72), zeros(1,20), -0.05*ones(1,72), zeros(1,20) ];     % 0.05 m/s for 3.6 s
lev = [lev, -lev];               % same steps mirrored: first towards +x, then towards -x
seq_vref = [zeros(1, round(T_wait/Tblk)), lev, 0];      % m/s
T_seq = numel(lev)*Tblk;
T_end = T_wait + T_seq;          % s  end of the profile (the driver is disabled at T_end + 1)

%% ===================== CONTROLLER STRUCTURE (single) =====================
ctlc = struct();
ctlc.Ts       = single(cp.Ts);
ctlc.dx_count = single(cp.dx_count);
ctlc.dir_sign = single(cp.dir_sign);
% Filter
ctlc.Phi      = single(Phi);
ctlc.Gam      = single(Gam);
ctlc.K        = single(K_kf);
% PI
ctlc.Kp       = single(pi_c.Kp);
ctlc.Ki_d     = single(pi_c.Kp*cp.Ts/pi_c.Ti);
ctlc.Ts_Tt    = single(cp.Ts/pi_c.Tt);
ctlc.Vmax     = single(cp.Vmax);
% Safety
ctlc.x_stop   = single(0.22);    % m  if |x| exceeds this value the voltage goes to zero (latched)
ctlc.vbus_min = single(6);       % V  below this value the power supply is considered off

fprintf('cart_pi_params: Kp = %.1f V/(m/s), Ti = %.1f ms, K_kf = [%s]\n', ...
        pi_c.Kp, 1e3*pi_c.Ti, num2str(K_kf.', '%10.4g'));
fprintf('                M = %.3f kg, Kf = %.2f N/A, profile from %g to %g s\n', cp.M, cp.Kf, T_wait, T_end);