%% pend_params.m  -  Parameters of the inverted pendulum on a cart (simulation, SIL/PIL and board)
%  Run automatically by the models (InitFcn of pend_pil.slx; pend_hw_params.m for the board).
%  No "clear all" in here.
%
%  Creates three structures:
%    par  : NOMINAL parameters of the system (double)  -> controller design
%    psim : parameters of the SIMULATED system (double) -> plant model (can be perturbed)
%    ctl  : everything the controller on the board needs (single)
%  Convention: theta = 0 with the pendulum up, positive towards +x; start from theta = pi (hanging)

%% ===================== PHYSICAL PARAMETERS =====================
% Motor JGB37-520 12 V 1590 rpm: parameters IDENTIFIED on the bench (module motor_identification)
% All referred to the gearbox OUTPUT SHAFT. kt = ke at the output:
% the gearbox losses are included in b_out and Tc_out (no separate N and eta).
% J_out, b_out, Tc_out: maximum-likelihood estimate (output error), results/motor_params_ml.mat
par.Vmax    = 12;            % V
par.Rm      = 4.05;          % Ohm        locked rotor at 2 V
par.L       = 1.0e-3;        % H          NOT identified (assumed value)
par.ke_out  = 0.0701;        % V*s/rad    steady state at 100% duty
par.kt_out  = par.ke_out;    % N*m/A      set equal to ke (not measured separately)
par.J_out   = 8.31e-5;       % kg*m^2     ML (motor + gearbox, measured with the flag on the shaft)
par.b_out   = 1.25e-4;       % N*m*s/rad  ML
par.Tc_out  = 1.42e-3;       % N*m        ML
par.cpr_out = 275.2;         % counts per revolution of the output shaft (counted by hand, 20+30 turns)

% Values assumed earlier (rotor side), for reference:
% Rm = 3.0; L = 1e-3; kt = ke = 0.0088; J = 1e-6; b = 1e-6; Tc = 1.5e-3; N = 7.5; eta = 0.8; cpr = 4*11

% Transmission
par.r    = 40*2e-3/(2*pi);       % m  pitch radius of the pulley (GT2, 40 teeth, 2 mm pitch)
                                 %    checked on the rail with a ruler

% Cart and rail
% Mass translating with the cart (weighed, pendulum excluded):
%   rail carriage (estimate) 35 g, encoder mount + belt clamp 35 g, screws 2 g,
%   pendulum encoder 60 g, coupling on the encoder shaft 7 g,
%   belt 16 g (the whole belt moves with the cart)
m_trans = (35 + 35 + 2 + 60 + 7 + 16)*1e-3;              % kg
% Pulleys (motor and idler, 15 g each), approximated as solid discs of radius
% 12.7 mm: inertia referred to the cart as an equivalent mass J/r^2 (estimate)
J_pulley = 0.5*0.015*0.0127^2;                           % kg*m^2
par.m_c  = m_trans + 2*J_pulley/par.r^2;                 % kg (about 0.170)
par.g    = 9.81;                 % m/s^2
par.Fc   = 3.6;                  % N   Coulomb friction of rail + belt: measured with the estimate of
                                 %     the disturbance d (Kalman filter) in the velocity PI test
                                 %     (cart_bringup): 3.5-3.8 N in the first tests, about uniform
                                 %     along the rail, almost independent of the speed, no clear
                                 %     asymmetry; 2.9-3.4 N (mean 3.14 N) in the repeated test of
                                 %     10/12/2026, possibly because of changes in the setup between
                                 %     the tests (e.g. lubrication). The first value is kept.
                                 %     Sensitivity test (07/12/2026, simulation only): with the
                                 %     simulated FC halved (true_system = 'perturbed', fact.FC = 0.5)
                                 %     the balance goes from theta std 0.135 to 0.067 deg and V rms
                                 %     from 2.34 to 1.00 V, while the swing-up does not change
                                 %     (catch at 2.82 s vs 2.87 s). The limit cycle remains, with a
                                 %     smaller amplitude (about +/-0.5 mm). The balance in simulation
                                 %     may therefore depend on the friction near zero speed, where the
                                 %     value measured with the cart moving may not apply.
                                 %     Figures: docs/images/sim_balance_nominal.png and
                                 %     docs/images/sim_balance_perturbed.png
par.bc   = 0.1;                  % N*s/m viscous friction of the rail (assumed)
par.epsv = 1e-3;                 % m/s width of the tanh of the Coulomb friction
par.x_lim = 0.20;                % m   usable travel about +/-0.266 m from the center: safety limit

% Pendulum: threaded rod + end mass (weighed and measured)
% Distances from the pivot along the rod:
%   threaded rod 300 mm, 23 g: far end at 0.29 m (27.5 cm + 1.5 cm screwed into the end mass)
%   cylindrical end mass 9 g, 3 cm long, between 0.275 and 0.305 m (center at 0.29 m), radius ~5 mm (estimate)
%   M4 nut + washer 1 g at 0.275 m (assumed position, against the end mass)
%   (the coupling, on the pivot, is counted in the cart mass)
m_rod = 0.023;  a_rod = 0.29 - 0.30;  b_rod = 0.29;      % kg, m, m (ends of the rod)
m_end = 0.009;  d_end = 0.29;  L_end = 0.03;  R_end = 0.005;
m_nut = 0.001;  d_nut = 0.275;
par.m_p  = m_rod + m_end + m_nut;                                             % kg (0.033)
par.l    = (m_rod*(a_rod + b_rod)/2 + m_end*d_end + m_nut*d_nut)/par.m_p;     % m  pivot -> center of mass (0.185)
par.Jt_calc = m_rod*(b_rod^3 - a_rod^3)/(3*(b_rod - a_rod)) ...               % kg*m^2 about the pivot,
            + m_end*(d_end^2 + L_end^2/12 + R_end^2/4) + m_nut*d_nut^2;       %        computed (1.46e-3)
% Jt corrected with the free oscillation (pend_free_osc.m, encoder on the pivot, 30/11/2026):
% measured small-amplitude period T0 = 1.0026 s against 0.980 s with the computed value.
% m_p and l are kept and Jt is obtained from the period, so that the ratio m_p*l/Jt (the one
% that matters with the cart driven in velocity) is the measured one. The difference (+4.7%)
% may be due to small inaccuracies in the estimated masses or positions.
par.T0_pend = 1.0026;                                    % s   measured period
par.Jt   = par.m_p*par.g*par.l/(2*pi/par.T0_pend)^2;     % kg*m^2 about the pivot (1.525e-3)
par.J_p  = par.Jt - par.m_p*par.l^2;                     % kg*m^2 about the center of mass
par.La   = 0.308;                % m   length pivot -> tip (drawings and point of application of F_tip)
% Pivot friction: from the decay of the free oscillation, the Coulomb fit
% (Tf about 3.7e-4 N*m) describes the data better than the viscous one; the model however
% has only the viscous term, so the equivalent value of the viscous fit is used
% (zeta about 0.011). In any case the friction is small.
% A Coulomb term on the pivot (smoothed with a tanh) was also tried in the plant model
% (07/12/2026, simulation only): the simulated balance got worse (theta std 0.456 instead of
% 0.135 deg), so the viscous equivalent was kept.
par.b_p  = 2.1e-4;               % N*m*s/rad pivot friction (viscous equivalent, measured)

% Equivalent quantities seen by the cart (from the output shaft to the pulley)
par.M    = par.m_c + par.J_out/par.r^2;
par.Beq  = par.bc  + par.b_out/par.r^2;
par.FC   = par.Fc  + par.Tc_out/par.r;
par.Kf   = par.kt_out/par.r;
par.Kv   = par.ke_out/par.r;

%% ===================== ENCODERS =====================
par.dx_count  = 2*pi*par.r/par.cpr_out;        % m per count, cart side (about 0.29 mm)
par.cpr_pend  = 4*2500;                        % counts per revolution of the pivot (E6B2-CWZ1X 2500 P/R, x4)
par.dth_count = 2*pi/par.cpr_pend;             % rad per count (0.036 degrees)

%% ===================== TIMING =====================
par.Ts    = 2e-4;                % s   controller period (PI and EKF, 5 kHz)
par.N_lqr = 5;                   % -   LQR and swing-up every N_lqr periods (1 kHz)
par.nsub  = 5;                   % -   solver steps per Ts
par.h     = par.Ts/par.nsub;     % s   fixed solver step (ode4) in the main model

%% ===================== SIMULATED SYSTEM: NOMINAL OR PERTURBED =====================
true_system = 'nominal';         % 'nominal' or 'perturbed'
fact.FC = 0.5;  fact.Kf = 1;  fact.Rm = 1;   % perturbed system: cart friction halved
                                             % (sensitivity test, see the note under par.Fc)

psim = par;
switch true_system
    case 'nominal'
        % nothing to change
    case 'perturbed'
        psim.FC = fact.FC*par.FC;
        psim.Kf = fact.Kf*par.Kf;
        psim.Rm = fact.Rm*par.Rm;
    otherwise
        error('true_system must be ''nominal'' or ''perturbed''');
end
psim.z0 = [0; 0; pi; 0; 0];      % initial state [x; xdot; theta; thetadot; i]: pendulum at rest, hanging

% Disturbances: blocks F_ext and F_tip in pend_pil.slx (Step blocks, zero by default)

%% ===================== VELOCITY PI (inner loop) =====================
Mtot = par.M + par.m_p;
A_c  = [0  1              0;
        0 -par.Beq/Mtot   par.Kf/Mtot;
        0 -par.Kv/par.L  -par.Rm/par.L];
B_c  = [0; 0; 1/par.L];
Gv   = minreal(tf(ss(A_c, B_c, [0 1 0], 0)));   % cart velocity / voltage
tau_m  = -1/max(real(pole(Gv)));
Kv0    = dcgain(Gv);
wc_vel = 50;                                    % rad/s (was 100). On the hardware, in balance
                                                % (04/12/2026): RMS voltage from about 4.8 to 2.0 V,
                                                % no saturation, theta std 0.06 degrees. In simulation:
                                                % catch at 2.85 s (was 2.75 s), power 1.41 W.
pi_c.Kp = wc_vel*tau_m/Kv0;
pi_c.Ti = tau_m;
pi_c.Tt = pi_c.Ti;

%% ===================== LQR (reduced model, input v_ref) =====================
tau_v = 1/wc_vel;
mp = par.m_p;  l = par.l;  Jt = par.Jt;  g = par.g;  bp = par.b_p;
A_r = [0  1                    0          0;
       0 -1/tau_v              0          0;
       0  0                    0          1;
       0  mp*l/(Jt*tau_v)      mp*g*l/Jt -bp/Jt];
B_r = [0; 1/tau_v; 0; -mp*l/(Jt*tau_v)];
x_max = 0.05;  v_max = 0.5;  th_max = deg2rad(5);  om_max = 1.0;
vlim  = 1.0;                                     % m/s  limit of v_ref
K_lqr = lqr(A_r, B_r, diag([1/x_max^2, 1/v_max^2, 1/th_max^2, 1/om_max^2]), 1/vlim^2);

% First-order low-pass filter on the LQR velocity reference (in balance only, mode = 1):
% it reduces the fast components of the reference that made the motor go back and forth
% in balance. The swing-up is not affected. f_lqr = Inf disables the filter.
% Hardware (04/12/2026, balance after swing-up): RMS voltage from 2.10 to 1.48 V, v_ref std
% from 0.064 to 0.036 m/s; theta std 0.05-0.08 degrees; swing-up unchanged.
f_lqr = 15;                                      % Hz  cut-off frequency
tau_f = 1/(2*pi*f_lqr);                          % s
a_f   = par.N_lqr*par.Ts/(tau_f + par.N_lqr*par.Ts);   % coefficient of the discrete filter (1 kHz)

%% ===================== EKF =====================
Beq2 = par.Beq + par.Kf*par.Kv/par.Rm;
% Measurement error of theta: not only the quantization of the encoder (about 0.01 degrees),
% but also the unmodelled motions of the pendulum (bending of the rod, compliance of the
% coupling). History (04/12/2026):
%   - quantization only: on the hardware the EKF turned small vibrations of theta into
%     huge forces on the cart, with the motor vibrating at +/-12 V (test 2);
%   - sig_th = 0.2 degrees: vibration solved, pendulum balanced with catch by hand
%     (test 3), but voltage on the motor still noisy (RMS about 4.8 V);
%   - sig_th = 0.5 degrees: to reduce the noise of the estimate that the controller turns
%     into voltage. In simulation: same catch, power 1.35 W.
sig_th = deg2rad(0.5);                                   % rad
Rk   = diag([par.dx_count^2/12, sig_th^2]);
% q_om raised from 1 to 10 (04/12/2026): the unmodelled motions of the pendulum are
% attributed to omega instead of to the force d on the cart. In simulation: same catch,
% power during stabilization from 1.38 to 1.63 W (with q_om = 30: 3.91 W).
% q_om = 3 tried on the hardware: worse (RMS voltage 5.6 V), discarded.
q_v = 0.1;  q_om = 10;  q_d = 1000;
Qk   = diag([0, (q_v*par.Ts)^2, 0, (q_om*par.Ts)^2, (q_d*par.Ts)^2]);
P0   = diag([par.dx_count^2, 1e-2, par.dth_count^2, 1e-2, 2^2]);

%% ===================== SWING-UP =====================
su.a_max  = 3;     su.k_E = 30;   su.k_x = 10;   su.k_v = 3;
su.t_push = 0.1;                                 % s   duration of the initial push
su.th_on  = deg2rad(20);   su.th_off = deg2rad(45);
su.v_return = 0.1;                               % m/s speed of the return to the center after the catch

%% ===================== CONTROLLER STRUCTURE (single) =====================
% All the numbers needed by the code on the board, already computed and in single precision.
Ts_lqr = par.N_lqr*par.Ts;
ctl = struct();
ctl.Ts        = single(par.Ts);
ctl.N_lqr     = uint32(par.N_lqr);
ctl.Ts_lqr    = single(Ts_lqr);
% Encoders
ctl.dx_count  = single(par.dx_count);
ctl.dth_count = single(par.dth_count);
% PI
ctl.Kp        = single(pi_c.Kp);
ctl.Ki_d      = single(pi_c.Kp*par.Ts/pi_c.Ti);  % discrete integral gain (Ts included)
ctl.Ts_Tt     = single(par.Ts/pi_c.Tt);          % anti-windup (back-calculation)
ctl.Vmax      = single(par.Vmax);
% LQR
ctl.K         = single(K_lqr);                   % 1x4
ctl.vlim      = single(vlim);
ctl.a_f       = single(a_f);                     % filter on the LQR velocity reference
% Swing-up
ctl.a_max     = single(su.a_max);
ctl.k_E       = single(su.k_E);
ctl.k_x       = single(su.k_x);
ctl.k_v       = single(su.k_v);
ctl.N_push    = uint32(round(su.t_push/par.Ts));
ctl.th_on     = single(su.th_on);
ctl.th_off    = single(su.th_off);
ctl.dxref_max = single(su.v_return*Ts_lqr);      % maximum step of x_ref per LQR period
% EKF model
ctl.Kf_Rm     = single(par.Kf/par.Rm);
ctl.Beq2      = single(Beq2);
ctl.Mt        = single(par.M + par.m_p);
ctl.Jt        = single(par.Jt);
ctl.ml        = single(par.m_p*par.l);
ctl.g         = single(par.g);
ctl.b_p       = single(par.b_p);
ctl.mgl       = single(par.m_p*par.g*par.l);
ctl.R         = single(diag(Rk));                % 2x1: measurement variances [x; theta]
ctl.Q         = single(Qk);                      % 5x5
ctl.P0        = single(P0);                      % 5x5
ctl.xh0       = single([0; 0; pi; 0; 0]);        % initial estimate: at rest, hanging

fprintf('pend_params: Kp = %.1f V/(m/s), Ti = %.1f ms, K = [%s]\n', ...
        pi_c.Kp, 1e3*pi_c.Ti, num2str(K_lqr, '%8.2f'));
fprintf('             M = %.3f kg, Kf = %.2f N/A, Kv = %.2f V*s/m, dx_count = %.3f mm\n', ...
        par.M, par.Kf, par.Kv, 1e3*par.dx_count);
fprintf('             m_p = %.3f kg, l = %.3f m, Jt = %.3e kg*m^2 (computed %.3e), FC = %.2f N\n', ...
        par.m_p, par.l, par.Jt, par.Jt_calc, par.FC);
fprintf('             LQR filter: f = %g Hz, a_f = %.4f\n', f_lqr, a_f);