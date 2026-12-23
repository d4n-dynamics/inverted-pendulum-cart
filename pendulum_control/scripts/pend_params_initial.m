%% pend_params_initial.m  -  INITIAL parameters of the inverted pendulum on a cart (historical version)
%  First version of the parameters, used for the design of the controllers in simulation and for
%  the SIL/PIL tests, BEFORE the identification of the real system:
%    - motor: first EKF estimate of the bench identification (13/11/2026), later replaced by the
%      maximum-likelihood estimate (motor_identification);
%    - transmission, cart, pendulum and encoder: ASSUMED values (uniform rod 0.5 m, 0.1 kg,
%      30-tooth pulley, 600 P/R pendulum encoder), later replaced by the measured ones.
%  Kept for reference only: it is NOT used by the models and it is NOT compatible with the current
%  controller (for example it lacks ctl.a_f). The current parameters are in pend_params.m.
%
%  Creates three structures:
%    par  : NOMINAL parameters of the system (double)  -> controller design
%    psim : parameters of the SIMULATED system (double) -> plant model (can be perturbed)
%    ctl  : everything the controller on the board needs (single)
%  Convention: theta = 0 with the pendulum up, positive towards +x; start from theta = pi (hanging)

%% ===================== PHYSICAL PARAMETERS =====================
% Motor JGB37-520 12 V 1590 rpm: parameters IDENTIFIED on the bench (13/11/2026)
% All referred to the gearbox OUTPUT SHAFT. kt = ke at the output:
% the gearbox losses are included in b_out and Tc_out (no separate N and eta).
par.Vmax    = 12;            % V
par.Rm      = 4.05;          % Ohm        locked rotor at 2 V
par.L       = 1.0e-3;        % H          NOT identified (not observable with Ts = 5 ms)
par.ke_out  = 0.0701;        % V*s/rad    steady state at 100% duty
par.kt_out  = par.ke_out;    % N*m/A      (uncertainty about 20%, see the report)
par.J_out   = 7.93e-5;       % kg*m^2     EKF (motor + gearbox, no load)
par.b_out   = 9.79e-5;       % N*m*s/rad  EKF
par.Tc_out  = 1.98e-3;       % N*m        EKF
par.cpr_out = 275.2;         % counts per revolution of the output shaft (counted by hand, 20+30 turns)

% Values assumed earlier (rotor side), for reference:
% Rm = 3.0; L = 1e-3; kt = ke = 0.0088; J = 1e-6; b = 1e-6; Tc = 1.5e-3; N = 7.5; eta = 0.8; cpr = 4*11

% Transmission
par.r    = 30*2e-3/(2*pi);       % m  pitch radius of the pulley (30 teeth, 2 mm pitch)

% Cart and rail (assumed values, to be identified on the assembled system)
par.m_c  = 0.5;                  % kg
par.g    = 9.81;                 % m/s^2
par.mu   = 0.05;                 % -   friction coefficient of the rail
par.Fc   = par.mu*par.m_c*par.g; % N
par.bc   = 0.1;                  % N*s/m
par.epsv = 1e-3;                 % m/s width of the tanh of the Coulomb friction

% Pendulum: uniform rod
par.La   = 0.5;                  % m
par.m_p  = 0.1;                  % kg
par.l    = par.La/2;             % m        pivot -> center of mass
par.J_p  = par.m_p*par.La^2/12;  % kg*m^2   about the center of mass
par.b_p  = 1e-4;                 % N*m*s/rad
par.Jt   = par.J_p + par.m_p*par.l^2;   % kg*m^2 about the pivot

% Equivalent quantities seen by the cart (from the output shaft to the pulley)
par.M    = par.m_c + par.J_out/par.r^2;
par.Beq  = par.bc  + par.b_out/par.r^2;
par.FC   = par.Fc  + par.Tc_out/par.r;
par.Kf   = par.kt_out/par.r;
par.Kv   = par.ke_out/par.r;

%% ===================== ENCODERS =====================
par.dx_count  = 2*pi*par.r/par.cpr_out;        % m per count, cart side (about 0.22 mm)
par.cpr_pend  = 4*600;                         % counts per revolution of the pendulum pivot
par.dth_count = 2*pi/par.cpr_pend;             % rad per count (0.15 degrees)

%% ===================== TIMING =====================
par.Ts    = 2e-4;                % s   controller period (PI and EKF, 5 kHz)
par.N_lqr = 5;                   % -   LQR and swing-up every N_lqr periods (1 kHz)
par.nsub  = 5;                   % -   solver steps per Ts
par.h     = par.Ts/par.nsub;     % s   fixed solver step (ode4) in the main model

%% ===================== SIMULATED SYSTEM: NOMINAL OR PERTURBED =====================
true_system = 'nominal';         % 'nominal' or 'perturbed'
fact.FC = 3;  fact.Kf = 1;  fact.Rm = 1;   % factors applied to the simulated system
                                           % suggested: try also fact.Kf = 0.8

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

% Disturbances (as in the original script: after the catch)
psim.dist.Fext_amp  = 2.0;   psim.dist.Fext_t  = [9 10];    % N, s   (+ then -), duration 0.1 s
psim.dist.Fp_amp    = 0.2;   psim.dist.Fp_t    = [11 12.5]; % N, s   (+ then -), duration 0.1 s
psim.dist.duration  = 0.1;                                   % s

%% ===================== VELOCITY PI (inner loop) =====================
Mtot = par.M + par.m_p;
A_c  = [0  1              0;
        0 -par.Beq/Mtot   par.Kf/Mtot;
        0 -par.Kv/par.L  -par.Rm/par.L];
B_c  = [0; 0; 1/par.L];
Gv   = minreal(tf(ss(A_c, B_c, [0 1 0], 0)));   % cart velocity / voltage
tau_m  = -1/max(real(pole(Gv)));
Kv0    = dcgain(Gv);
wc_vel = 100;                                   % rad/s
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

%% ===================== EKF =====================
Beq2 = par.Beq + par.Kf*par.Kv/par.Rm;
Rk   = diag([par.dx_count^2/12, par.dth_count^2/12]);
q_v = 0.1;  q_om = 1;  q_d = 1000;
Qk   = diag([0, (q_v*par.Ts)^2, 0, (q_om*par.Ts)^2, (q_d*par.Ts)^2]);
P0   = diag([par.dx_count^2, 1e-2, par.dth_count^2, 1e-2, 2^2]);

%% ===================== SWING-UP =====================
su.a_max  = 5;     su.k_E = 30;   su.k_x = 4;   su.k_v = 3;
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

fprintf('pend_params_initial: Kp = %.1f V/(m/s), Ti = %.1f ms, K = [%s]\n', ...
        pi_c.Kp, 1e3*pi_c.Ti, num2str(K_lqr, '%8.2f'));
fprintf('                     M = %.3f kg, Kf = %.2f N/A, Kv = %.2f V*s/m, dx_count = %.3f mm\n', ...
        par.M, par.Kf, par.Kv, 1e3*par.dx_count);