%% corner_balance_model.m
% Two-axis (vertex/corner-balancing) reaction wheel model for THREE
% SPEED-CONTROLLED wheels, discrete MIMO LQR design, and a feasibility check
% against the limits the motor characterization actually measured.
%
% This is the sequel to edge_balance_model.m, which balanced the real cube for
% ~30 minutes on 2026-09-05. Read that one first: every modelling decision here
% is inherited from it, and the ONLY genuinely new content is geometry.
%
% Why this differs from the paper (balanced_cube.pdf):
%   The paper's input is armature VOLTAGE, which produces torque directly.
%   The Nidec's internal driver regulates SPEED, so the commandable input is a
%   wheel speed setpoint, and the driver's first-order lag T sits between the
%   command and the actual wheel speed. Feeding a torque-input controller to a
%   speed-controlled wheel is the usual reason these builds never balance.
%
% THE CENTRAL RESULT of this file, and the reason it is short:
%
%   corner plant == edge plant, with a 2x3 projection matrix P inserted.
%
%       theta'' = a21*sin_c(theta)*theta - (k/T)*P*(u - w)
%       w'      = (u - w)/T
%
%   where theta = [theta1; theta2] are the two tilt DOF, w and u are the three
%   wheel speeds and speed commands, and P projects each wheel's spin axis onto
%   the tilt plane. Set P = 1 and you have edge_balance_model.m back, exactly.
%
% States x = [theta1; theta2; theta1'; theta2'; w1; w2; w3]   (7)
% Input  u = [u1; u2; u3]  commanded wheel speeds [rad/s]     (3)
%
% EXPECTED OUTPUT (cross-checked in numpy against these exact equations on
% 2026-09-14, before this file had ever been run in MATLAB). If your run
% disagrees with these, something in the PARAMETERS block has changed:
%
%   a21 = 60.94,  k = 0.00429,  J = 0.02003,  authority 1.414 .. 1.633
%   controllable, rank 7
%   closed-loop max|z| = 0.9905     <- the SAME margin the edge build ran at
%   recovery envelope 2.50 - 2.75 deg,  static hold 3.16 - 3.65 deg
%   tip rate absorbable 1.92 rad/s single axis, 1.36 rad/s split across both
%   2 deg sim: recovers, peak wheel 82 rad/s (26% of max) - but peak COMMAND
%     hits the 316 rad/s rail, so the loop is briefly bang-bang on the way in.
%     Same behaviour the edge build shows, and it balanced anyway; it is the
%     first thing to revisit if the real cube proves twitchy.
%
% The gain matrix has a structure worth checking as a wiring test: row 3
% (wheel Z) must come out with EXACTLY ZERO gain on theta1 and theta1', and
% rows 1 and 2 must be mirror images in the theta1 columns. That is not a
% coincidence to be tuned away - ez is perpendicular to xp, so wheel Z
% physically cannot torque about the first tilt axis. If that zero is missing,
% P is wrong.
%
% Yaw (rotation about the vertical body diagonal) is deliberately NOT a state.
% Gravity does not act on it, so it is a pure integrator rather than an
% unstable mode - it cannot tip the cube over. It is not ignored either: see
% the YAW section, which shows it is slaved to the COMMON-MODE wheel speed and
% is therefore already regulated by the wheel-speed terms in Q.

clear; clc;

%% ================= PARAMETERS TO MEASURE =================
% All MEASURED on the assembled cube unless marked. Same numbers as
% edge_balance_model.m - nothing here is a placeholder.

m   = 0.945;      % total mass [kg]                          <- scale
s   = 0.152;      % cube side [m]                            <- calipers
g   = 9.81;

I2  = 8.593e-05;  % wheel spin inertia [kg m^2]              <- fitted k=I2/J

% --- from fit_motor_characterization.m ---
T         = 0.572;  % wheel speed-loop time constant [s]     <- 58 step fits
w_max     = 316.5;  % max wheel speed [rad/s]                <- highest w_ss
spd_slope = 3.3995; % effort% -> rad/s  (R^2 = 0.9983)
spd_icept = -0.572;

% --- from the EDGE build, which is how the body inertia is known ---
% a21_edge was fitted from 5 release-and-fall runs (mean 69.0, sd 6.2,
% R^2 0.93 pooled). Deriving the inertia from it rather than from CAD keeps
% this model anchored to the cube that actually balanced.
a21_edge_fitted = 68.4;   % 1/s^2

fs = 200;           % control loop rate [Hz] (match orientation_task)
Ts = 1/fs;

% Per-axis motor parameters. All three wheels act through one gain matrix, so
% a mismatch would show up as a persistent tilt the controller cannot explain.
% 3-axis characterization 2026-09-21 (cubli_firmware/motor_char_3axis.log):
%   X: w = 3.421*effort - 2.1   w_max 314.2   T 0.550 s
%   Y: w = 3.384*effort - 1.8   w_max 314.2   T 0.575 s
%   Z: w = 3.400*effort - 1.7   w_max 314.2   T 0.580 s
% Slopes within 1.1%, w_max identical, T within 1 sd of each other (sd ~0.036).
% The original Y motor was intrinsically ~20% weak (the deficit followed the
% motor across harnesses) and was replaced 2026-08-18; this run confirms the
% replacement holds. So the wheels really are identical and 1.0 is measured,
% not assumed.
wheel_scale = [1.0, 1.0, 1.0];   % [X Y Z] relative speed capability

%% ================= GEOMETRY =================
% Balanced on a vertex, the body diagonal d = (1,1,1)/sqrt(3) points UP.
% Build a right-handed pivot frame on it: zp is vertical, xp and yp span the
% tilt plane. (Verified: xp x yp = zp.)
zp = [1; 1; 1]/sqrt(3);
xp = [1; -1; 0]/sqrt(2);
yp = [1; 1; -2]/sqrt(6);

% Pivot-to-CoM distances. The vertex sits half a body diagonal from the
% centre; the edge sits s/sqrt(2) away.
l_edge = s/sqrt(2);
l_vtx  = s*sqrt(3)/2;

% Body inertia about the CoM, BACK-DERIVED from the fitted edge plant:
%   a21_edge = m*g*l_edge / (I_cm + m*l_edge^2)
% This is a measurement, not an assumption about mass distribution.
J_edge = m*g*l_edge / a21_edge_fitted;
I_cm   = J_edge - m*l_edge^2;

% Cross-check against a uniform cube. A cube's inertia tensor about its centre
% is ISOTROPIC (m*s^2/6 about EVERY axis through the centre), which is the
% property that makes the edge -> vertex translation exact instead of a guess.
I_cm_uniform = m*s^2/6;

fprintf('================ GEOMETRY ================\n');
fprintf('  I_cm from the fitted edge plant : %.6f kg m^2\n', I_cm);
fprintf('  I_cm for a uniform cube (m s^2/6): %.6f kg m^2  (%+.1f%%)\n', ...
    I_cm_uniform, 100*(I_cm_uniform-I_cm)/I_cm);
if abs(I_cm_uniform - I_cm)/I_cm > 0.10
    fprintf(2, ['  CAUTION: those disagree by >10%%. The cube is not behaving\n' ...
        '  like a uniform solid, so the vertex numbers below inherit that error.\n']);
else
    fprintf('  -> agree, so the same geometry can be trusted for the vertex.\n');
end

% Inertia about a HORIZONTAL axis through the vertex: isotropic I_cm plus the
% parallel-axis term. Identical for both tilt axes (that is the isotropy), so
% the two tilt DOF are dynamically identical - no "strong" and "weak" axis.
J   = I_cm + m*l_vtx^2;
k   = I2/J;                 % same definition as the edge model
a21 = m*g*l_vtx/J;

% Inertia about the VERTICAL diagonal: the CoM is ON that axis, so there is no
% parallel-axis term at all and yaw inertia is ~5x smaller than tilt inertia.
% That is why a little common-mode wheel speed spins the cube so effectively.
J_yaw = I_cm;

fprintf('  l_vtx = %.4f m (vs edge %.4f)   J = %.5f kg m^2 (vs edge %.5f)\n', ...
    l_vtx, l_edge, J, J_edge);
fprintf('  k = I2/J = %.5f     a21 = %.2f 1/s^2  (edge was %.1f)\n', ...
    k, a21, a21_edge_fitted);
fprintf('  J_yaw = %.6f kg m^2 (%.1fx smaller than tilt inertia)\n\n', ...
    J_yaw, J/J_yaw);

%% ================= WHEEL PROJECTION =================
% Each wheel spins about a BODY axis (ex, ey, ez). Only the component of a
% wheel axis perpendicular to the vertical diagonal produces TILTING torque;
% the parallel component produces yaw, which gravity does not act on.
%
% P(:,i) is wheel i's spin axis expressed in the tilt plane.
E = eye(3);                       % ex, ey, ez as columns
P = [xp'; yp'] * E;               % 2x3

% Each wheel axis sits acos(1/sqrt(3)) = 54.7 deg off vertical, so sqrt(2/3) =
% 0.816 of each wheel's torque is useful. Three of them cooperating beat ONE
% perfectly-aligned wheel (the edge case) by the factor below.
dirs = linspace(0, pi, 721);
auth = arrayfun(@(p) sum(abs(P' * [cos(p); sin(p)])), dirs);
[auth_min, i_min] = min(auth);
auth_max = max(auth);

fprintf('================ ACTUATION ================\n');
fprintf('  wheel axis off vertical: %.1f deg, useful fraction %.4f\n', ...
    acosd(1/sqrt(3)), sqrt(2/3));
fprintf('  three wheels per tilt axis: %.3f (worst direction) to %.3f (best)\n', ...
    auth_min, auth_max);
fprintf('  edge, one aligned wheel   : 1.000\n');
fprintf('  -> the vertex has MORE torque per tilt axis than the edge.\n\n');

%% ================= CONTINUOUS MODEL =================
% theta'' = a21*theta - (k/T)*P*(u - w)      body, reacting against 3 wheels
% w'      = (u - w)/T                        each driver's own speed loop
Z22 = zeros(2); Z23 = zeros(2,3); Z32 = zeros(3,2);

A = [ Z22          eye(2)   Z23
      a21*eye(2)   Z22      (k/T)*P
      Z32          Z32      -(1/T)*eye(3) ];

B = [ Z23
      -(k/T)*P
      (1/T)*eye(3) ];

% Per-wheel capability scaling, if Y stays slow.
B(:,1:3) = B(:,1:3) .* wheel_scale;

nx = size(A,1); nu = size(B,2);
C = eye(nx); D = zeros(nx,nu);

fprintf('================ PLANT ================\n');
fprintf('  %d states, %d inputs\n', nx, nu);
fprintf('  open-loop poles: %s\n', mat2str(round(eig(A)',3)));

if rank(ctrb(A,B)) < nx
    error(['Model is NOT controllable (rank %d of %d) -- check parameters.\n' ...
           'The tilt DOF are reached only through P, so this fails if P has\n' ...
           'lost rank, i.e. if the wheel axes were entered wrongly.'], ...
           rank(ctrb(A,B)), nx);
end
fprintf('  controllable (rank %d).\n', nx);

%% ================= AUTHORITY / BANDWIDTH SANITY CHECK =================
% The cube falls with time constant 1/sqrt(a21). The wheel's speed loop can
% only react at 1/T. If the speed loop is not clearly faster than the fall, no
% choice of gains will balance it -- a hardware conclusion, not a tuning one.
fall_rate = sqrt(a21);
loop_rate = 1/T;
fprintf('\n  fall rate sqrt(a21) = %.2f rad/s   speed-loop 1/T = %.2f rad/s   ratio = %.2f\n', ...
    fall_rate, loop_rate, loop_rate/fall_rate);
fprintf('  (edge was %.2f rad/s -- the vertex falls SLOWER, because inertia\n', ...
    sqrt(a21_edge_fitted));
fprintf('   grows faster than the gravity moment arm does.)\n');

% Steady tilt the wheels can hold before saturating: a21*theta = (k/T)*proj*w_max
theta_hold_lo = (k/T)*auth_min*w_max/a21;
theta_hold_hi = (k/T)*auth_max*w_max/a21;
theta_hold_edge = (I2/J_edge/T)*w_max/a21_edge_fitted;
fprintf('\n  STATIC HOLD LIMIT (max tilt holdable to w_max = %.0f rad/s):\n', w_max);
fprintf('    vertex: %.2f - %.2f deg  (direction dependent)\n', ...
    rad2deg(theta_hold_lo), rad2deg(theta_hold_hi));
fprintf('    edge  : %.2f deg  <- measured behaviour matched this closely\n', ...
    rad2deg(theta_hold_edge));

%% ================= YAW =================
% Yaw is left out of the state vector on purpose. With a near-frictionless
% point contact, angular momentum about the vertical is CONSERVED, so the
% cube's yaw rate is slaved to the common-mode wheel speed:
%
%     J_yaw*psi' + I2*sum(w_i)/sqrt(3) = const
%
% Two consequences worth knowing before flashing anything:
%
%   1. The null space of P is exactly (1,1,1)/sqrt(3) -- spinning all three
%      wheels together makes PURE YAW and zero tilt torque. So the controller
%      has a free direction it can wander in without gravity ever correcting it.
%   2. J_yaw is ~5x smaller than the tilt inertia, so that wander is fast.
%
% Penalising wheel speed in Q is therefore not just anti-windup housekeeping
% as it was on the edge -- it is what stops the cube spinning on its point.
ns = null(P);
yaw_per_wheel = I2*sqrt(3)/J_yaw;   % rad/s of yaw per rad/s of COMMON-MODE wheel

fprintf('\n================ YAW ================\n');
fprintf('  null(P) = %s  (equal wheel speeds => pure yaw)\n', ...
    mat2str(round(ns'/max(abs(ns)),3)));
fprintf('  residual tilt torque from that direction: %.2e (zero)\n', ...
    max(abs(P*ns)));
fprintf('  yaw rate per rad/s of common-mode wheel speed: %.4f\n', yaw_per_wheel);
fprintf('  -> all three wheels parked at %.0f rad/s spins the cube at %.0f deg/s.\n', ...
    50, rad2deg(50*yaw_per_wheel));
fprintf('  Keep the wheel-speed weights in Q honest or the cube pirouettes.\n');

%% ================= DISCRETE LQR =================
sysd = c2d(ss(A,B,C,D), Ts, 'zoh');
Ad = sysd.A; Bd = sysd.B;

% Weights generalised straight from the edge design that worked:
%   edge: Q = diag([500, 10, 0.02]),  R = 0.1
% Both tilt DOF get the edge's tilt weights (they are dynamically identical),
% and each wheel gets the edge's wheel weight. Start here, then tune R.
q_theta = 500;    % per tilt angle
q_rate  = 10;     % per tilt rate
q_wheel = 0.02;   % per wheel speed  <- also what regulates YAW, see above
R_scale = 0.1;

Q = diag([q_theta q_theta, q_rate q_rate, q_wheel q_wheel q_wheel]);
R = R_scale*eye(nu);

[Kd,~,~] = dlqr(Ad, Bd, Q, R);

fprintf('\n================ DISCRETE LQR @ %d Hz ================\n', fs);
fprintf('  K (3x7), rows = [u1 u2 u3], cols = [th1 th2 th1'' th2'' w1 w2 w3]:\n');
for i = 1:nu
    fprintf('    [ %10.2f %10.2f %10.2f %10.2f %8.4f %8.4f %8.4f ]\n', Kd(i,:));
end
cl = eig(Ad - Bd*Kd);
fprintf('  closed-loop max|z| = %.4f  (< 1 => stable)\n', max(abs(cl)));
if any(abs(cl) >= 1), fprintf(2,'  UNSTABLE discrete closed loop.\n'); end

%% ================= NONLINEAR CLOSED-LOOP SIM =================
% ZOH control at Ts, RK4 on the nonlinear plant between updates, with every
% speed command saturated to what the motor can actually reach.
%
% The only nonlinearity carried is gravity, exactly as in the edge model. In
% 2-D the exact gravity torque is a21*(sin(phi)/phi)*theta with phi = |theta|:
% the natural generalisation of the edge's a21*sin(theta), and equal to
% a21*theta to first order, so the Jacobian at the origin IS A.
%
% Since sin(phi)/phi < 1, real gravity is WEAKER at large tilt than the linear
% model assumes -- the linearisation is conservative here, same as the edge.
%
% NEGLECTED, with magnitudes so the choice is auditable:
%   * Euler gyroscopic term w x (J w): identically ZERO about the CoM for an
%     isotropic inertia tensor, which a cube has.
%   * Wheel momentum crossed with body rate, (P*w) x Omega: ~10% of the
%     gravity torque at 100 rad/s of wheel speed and 0.5 rad/s of body rate.
%     This is the first term to add if PIL and hardware disagree.
plant = @(x,u) corner_plant(x, u, a21, k, T, P);

theta0_deg = 2.0;
[ok, t_h, x_h, u_h] = sim_recovery(plant, Kd, deg2rad(theta0_deg)*[1;0], ...
                                   w_max, Ts, 3.0);
if ok, outcome = 'recovered'; else, outcome = 'FELL OVER'; end
fprintf('\n================ NONLINEAR SIM ================\n');
fprintf('  from %.1f deg: %s, final tilt %.3f deg, peak |w| %.0f rad/s (%.0f%% of max)\n', ...
    theta0_deg, outcome, rad2deg(norm(x_h(end,1:2))), ...
    max(max(abs(x_h(:,5:7)))), 100*max(max(abs(x_h(:,5:7))))/w_max);
if max(abs(u_h(:))) >= 0.99*w_max
    fprintf(2,['  NOTE: a speed command saturated -- inside that window the loop\n' ...
        '  is effectively bang-bang, not LQR, so there is little margin left.\n']);
end

%% ================= RECOVERY ENVELOPE =================
% The headline number, and the one to re-check after any hardware change.
% Swept over TILT DIRECTION because authority is direction-dependent here
% (1.41x to 1.63x): the worst direction is what the cube must survive.
psis = linspace(0, pi/3, 7);     % 60 deg covers it - the pattern is 3-fold
env = zeros(size(psis));
for i = 1:numel(psis)
    env(i) = envelope_of(plant, Kd, w_max, Ts, psis(i));
end
fprintf('\n================ RECOVERY ENVELOPE ================\n');
fprintf('  worst direction: %.1f deg     best direction: %.1f deg\n', ...
    min(env), max(env));
fprintf('  (edge build measured ~2.7 deg static hold and balanced 30 min)\n');
if min(env) < 1.0
    fprintf(2,'  Envelope under 1 deg -- treat as a hardware limitation.\n');
end

% Momentum budget: one axis can use the whole wheel set, two axes share it.
H_axis = I2*w_max*auth_min;
fprintf('\n  max tip rate absorbable, single axis : %.2f rad/s\n', H_axis/J);
fprintf('  ...if a disturbance splits across both: %.2f rad/s\n', H_axis/J/sqrt(2));
fprintf('  (edge was 1.87 rad/s. Expect the vertex to be FUSSIER about\n');
fprintf('   pushes than the edge, even though it holds itself up better.)\n');

%% ================= PLOTS =================
figure('Name','Corner balance (3 speed-controlled wheels)','Color','w');
subplot(3,1,1); plot(t_h, rad2deg(x_h(:,1:2))); grid on;
ylabel('tilt [deg]'); legend('\theta_1','\theta_2'); title('Discrete MIMO LQR on nonlinear plant');
subplot(3,1,2); plot(t_h, x_h(:,5:7)); grid on;
ylabel('wheel \omega [rad/s]'); legend('w_1','w_2','w_3');
subplot(3,1,3); plot(t_h, u_h); grid on;
ylabel('cmd \omega [rad/s]'); xlabel('t [s]'); legend('u_1','u_2','u_3');

%% ================= FIRMWARE EXPORT =================
fprintf('\n--- paste into corner_balance_control.c/.h ---\n');
fprintf('// x = [theta1, theta2, theta1_dot, theta2_dot, w1, w2, w3]\n');
fprintf('// theta is the tilt of the body diagonal off vertical, resolved in\n');
fprintf('//   xp = (1,-1,0)/sqrt(2), yp = (1,1,-2)/sqrt(6); zp = (1,1,1)/sqrt(3) is up.\n');
fprintf('// u  = commanded wheel speeds [rad/s] for wheels X, Y, Z in that order.\n');
fprintf('#define LQR_CONTROL_HZ      %d\n', fs);
fprintf('static const float LQR_K[3][7] = {\n');
for i = 1:nu
    fprintf('    { %.4ff, %.4ff, %.4ff, %.4ff, %.6ff, %.6ff, %.6ff },\n', Kd(i,:));
end
fprintf('};\n');
fprintf('#define WHEEL_OMEGA_MAX     %.1ff   // rad/s\n', w_max);
fprintf('#define SPD_MAP_SLOPE       %.4ff   // effort%% -> rad/s\n', spd_slope);
fprintf('#define SPD_MAP_INTERCEPT   %.4ff\n', spd_icept);
fprintf('// effort_pct = (fabsf(omega_cmd) - SPD_MAP_INTERCEPT) / SPD_MAP_SLOPE\n');

%% ================= helpers =================

% Nonlinear state derivative. Shared by the sim here and by any PIL harness,
% so the two can never drift apart.
function dx = corner_plant(x, u, a21, k, T, P)
    th  = x(1:2);  thd = x(3:4);  w = x(5:7);
    phi = norm(th);
    % sin(phi)/phi -> 1 as phi -> 0; series form avoids 0/0 at the origin.
    if phi < 1e-6
        sinc_phi = 1 - phi^2/6;
    else
        sinc_phi = sin(phi)/phi;
    end
    thdd = a21*sinc_phi*th - (k/T)*P*(u - w);
    dx = [thd; thdd; (u - w)/T];
end

% Largest initial tilt (deg) the loop still catches, in one tilt direction.
function env = envelope_of(plant, Kd, w_max, Ts, psi)
    env = 0;
    dir = [cos(psi); sin(psi)];
    for deg = 0.25:0.25:15
        if sim_recovery(plant, Kd, deg2rad(deg)*dir, w_max, Ts, 3.0)
            env = deg;
        else
            break;
        end
    end
end

% One ZOH-controlled run on the nonlinear plant: RK4 between control updates,
% every speed command saturated to the actuator limit. ok = false if it tipped
% past 45 deg (a cube on its vertex is past saving well before that) or failed
% to settle upright.
function [ok, t_h, x_h, u_h] = sim_recovery(plant, Kd, theta0, w_max, Ts, Tend)
    x = [theta0; 0; 0; 0; 0; 0];
    nsteps = round(Tend/Ts); sub = 10; h = Ts/sub;
    t_h = zeros(nsteps,1); x_h = zeros(nsteps,7); u_h = zeros(nsteps,3);
    ok = true; n = nsteps;
    for i = 1:nsteps
        u = -Kd*x;
        u = max(min(u, w_max), -w_max);
        t_h(i) = (i-1)*Ts; x_h(i,:) = x.'; u_h(i,:) = u.';
        for q = 1:sub
            k1=plant(x,u); k2=plant(x+h/2*k1,u); k3=plant(x+h/2*k2,u); k4=plant(x+h*k3,u);
            x = x + h/6*(k1+2*k2+2*k3+k4);
        end
        if norm(x(1:2)) > pi/4, ok = false; n = i; break; end
    end
    t_h=t_h(1:n); x_h=x_h(1:n,:); u_h=u_h(1:n,:);
    % must actually settle upright, not merely avoid tipping
    if ok && norm(x_h(end,1:2)) > deg2rad(1.0), ok = false; end
end
