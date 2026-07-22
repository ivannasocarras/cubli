%% edge_balance_model.m
% Single-axis (edge-balancing) reaction wheel model for a SPEED-CONTROLLED
% wheel, discrete LQR design, and a feasibility check against the limits the
% motor characterization actually measured.
%
% Why this differs from the paper's model:
%   The paper's input is armature VOLTAGE, which produces torque directly.
%   The Nidec's internal driver regulates SPEED, so the commandable input is a
%   wheel speed setpoint, and the driver's first-order lag T (measured by
%   motor_characterization) sits between the command and the actual wheel
%   speed. Feeding a torque-input controller to a speed-controlled wheel is
%   the usual reason these builds never balance.
%
% Model (theta = tilt from upright, w = wheel speed rel. body, u = speed cmd):
%   J = I1 + I2,   k = I2/J,   a21 = m*g*l/J
%   theta'' = a21*sin(theta) - (k/T)*(u - w)      <- reaction torque from wheel
%   w'      = (u - w)/T                           <- driver's speed loop
%
% States x = [theta; theta_dot; w],  input u = commanded wheel speed [rad/s].

clear; clc;

%% ================= PARAMETERS TO MEASURE =================
% Everything in this block is a PLACEHOLDER. Replace each with your own
% measurement before trusting any number this script prints.

m   = 1.146;      % total mass [kg]                        <- scale
l   = 0.100;      % pivot(edge) to centre of mass [m]      <- balance test
I1  = 0.0200;     % body inertia about the pivot edge [kg m^2]  <- CAD / pendulum swing
I2  = 0.000189;   % wheel spin inertia [kg m^2]            <- geometry / spin-down
g   = 9.81;

% --- from fit_motor_characterization.m ---
T         = 0.30;   % wheel speed-loop time constant [s]   <- T_up / T_rel
w_max     = 800;    % max wheel speed [rad/s]              <- highest w_ss
spd_slope = 7.85;   % effort%% -> rad/s  (w_ss = slope*effort + icept)
spd_icept = 0.0;

fs = 200;           % control loop rate [Hz] (match orientation_task)
Ts = 1/fs;

%% ================= CONTINUOUS MODEL =================
J   = I1 + I2;
k   = I2/J;
a21 = m*g*l/J;

A = [ 0      1     0;
      a21    0     k/T;
      0      0    -1/T ];
B = [ 0; -k/T; 1/T ];
C = eye(3); D = zeros(3,1);

fprintf('J=%.4g kg m^2, k=I2/J=%.4g, a21=%.4g 1/s^2\n', J, k, a21);
fprintf('open-loop poles: %s\n', mat2str(round(eig(A)',3)));

if rank(ctrb(A,B)) < 3
    error('Model is NOT controllable -- check parameters.');
end
fprintf('controllable (rank 3).\n');

%% ================= AUTHORITY / BANDWIDTH SANITY CHECK =================
% The cube falls with time constant 1/sqrt(a21). The wheel's speed loop can
% only react at 1/T. If the speed loop is not clearly faster than the fall,
% no choice of gains will balance it -- that's a hardware conclusion, not a
% tuning problem.
fall_rate  = sqrt(a21);      % rad/s, unstable pole
loop_rate  = 1/T;            % rad/s, speed-loop bandwidth
fprintf('\nfall rate sqrt(a21) = %.2f rad/s   speed-loop 1/T = %.2f rad/s   ratio = %.2f\n', ...
    fall_rate, loop_rate, loop_rate/fall_rate);
if loop_rate < 3*fall_rate
    fprintf(2, ['CAUTION: the speed loop (1/T=%.1f) is slower than 3x the fall rate (%.1f).\n' ...
        '  Expect a small recovery envelope and heavy reliance on saturation.\n' ...
        '  This is a rule of thumb, not a verdict -- the recovery envelope\n' ...
        '  computed below is the real test. If that envelope is too small,\n' ...
        '  it is a HARDWARE fix (torque/current control, lower centre of mass,\n' ...
        '  heavier or faster wheel), not something gains can recover.\n'], ...
        loop_rate, fall_rate);
end

% Steady tilt the wheel can hold: a21*theta = (k/T)*w  =>  theta_max
theta_hold = (k/T)*w_max/a21;
fprintf('max tilt holdable at w_max=%.0f rad/s: %.2f deg\n', w_max, theta_hold*180/pi);

%% ================= DISCRETE LQR =================
sysd = c2d(ss(A,B,C,D), Ts, 'zoh');
Ad = sysd.A; Bd = sysd.B;

% Q penalizes [theta, theta_dot, w]. The w term is what stops the wheel
% saturating: without it the controller happily spins up forever.
% R is tuned so the speed command stays inside w_max for a realistic tilt.
% Pushing R much lower just rails the command (the controller degenerates into
% bang-bang); pushing it higher changes almost nothing, because the plant's
% control authority is so weak that the gains hit a floor around R ~ 1.
Q = diag([ 500, 10, 0.02 ]);
R = 0.1;

[Kd,~,~] = dlqr(Ad, Bd, Q, R);
fprintf('\ndiscrete LQR gain K = [%.4f  %.4f  %.6f]   (theta, theta_dot, w)\n', Kd);
cl = eig(Ad - Bd*Kd);
fprintf('closed-loop |z| = %s  (all < 1 => stable)\n', mat2str(round(abs(cl)',4)));
if any(abs(cl) >= 1), fprintf(2,'UNSTABLE discrete closed loop.\n'); end

%% ================= NONLINEAR CLOSED-LOOP SIM =================
% ZOH control at Ts, RK4 on the nonlinear plant between updates, with the
% speed command saturated to what the motor can actually reach.
plant = @(x,u) [ x(2);
                 a21*sin(x(1)) - (k/T)*(u - x(3));
                 (u - x(3))/T ];

theta0 = 5*pi/180;                 % initial tilt [rad]
[ok, hist_t, hist_x, hist_u] = sim_recovery(plant, Kd, theta0, w_max, Ts, 3.0);

if ok, outcome = 'recovered'; else, outcome = 'FELL OVER'; end
fprintf('\nsim from %.1f deg: %s, final tilt %.3f deg, peak |w| %.0f rad/s (%.0f%% of max)\n', ...
    theta0*180/pi, outcome, ...
    hist_x(end,1)*180/pi, max(abs(hist_x(:,3))), 100*max(abs(hist_x(:,3)))/w_max);
if max(abs(hist_u)) >= 0.99*w_max
    fprintf(2,['NOTE: the speed command saturated -- inside that window the loop is\n' ...
        '  effectively bang-bang, not LQR, so there is little margin left.\n']);
end

% --- recovery envelope: the largest tilt it can actually catch ---
% This is the number to quote about the build, and the one to re-check after
% any hardware change.
env = envelope_of(plant, Kd, w_max, Ts, 0, 0);
fprintf('recovery envelope: catches up to %.1f deg (static hold limit %.1f deg)\n', ...
    env, theta_hold*180/pi);
if env < 3
    fprintf(2,'  That envelope is very small -- treat as a hardware limitation.\n');
end

%% ================= BIASED-WHEEL FALLBACK =================
% If the sweep shows a large deadzone / high minimum speed, the wheel is held
% spinning at w_bias and corrections modulate around it, so the command never
% crosses zero and never reverses. The SAME gain applies: a constant-speed
% wheel makes no torque, so in shifted coordinates the dynamics are identical.
% What changes is the command range: [w_min, w_max] instead of [-w_max, w_max],
% which costs momentum headroom and therefore envelope.
w_min  = 40;                        % lowest speed the driver sustains
w_bias = (w_min + w_max)/2;         % centred => symmetric headroom

env_b = envelope_of(plant, Kd, w_max, Ts, w_bias, w_min);
fprintf('\nbiased scheme (bias %.0f, range [%.0f, %.0f] rad/s):\n', w_bias, w_min, w_max);
fprintf('  recovery envelope: %.1f deg   (unbiased was %.1f deg -- %.0f%% of it)\n', ...
    env_b, env, 100*env_b/max(env,eps));
fprintf(['  Trade: loses envelope, but every correction stays on one side of\n' ...
         '  zero, so the wheel never reverses and never enters the deadzone.\n']);

figure('Name','Edge balance (speed-controlled wheel)','Color','w');
subplot(3,1,1); plot(hist_t,hist_x(:,1)*180/pi); grid on; ylabel('\theta [deg]');
title('Discrete LQR on nonlinear plant');
subplot(3,1,2); plot(hist_t,hist_x(:,3)); grid on; ylabel('wheel \omega [rad/s]');
subplot(3,1,3); plot(hist_t,hist_u); grid on; ylabel('cmd \omega [rad/s]'); xlabel('t [s]');

%% ================= FIRMWARE EXPORT =================
% Drop these into the control task. u is a wheel SPEED setpoint in rad/s;
% convert to effort% with the measured steady-state map, then to duty.
fprintf('\n--- paste into firmware ---\n');
fprintf('// x = [theta_rad, theta_dot_rad_s, wheel_omega_rad_s]\n');
fprintf('#define LQR_CONTROL_HZ      %d\n', fs);
fprintf('static const float LQR_K[3] = { %.6ff, %.6ff, %.8ff };\n', Kd(1), Kd(2), Kd(3));
fprintf('#define WHEEL_OMEGA_MAX     %.1ff   // rad/s\n', w_max);
fprintf('#define SPD_MAP_SLOPE       %.4ff   // effort%%%% -> rad/s\n', spd_slope);
fprintf('#define SPD_MAP_INTERCEPT   %.4ff\n', spd_icept);
fprintf('// effort_pct = (omega_cmd - SPD_MAP_INTERCEPT) / SPD_MAP_SLOPE\n');

%% ================= helpers =================
% Largest initial tilt (deg) the loop still catches, by sweeping and stopping
% at the first failure. w_bias = 0 means the unbiased scheme.
function env = envelope_of(plant, Kd, w_max, Ts, w_bias, w_min)
    env = 0;
    for deg = 0.5:0.5:30
        if sim_recovery(plant, Kd, deg*pi/180, w_max, Ts, 3.0, w_bias, w_min)
            env = deg;
        else
            break;
        end
    end
end

% One ZOH-controlled run on the nonlinear plant: RK4 between control updates,
% speed command saturated to the actuator limit. ok=false if it tipped past 45 deg.
% With w_bias > 0 the wheel starts at the bias, the gain sees speed relative to
% it, and the command is confined to [w_min, w_max] so it never reverses.
function [ok, t_h, x_h, u_h] = sim_recovery(plant, Kd, theta0, w_max, Ts, Tend, w_bias, w_min)
    if nargin < 7, w_bias = 0; w_min = 0; end
    x = [theta0; 0; w_bias];
    nsteps = round(Tend/Ts); sub = 10; h = Ts/sub;
    t_h = zeros(nsteps,1); x_h = zeros(nsteps,3); u_h = zeros(nsteps,1);
    ok = true; n = nsteps;
    for i = 1:nsteps
        u = w_bias - Kd*[x(1); x(2); x(3)-w_bias];
        if w_bias > 0
            u = max(min(u, w_max), w_min);      % one-sided: never reverses
        else
            u = max(min(u, w_max), -w_max);
        end
        t_h(i) = (i-1)*Ts; x_h(i,:) = x.'; u_h(i) = u;
        for s = 1:sub
            k1=plant(x,u); k2=plant(x+h/2*k1,u); k3=plant(x+h/2*k2,u); k4=plant(x+h*k3,u);
            x = x + h/6*(k1+2*k2+2*k3+k4);
        end
        if abs(x(1)) > pi/4, ok = false; n = i; break; end
    end
    t_h=t_h(1:n); x_h=x_h(1:n,:); u_h=u_h(1:n);
    % must actually settle upright, not just avoid tipping
    if ok && abs(x_h(end,1)) > 2*pi/180, ok = false; end
end
