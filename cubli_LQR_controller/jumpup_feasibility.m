%% jumpup_feasibility.m
% Can the cube flip itself onto an edge unaided (the EDGE mode), or only hold
% an edge you hand it (SELF-BALANCE)? Answers it from the same parameters the
% balance model uses, before any of it is built.
%
% The jump-up is NOT a balancing problem - no part of the LQR design applies.
% It is an impulse manoeuvre:
%   1. spin a wheel up to omega_w, storing angular momentum Iw*omega_w
%   2. brake it hard; that momentum transfers to the body about the pivot edge,
%      kicking it off the ground with rate  theta_dot0 = Iw*omega_w / J
%   3. the body coasts up against gravity, arriving at vertical with whatever
%      is left over
%   4. the balance controller has to CATCH it there
%
% So there are two bounds, not one:
%   too slow  -> never reaches vertical, falls back
%   too fast  -> arrives spinning faster than the balance controller can arrest
% Feasibility means that window exists AND the motor can reach it.
%
% Geometry (cube of side s resting on a face, pivoting about a bottom edge):
%   CoM sits at (s/2, s/2) from that edge, so l = s/sqrt(2) and the CoM starts
%   theta_flat = 45 deg away from vertical. Climbing to balance raises it by
%   l*(1 - cos(theta_flat)).

clear; clc;

%% ================= PARAMETERS (match edge_balance_model.m) =================
m   = 0.945;      % total mass [kg]
l   = 0.100;      % pivot edge to centre of mass [m]
I1  = 0.0200;     % body inertia about the pivot edge [kg m^2]
I2  = 0.000189;   % wheel spin inertia [kg m^2]
g   = 9.81;
T   = 0.30;       % wheel SPEED-loop time constant [s] (from characterization)
w_max = 800;      % max wheel speed [rad/s]
fs = 200; Ts = 1/fs;

% Angle of the CoM from vertical with the cube lying flat. 45 deg for a
% symmetric cube; measure it if the battery pulls the CoM off-centre.
theta_flat = 45*pi/180;

J   = I1 + I2;
k   = I2/J;
a21 = m*g*l/J;

%% ================= ENERGY THE JUMP MUST BUY =================
dh   = l*(1 - cos(theta_flat));      % CoM rise, flat -> balanced [m]
dPE  = m*g*dh;                        % energy needed [J]

% Rate the body needs the instant it leaves the ground, from energy balance:
%   0.5*J*theta_dot0^2 = m*g*l*(1 - cos(theta_flat))
tdot_min = sqrt(2*dPE/J);

% Wheel speed that stores that much angular momentum: Iw*omega = J*theta_dot0
w_needed = J*tdot_min/I2;

fprintf('CoM rise flat -> balanced : %.1f mm  (%.3f J)\n', dh*1000, dPE);
fprintf('body rate needed at launch: %.2f rad/s\n', tdot_min);
fprintf('wheel speed needed        : %.0f rad/s  (%.0f rpm)\n', w_needed, w_needed*60/(2*pi));
fprintf('motor maximum             : %.0f rad/s  -> %.0f%% of max\n\n', ...
    w_max, 100*w_needed/w_max);

if w_needed > w_max
    fprintf(2,['INFEASIBLE: the wheel cannot store enough momentum to lift the\n' ...
        '  cube at all. This is a hardware conclusion - a heavier/larger wheel\n' ...
        '  (bigger Iw) or a lower centre of mass. Gains cannot help.\n']);
    return;
end

%% ================= THE CATCH: HOW FAST MAY IT ARRIVE? =================
% Coasting up, energy left at vertical:
%   0.5*J*tdot_arr^2 = 0.5*J*tdot0^2 - m*g*l*(1-cos(theta_flat))
% so tdot_arr = sqrt(tdot0^2 - tdot_min^2).
%
% The balance controller then has to arrest that. Its limit is found the same
% way as the recovery envelope: simulate from (theta=0, theta_dot=arrival,
% omega=0 - the wheel is stopped, having just been braked) and see if it holds.
Kd    = design_gain(a21, k, T, Ts);
plant = @(x,u) [ x(2);
                 a21*sin(x(1)) - (k/T)*(u - x(3));
                 (u - x(3))/T ];

tdot_catch = 0;
for r = 0.1:0.1:12
    if catches(plant, Kd, [0; r; 0], w_max, Ts, 3.0), tdot_catch = r; else, break; end
end

fprintf('balance controller can arrest an arrival rate up to %.2f rad/s\n', tdot_catch);

if tdot_catch <= 0
    fprintf(2,['  ...which is zero: the controller cannot catch even a gentle\n' ...
        '  arrival, so the handoff fails no matter how well the jump is aimed.\n']);
    return;
end

% Wheel-speed window: enough to arrive, not so much that it arrives uncatchable
w_lo = w_needed;
w_hi = J*sqrt(tdot_min^2 + tdot_catch^2)/I2;

fprintf('\nusable wheel-speed window : %.0f to %.0f rad/s', w_lo, min(w_hi,w_max));
if w_hi > w_max
    fprintf('  (upper bound is the motor, not the catch)\n');
else
    fprintf('  (%.0f%% wide)\n', 100*(w_hi-w_lo)/w_lo);
end

if w_hi < w_lo*1.02
    fprintf(2,['  That window is painfully tight - the jump would have to be\n' ...
        '  timed almost perfectly. Expect many failed attempts.\n']);
end

%% ================= IS THE BRAKE ACTUALLY IMPULSIVE? =================
% The whole analysis assumes the wheel stops in far less time than the body
% takes to swing up. If braking is slow the momentum leaks away as the cube
% is still rotating, and it under-shoots.
t_rise = theta_flat/(tdot_min/2);      % rough: decelerating from tdot_min to ~0
fprintf('\nbody takes ~%.2f s to swing up.\n', t_rise);
fprintf(['The brake must stop the wheel in well under that (say < %.2f s).\n' ...
    'NOTE: the speed-loop constant T=%.2f s does NOT answer this - that is the\n' ...
    'driver ramping speed. The jump uses the HARD brake (START pin low), which\n' ...
    'is a different and probably much faster path. Measure it: spin to %.0f rad/s,\n' ...
    'pull START low, and log how long the encoder takes to reach zero.\n'], ...
    t_rise/3, T, w_needed);

%% ================= SENSITIVITY: WHAT ACTUALLY HELPS =================
fprintf('\nrequired wheel speed vs the two parameters worth changing:\n');
fprintf('%12s %12s %12s\n','Iw [kg m^2]','l [m]','w_needed');
for Iw_s = I2*[0.5 1 2 4]
    w_s = J*sqrt(2*m*g*l*(1-cos(theta_flat))/J)/Iw_s;
    fprintf('%12.2e %12.3f %12.0f\n', Iw_s, l, w_s);
end
for l_s = l*[0.75 1 1.25]
    J_s = I1 + I2;
    w_s = J_s*sqrt(2*m*g*l_s*(1-cos(theta_flat))/J_s)/I2;
    fprintf('%12.2e %12.3f %12.0f\n', I2, l_s, w_s);
end
fprintf(['Iw is the lever: required speed scales as 1/Iw, so doubling wheel\n' ...
    'inertia halves the speed needed. Lowering the CoM helps only as sqrt(l).\n']);

%% ================= helpers =================
function ok = catches(plant, Kd, x0, w_max, Ts, Tend)
    x = x0; nsteps = round(Tend/Ts); sub = 10; h = Ts/sub; ok = true;
    for i = 1:nsteps
        u = max(min(-Kd*x, w_max), -w_max);
        for q = 1:sub
            k1=plant(x,u); k2=plant(x+h/2*k1,u); k3=plant(x+h/2*k2,u); k4=plant(x+h*k3,u);
            x = x + h/6*(k1+2*k2+2*k3+k4);
        end
        if abs(x(1)) > pi/4, ok = false; return; end
    end
    ok = abs(x(1)) < 2*pi/180;
end

function Kd = design_gain(a21,k,T,Ts)
    A = [0 1 0; a21 0 k/T; 0 0 -1/T];
    B = [0; -k/T; 1/T];
    sysd = c2d(ss(A,B,eye(3),zeros(3,1)), Ts, 'zoh');
    Kd = dlqr(sysd.A, sysd.B, diag([500 10 0.02]), 0.1);
end
