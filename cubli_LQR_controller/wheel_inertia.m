%% wheel_inertia.m
% Three ways to get I2, the SPIN inertia of one reaction wheel about its own
% axis. Pick whichever matches what you can physically do, then cross-check
% against at least one other -- I2 is the parameter the bring-up notes single
% out as the one to get right.
%
% What counts as "the wheel": EVERYTHING that turns with it. The flywheel
% disc, the hub, the screws, AND the motor's rotor bell and magnets. On a
% Nidec 24H the rotor is small (a few percent of a decent flywheel) but it is
% not zero, and it always adds.
%
% Set METHOD below and fill in that block's numbers.

clear; clc;
g = 9.81;

METHOD = 'swingstep';   % 'geometry' | 'bifilar' | 'swingstep'

switch METHOD

%% ---------------------------------------------------------------- GEOMETRY
% Fastest, +/-10% if the wheel is a simple shape. Weigh each spinning part on
% a jeweller's scale, measure radii with calipers, sum the contributions.
% Every term is about the SPIN axis, so they add directly -- no parallel axis
% needed as long as each part is centred on the shaft.
%
%   solid disc      I = 0.5*m*r^2
%   annulus/ring    I = 0.5*m*(ro^2 + ri^2)
%   thin hoop       I = m*r^2
%   point mass at r I = m*r^2        (screws, balance weights)
case 'geometry'
    % --- flywheel: annulus (set ri = 0 for a solid disc) ---
    m_fly = 0.150;    % [kg]
    ro    = 0.050;    % outer radius [m]
    ri    = 0.000;    % inner radius (bore) [m]
    I_fly = 0.5*m_fly*(ro^2 + ri^2);

    % --- motor rotor bell + magnets: treat as a hoop, it is nearly one ---
    m_rot = 0.030;    % [kg]
    r_rot = 0.012;    % [m]
    I_rot = m_rot*r_rot^2;

    % --- fasteners / balance weights, as point masses ---
    n_scr = 0;        % how many
    m_scr = 0.0;      % each [kg]
    r_scr = 0.0;      % bolt-circle radius [m]
    I_scr = n_scr*m_scr*r_scr^2;

    I2 = I_fly + I_rot + I_scr;
    fprintf('flywheel  %.4e   (%.0f%%)\n', I_fly, 100*I_fly/I2);
    fprintf('rotor     %.4e   (%.0f%%)\n', I_rot, 100*I_rot/I2);
    fprintf('fasteners %.4e   (%.0f%%)\n', I_scr, 100*I_scr/I2);

%% ----------------------------------------------------------------- BIFILAR
% Most accurate (+/-2%) and needs no knowledge of shape or material.
% Hang the wheel HORIZONTALLY from two vertical threads, one on each side of
% the spin axis, equidistant from it. Twist a few degrees about the vertical
% and let go: it oscillates torsionally.
%
%   I = m_w*g*b^2*T^2 / (4*pi^2*L)        b = d/2
%
% Requirements that actually matter:
%   * the two threads must be EQUAL length and both vertical at rest
%   * they must be equidistant from the spin axis (b each side)
%   * the wheel must hang level -- a tilted wheel mixes in a swinging mode
%   * twist < ~10 deg, and it must TWIST, not swing sideways
case 'bifilar'
    m_w = 0.180;      % mass of everything hanging [kg]
    d   = 0.060;      % separation between the two threads [m]
    L   = 0.500;      % thread length, support to wheel [m]
    N   = 20;         % full torsional cycles counted
    tN  = 33.6;       % time for those N cycles [s]

    b = d/2;  T = tN/N;
    I2 = m_w*g*b^2*T^2/(4*pi^2*L);
    fprintf('period T = %.4f s  (b = %.4f m, L = %.3f m)\n', T, b, L);

%% --------------------------------------------------------------- SWINGSTEP
% NO DISASSEMBLY, no scale, no calipers, no mass, no geometry.
%
% The balance model never uses I2 on its own -- it only ever uses k = I2/J.
% And k is a RATIO, so it can be measured without knowing either term.
%
% Hang the cube from the pivot edge on the SAME rig you used for I1, but with
% the balancing wheel's rotor now UNLOCKED. Command that wheel a single speed
% step from rest to u_cmd and film the cube. The body swings; read the FIRST
% peak angle. On the hanging rig the dynamics are
%
%     theta'' = -a21*sin(theta) - (k/T)*(u - w)
%     w'      = (u - w)/T
%
% and a21 and T are already measured, so theta_max depends on k alone. This
% script simulates that and bisects for the k that reproduces your angle.
%
% Why a step and not a brake: the measured brake sheds only ~24% of wheel
% speed in 0.6 s, which is NOT fast against the 0.89 s pendulum period. The
% impulse form (I2*w0 = J*dtheta_dot) silently loses whatever gravity does
% during the brake. A step makes no impulse assumption.
%
% At the bench:
%   * rotor UNLOCKED (the opposite of the I1 swing)
%   * only the balancing wheel -- the axis parallel to the pivot edge
%   * start from rest, hanging still at the bottom
%   * effort%% -> u with the measured map: u = 3.3995*effort - 0.572
%   * film at 60 fps; the first peak lands ~0.4 s in, so damping is negligible
%   * run it BOTH directions and average -- cancels any static imbalance
case 'swingstep'
    a21   = 49.610;   % from pendulum_inertia.m (= (2*pi/T_pend)^2)
    T_lag = 0.572;    % from fit_motor_characterization.m
    I1    = 0.015321; % from pendulum_inertia.m
    u_cmd = 300;      % commanded wheel speed step [rad/s]
    th_max= 10.6;     % FIRST peak swing angle you measured [deg]

    f = @(kk) peak_swing(kk, u_cmd, a21, T_lag) - th_max*pi/180;
    lo = 1e-4; hi = 0.20;
    if f(lo) > 0 || f(hi) < 0
        error('theta_max=%.1f deg is outside the bracketable range.', th_max);
    end
    for i = 1:60
        mid = (lo+hi)/2;
        if f(mid) < 0, lo = mid; else, hi = mid; end
    end
    k_meas = (lo+hi)/2;

    % k = I2/J and J = I1 + I2  =>  I2 = k*I1/(1-k)
    I2 = k_meas*I1/(1 - k_meas);
    fprintf('measured k = I2/J = %.5f  (from %.1f deg at u=%.0f rad/s)
', ...
            k_meas, th_max, u_cmd);
    fprintf('J = I1/(1-k) = %.6f kg m^2
', I1/(1-k_meas));

otherwise
    error('METHOD must be geometry, bifilar or swingstep');
end

%% ================= RESULT AND CHECKS =================
fprintf('\nI2 = %.6e kg m^2   (method: %s)\n', I2, METHOD);
fprintf('\n--- paste into edge_balance_model.m ---\n');
fprintf('I2  = %.6g;\n', I2);

% k = I2/J is the only place I2 enters the balance model, and it is the
% authority the wheel has over the body. Bigger is better, linearly.
J_guess = 0.0165;
fprintf('\nwith J ~ %.4f: k = I2/J = %.5g\n', J_guess, I2/J_guess);
fprintf('at w_max=800 rad/s and speed-loop T=0.30 s, static hold limit = %.2f deg\n', ...
        (I2/J_guess/0.30)*800/(0.945*9.81*0.1075/J_guess)*180/pi);
fprintf(['\nSanity: for a 15.2 cm cube a flywheel in the 50-200 g / 30-60 mm range\n' ...
         'lands I2 between about 2e-5 and 7e-4. Outside that, re-check units --\n' ...
         'mm vs m in a radius is a factor of 1e6.\n']);


%% ================= helper =================
% First peak of the hanging cube's swing for a given k, in radians.
function pk = peak_swing(k, u, a21, T)
    x = [0;0;0]; h = 5e-4; pk = 0; t = 0;
    f = @(s) [ s(2);
              -a21*sin(s(1)) - (k/T)*(u - s(3));
               (u - s(3))/T ];
    while t < 1.2
        k1=f(x); k2=f(x+h/2*k1); k3=f(x+h/2*k2); k4=f(x+h*k3);
        x = x + h/6*(k1+2*k2+2*k3+k4);
        pk = max(pk, abs(x(1))); t = t + h;
    end
end
