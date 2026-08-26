%% pendulum_inertia.m
% Turn a pendulum swing about the PIVOT EDGE into the numbers
% edge_balance_model.m needs: a21, J, and I1.
%
% Physics: hung from a horizontal axis a perpendicular distance d from the
% centre of mass, a rigid body of inertia I_p about that axis obeys
%
%       I_p * theta'' = -m*g*d*sin(theta)        (small angle)
%       => T = 2*pi*sqrt( I_p / (m*g*d) )
%
% Compare that with the cube's own falling dynamics in the balance model:
%
%       theta'' = a21*sin(theta),    a21 = m*g*l/J
%
% Same equation with the sign flipped -- upside-down is the unstable version
% of the same pendulum. So if the swing axis IS the pivot edge (d = l,
% I_p = J), then
%
%       a21 = (2*pi/T)^2
%
% i.e. the swing period gives a21 DIRECTLY, with no mass and no lever arm.
% That is the number the controller actually cares about, and it is immune
% to errors in m and l. m and l are only needed to split J out of a21 so
% that k = I2/J is right, and k errors matter far less than a21 errors.
%
% IMPORTANT during the swing:
%   * Swing about the same edge you will balance on. If you had to hang it
%     from somewhere else, set d_pivot below and the parallel-axis transfer
%     is done for you (the axis must be PARALLEL to the balance edge).
%   * LOCK the wheel whose axis is parallel to the swing axis (tape/wedge
%     the rotor). A free rotor decouples and you measure too little inertia.
%     The other two wheels' axes are perpendicular; they don't spin, ignore.
%   * Small amplitude (< ~10 deg). Larger is fine -- the amplitude
%     correction below handles it -- but the correction is a model, the
%     small angle is a fact.
%   * Time MANY cycles (>= 20) and divide. I scales as T^2, so 1% of period
%     error is 2% of inertia error.
%   * Start/stop the stopwatch as it passes through the BOTTOM (fastest
%     point, sharpest cue), not at the turning points.

clear; clc;
g = 9.81;

%% ================= WHAT YOU MEASURED =================
m        = 0.945;    % total mass, as swung [kg]
l        = 0.083;    % pivot EDGE -> centre of mass, perpendicular [m]
I2       = 0.000189; % wheel spin inertia [kg m^2] (subtracted at the end)

N        = 20;      % number of full cycles you counted
t_total  = 17.85;  % total time for those N cycles [s]
theta0   = 5;      % release amplitude [deg]

% Only if you swung about something OTHER than the balance edge.
% d_pivot = perpendicular distance from THAT axis to the centre of mass [m].
% Leave as [] if you swung on the balance edge itself.
d_pivot  = [];

%% ================= PERIOD =================
T_meas = t_total / N;

% Finite-amplitude correction: the true small-angle period is shorter than
% what you timed at a finite release angle.
a  = theta0*pi/180;
T0 = T_meas / (1 + a^2/16 + 11*a^4/3072);

fprintf('measured period  T = %.4f s  (%d cycles in %.2f s)\n', T_meas, N, t_total);
fprintf('amplitude-corrected T0 = %.4f s   (%.2f%% correction at %.0f deg)\n', ...
        T0, 100*(T_meas-T0)/T0, theta0);

%% ================= INERTIA ABOUT THE SWING AXIS =================
if isempty(d_pivot), d = l; else, d = d_pivot; end

I_p = m*g*d * T0^2 / (4*pi^2);      % about the axis you swung on
fprintf('\ninertia about the swing axis: I_p = %.6g kg m^2  (d = %.4f m)\n', I_p, d);

if isempty(d_pivot)
    J = I_p;                                 % swung on the balance edge
else
    I_cm = I_p - m*d^2;                      % parallel axis, back to the CoM
    if I_cm <= 0
        error(['I_cm came out <= 0. Either d_pivot or the period is wrong -- ' ...
               'no rigid body can have I_p < m*d^2.']);
    end
    J = I_cm + m*l^2;                        % and back out to the pivot edge
    fprintf('transferred: I_cm = %.6g, then to the pivot edge\n', I_cm);
end

I1 = J - I2;    % the script adds I2 back as J = I1 + I2; don't double count

%% ================= WHAT TO PASTE =================
a21_direct = (2*pi/T0)^2;                    % independent of m and l
a21_model  = m*g*l / J;              % what edge_balance_model will compute

fprintf('\n--- paste into edge_balance_model.m ---\n');
fprintf('I1  = %.6g;   %% body inertia about the pivot edge [kg m^2]\n', I1);
fprintf('\n(J = I1 + I2 = %.6g kg m^2)\n', J);
fprintf('a21 from the period alone      : %.4f 1/s^2\n', a21_direct);
fprintf('a21 the model will compute     : %.4f 1/s^2\n', a21_model);
fprintf('fall rate sqrt(a21) = %.3f rad/s  ->  the cube falls with a %.3f s time constant\n', ...
        sqrt(a21_direct), 1/sqrt(a21_direct));
fprintf('   (that is just T0/2*pi -- the swing period IS the fall timescale)\n');

%% ================= SANITY CHECKS =================
% For any rigid body, I_edge = I_cm + m*l^2 > m*l^2. For a cube-shaped mass
% distribution the ratio I_edge/(m*l^2) lands around 1.3 (solid) to 1.8
% (hollow shell). Well outside that means m, l or the period is wrong.
ratio = J/(m*l^2);
fprintf('\nI_edge / (m*l^2) = %.2f   (expect ~1.3 solid ... ~1.8 hollow shell)\n', ratio);
if ratio <= 1.0
    fprintf(2,'IMPOSSIBLE: ratio must exceed 1. Check l, m and the count of cycles.\n');
elseif ratio < 1.15 || ratio > 2.5
    fprintf(2,'SUSPECT: outside the plausible band for a cube. Re-check l first.\n');
end
fprintf('wheel share I2/J = %.4f  (k in the model)\n', I2/J);

