%% fit_swing_step.m
% Fits the SCSV log produced by the firmware's SWING_STEP mode and returns
% k = I2/J -- the last unmeasured parameter in the balance model -- without
% opening the cube.
%
% Usage:
%   1. Hang the cube from the pivot edge, balancing wheel's rotor FREE
%   2. #define CUBLI_MODE CUBLI_MODE_SWING_STEP, build, flash
%   3. idf.py -p COMx monitor, then Ctrl+T Ctrl+L to capture
%   4. fit_swing_step('../cubli_firmware/log.cubli_firmware.<stamp>.txt')
%
% The maths. On the hanging rig the cube obeys
%
%     theta'' = -a21*sin(theta) - (k/T)*(u - w)
%
% Rearranged, this is linear in the two physical parameters:
%
%     theta''  =  [ -sin(theta) , -(u - w) ] * [ a21 ; k/T ]
%
% so both fall out of a plain least squares -- same structure as
% replay_balance_log.m. Two consequences worth knowing:
%
%   * It does NOT assume the cube started at rest. The equation holds at
%     every sample whatever theta and theta_dot happen to be, so residual
%     swing on a good low-friction hang is harmless. This is why the
%     firmware no longer insists on settling first.
%
%   * a21 comes out as a FREE parameter, even though the pendulum swing
%     already measured it. That is the point: if the fitted a21 does not
%     match the pendulum's, the two experiments disagree and the k from
%     this one should not be trusted either.

function fit_swing_step(logfile, a21_expected, T_lag, I1)

if nargin < 1 || isempty(logfile)
    error('Pass the captured log, e.g. ../cubli_firmware/log.cubli_firmware.<stamp>.txt');
end
if nargin < 2 || isempty(a21_expected), a21_expected = 49.610;   end  % pendulum_inertia.m
if nargin < 3 || isempty(T_lag),        T_lag        = 0.572;    end  % fit_motor_characterization.m
if nargin < 4 || isempty(I1),           I1           = 0.015321; end  % pendulum_inertia.m

% Effort -> commanded wheel speed, from the characterization fit.
SPD_SLOPE = 3.3995;
SPD_ICEPT = -0.572;

%% -------- Parse --------
txt  = readlines(logfile);
keep = contains(txt, 'SCSV,');
rows = extractAfter(txt(keep), 'SCSV,');
rows = rows(~startsWith(rows, 't_s'));
if isempty(rows)
    error('No SCSV rows in %s -- did the run reach the step?', logfile);
end

parts      = split(rows, ',');
t          = str2double(parts(:,1));
phase      = strtrim(parts(:,2));
theta      = str2double(parts(:,3));
theta_gyro = str2double(parts(:,4));
theta_dot  = str2double(parts(:,5));
omega      = str2double(parts(:,6));
effort     = str2double(parts(:,7));

fprintf('Parsed %d samples (%.2f s) from %s\n', numel(t), t(end)-t(1), logfile);

u = effort*SPD_SLOPE + SPD_ICEPT;
u(effort == 0) = 0;                       % no command during the baseline

%% -------- theta'' --------
% Differentiate the GYRO rate, not theta twice. One differentiation of a
% directly measured rate is far quieter than two of an angle.
dt         = median(diff(t));
theta_ddot = gradient(smoothdata(theta_dot, 'movmean', 5), dt);

%% -------- Least squares --------
% Use the step window only, and drop the first few samples: the duty change
% is instant but the driver's response to it is not, and the encoder's own
% filter lags by a sample or two.
sel = strcmp(phase, 'step');
sel(find(sel, 8)) = false;                % skip 8 samples of transition

% Which way gravity acts. HANGING is stable and pulls theta back to zero;
% ON EDGE is unstable and drives it away. Detected rather than configured:
% on the edge theta runs away monotonically, so theta and theta'' share a
% sign; hanging, they oppose.
on_edge = mean(sign(theta(sel) .* theta_ddot(sel))) > 0;
grav    = on_edge*2 - 1;                  % +1 on the edge, -1 hanging
if on_edge
    fprintf('rig detected: ON EDGE (gravity unstable)\n');
else
    fprintf('rig detected: HANGING (gravity stable)\n');
end

% Third column solves for a constant offset in theta. On the edge, theta is
% measured from wherever the operator happened to be holding the cube, which
% is only an estimate of the true balance point. For small angles that error
% enters as a constant: theta'' = a21*(theta - off) - (k/T)*(u-w), so fitting
% an intercept recovers it instead of letting it corrupt a21.
X = [ grav*sin(theta(sel)), -(u(sel) - omega(sel)), ones(nnz(sel),1) ];
y = theta_ddot(sel);
p = X \ y;

a21_fit = p(1);
kT_fit  = p(2);
k       = kT_fit * T_lag;
theta_off = -p(3)/a21_fit;                % balance-point error [rad]

resid = y - X*p;
R2    = 1 - sum(resid.^2)/sum((y - mean(y)).^2);

fprintf('\nfitted over %d samples, R^2 = %.4f\n', nnz(sel), R2);
fprintf('  a21 = %8.3f   (pendulum said %.3f -- %+.1f%%)\n', ...
        a21_fit, a21_expected, 100*(a21_fit/a21_expected - 1));
fprintf('  k/T = %8.5f\n', kT_fit);
fprintf('  k   = %8.5f   (= I2/J)\n', k);

%% -------- Verdicts --------
if R2 < 0.8
    fprintf(2, ['\nLOW R^2. The model is not explaining this run. Check the wheel\n' ...
                'actually spun (omega should rise to ~%.0f rad/s) and that the\n' ...
                'rotor was FREE, not wedged.\n'], max(u));
end
if abs(a21_fit/a21_expected - 1) > 0.25
    fprintf(2, ['\na21 DISAGREES with the pendulum by more than 25%%. The two\n' ...
                'experiments describe different plants -- do not use this k.\n' ...
                'Most likely the swing axis is not the pivot edge, or the hang\n' ...
                'point moved between the two tests.\n']);
end
if k <= 0
    fprintf(2, ['\nNEGATIVE k is unphysical. The sign convention is inverted:\n' ...
                'the wheel is pushing the body the wrong way for this axis.\n' ...
                'Flip the direction bit and re-run.\n']);
    return;
end

%% -------- Paste block --------
% k = I2/J and J = I1 + I2  =>  I2 = k*I1/(1-k)
I2 = k*I1/(1 - k);
fprintf('\n--- paste into edge_balance_model.m ---\n');
fprintf('I2  = %.6g;   %% from the swing-step fit (k = %.5f)\n', I2, k);
fprintf('(implies J = I1/(1-k) = %.6f kg m^2)\n', I1/(1-k));

fprintf(['\nRun this for BOTH directions and average the two k values -- that\n' ...
         'cancels any static imbalance in how the cube hangs.\n']);

%% -------- Plot --------
figure('Name','Swing-step fit','Color','w');
subplot(3,1,1);
plot(t, theta*180/pi, t, theta_gyro*180/pi, '--'); grid on;
ylabel('\theta [deg]'); legend('from Euler','from gyro','Location','best');
title(sprintf('Swing step: k = %.5f, R^2 = %.4f', k, R2));
subplot(3,1,2);
plot(t, omega, t, u, '--'); grid on;
ylabel('rad/s'); legend('wheel \omega','command u','Location','best');
subplot(3,1,3);
plot(t(sel), y, t(sel), X*p, '--'); grid on;  %#ok<*NASGU>
ylabel('\theta'''' [rad/s^2]'); xlabel('t [s]');
legend('measured','fitted','Location','best');
end
