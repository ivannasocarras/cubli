%% pil_corner_balance.m
% Processor-in-the-loop for the CORNER (vertex) controller: MATLAB simulates the
% cube, the ESP32 runs the REAL firmware control law
% (controls/corner_balance_control.c), and the two exchange over serial once per
% control step.
%
%   MATLAB -> board :  PILQC,<th1>,<th2>,<r1>,<r2>,<w1>,<w2>,<w3>
%   board -> MATLAB :  PILRC,<u1..u3>,<e1..e3>,<d1..d3>,<s1..s3>
%   MATLAB -> board :  PILGC        (asks for the gain matrix)
%   board -> MATLAB :  PILKC,<21 gains, row-major 3x7>
%
% Everything is in the model's SIGNED WHEEL coordinates, so this script never
% needs to know which of the 8 corners the cube is on - the firmware's balance
% task handles that conversion at the motors.
%
% Three checks, cheapest first:
%   1. GAIN ECHO - the firmware's 3x7 matrix against dlqr here, element by
%      element. Catches a transcription error outright instead of leaving it to
%      be inferred from curves that drift apart.
%   2. TRAJECTORY - the same recovery run through the firmware and purely in
%      MATLAB, overlaid.
%   3. COMMANDS - per-step difference, with the deadband accounted for (see
%      the tolerance note below).
%
% Usage:
%   Flash with CUBLI_MODE = CUBLI_MODE_PIL, close any serial monitor, then
%   pil_corner_balance("COM4")
%
% Validates the control MATHS only. Timing, jitter, encoder quantisation and
% the motor drivers still need the real cube. It needs no corner reference and
% no NVS: the law under test is a pure function.

function pil_corner_balance(port, theta0_deg, psi_deg)

if nargin < 1 || isempty(port)
    p = serialportlist("available");
    if isempty(p), error('No serial ports available.'); end
    port = p(1);
    fprintf('No port given, using %s\n', port);
end
if nargin < 2 || isempty(theta0_deg), theta0_deg = 2.0; end
if nargin < 3 || isempty(psi_deg),    psi_deg    = 0.0; end

%% -------- Plant, derived exactly as corner_balance_model.m does --------
m = 0.945; s = 0.152; g = 9.81;
I2 = 8.593e-05;
T  = 0.572;
a21_edge_fitted = 68.4;          % fitted from 5 edge release-and-fall runs

l_edge = s/sqrt(2);
l_vtx  = s*sqrt(3)/2;
J_edge = m*g*l_edge/a21_edge_fitted;
I_cm   = J_edge - m*l_edge^2;    % measured, not assumed
J      = I_cm + m*l_vtx^2;
k      = I2/J;
a21    = m*g*l_vtx/J;

% Wheel projection onto the tilt plane, in signed wheel coordinates.
P = [ [1 -1 0]/sqrt(2); [1 1 -2]/sqrt(6) ];

% These must match controls/corner_balance_control.h, NOT the design value in
% corner_balance_model.m: the firmware clamps and deadbands the command, so the
% MATLAB reference has to do the same or the two disagree for honest reasons.
w_max    = 314.0;       % CORNER_WHEEL_OMEGA_MAX
deadband = 8.0;         % CORNER_CMD_DEADBAND_RAD_S

fs = 200; Ts = 1/fs;
Tend = 3.0; nsteps = round(Tend/Ts); sub = 10; h = Ts/sub;

fprintf('plant: a21 = %.2f, k = %.5f, J = %.5f, T = %.3f\n', a21, k, J, T);

%% -------- Reference gain --------
Kd = local_gain(a21, k, T, P, Ts);

%% -------- Open the link --------
% The port closes when s goes out of scope as this function returns or errors.
sp = serialport(port, 115200, "Timeout", 5);
configureTerminator(sp, "LF");
flush(sp);

writeline(sp, "PILPING");
if ~wait_for(sp, "PILREADY", 200)
    error(['No PILREADY from the board. Check that it is flashed with ' ...
           'CUBLI_MODE_PIL and that no serial monitor holds the port.']);
end
fprintf('Board ready on %s.\n', port);

%% -------- Check 1: gain echo --------
writeline(sp, "PILGC");
body = read_tagged(sp, "PILKC,", 200);
if isempty(body)
    error('No PILKC reply - is the firmware new enough to answer PILGC?');
end
Kfw = reshape(sscanf(body, '%f,'), 7, 3).';   % row-major 3x7 on the wire
if numel(Kfw) ~= 21
    error('PILKC returned %d numbers, expected 21.', numel(Kfw));
end
gain_err = max(abs(Kfw(:) - Kd(:)));
gain_rel = gain_err / max(abs(Kd(:)));
fprintf('\ngain echo: max |firmware - dlqr| = %.4f (%.2e relative)\n', ...
    gain_err, gain_rel);
if gain_rel < 1e-3
    fprintf('  gains MATCH.\n');
else
    fprintf(2, ['  GAIN MISMATCH. The firmware is not carrying the gain this\n' ...
        '  plant implies. Re-run corner_balance_model.m and paste its export\n' ...
        '  block over CORNER_LQR_K in corner_balance_control.c.\n']);
    disp('firmware:'); disp(Kfw); disp('dlqr here:'); disp(Kd);
end

%% -------- Check 2/3: the same recovery, firmware vs MATLAB --------
x0 = [theta0_deg*pi/180*cosd(psi_deg); theta0_deg*pi/180*sind(psi_deg);
      0; 0; 0; 0; 0];

fprintf('\nrunning %d steps from %.1f deg (direction %.0f deg)...\n', ...
    nsteps, theta0_deg, psi_deg);
t = (0:nsteps-1)'*Ts;

x = x0; pil_x = zeros(nsteps,7); pil_u = zeros(nsteps,3);
tic;
for i = 1:nsteps
    writeline(sp, sprintf("PILQC,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f", ...
        x(1), x(2), x(3), x(4), x(5), x(6), x(7)));

    reply = read_tagged(sp, "PILRC,", 200);
    if isempty(reply)
        error('No PILRC reply at step %d (t = %.3f s).', i, t(i));
    end
    v = sscanf(reply, '%f,');
    if numel(v) < 12
        error('PILRC at step %d had %d fields, expected 12.', i, numel(v));
    end
    u = v(1:3);
    stopped = v(10:12) > 0.5;
    u(stopped) = 0;              % a stopped wheel is commanded to zero speed

    pil_x(i,:) = x.'; pil_u(i,:) = u.';
    x = rk4(x, u, a21, k, T, P, h, sub);
end
el = toc;
fprintf('PIL run done in %.1f s (%.1f exchanges/s).\n', el, nsteps/el);

%% -------- Same scenario, pure MATLAB --------
x = x0; ref_x = zeros(nsteps,7); ref_u = zeros(nsteps,3);
for i = 1:nsteps
    u = max(min(-Kd*x, w_max), -w_max);
    u(abs(u) < deadband) = 0;    % the firmware's deadband, replicated
    ref_x(i,:) = x.'; ref_u(i,:) = u.';
    x = rk4(x, u, a21, k, T, P, h, sub);
end

%% -------- Compare --------
pil_tilt = sqrt(sum(pil_x(:,1:2).^2, 2))*180/pi;
ref_tilt = sqrt(sum(ref_x(:,1:2).^2, 2))*180/pi;
d_tilt = max(abs(pil_tilt - ref_tilt));
d_u    = max(max(abs(pil_u - ref_u)));

fprintf('\nmax tilt divergence : %.4f deg\n', d_tilt);
fprintf('max cmd  divergence : %.2f rad/s\n', d_u);
fprintf('settles at          : firmware %.3f deg, model %.3f deg\n', ...
    pil_tilt(end), ref_tilt(end));

% Tolerance note: the command tolerance cannot be tight. The state crosses the
% wire as text, so it is rounded, and with tilt gains of ~14000 half a
% microradian is ~0.013 rad/s of command. Worse, right at the deadband edge one
% side stops a wheel while the other commands 8 rad/s, so single-step command
% differences up to the deadband are expected and harmless. The TRAJECTORY is
% the meaningful comparison - that is what the host test
% (tools/test_pil_protocol.c) measures at 6e-5 deg per step.
ok = (d_tilt < 0.05) && (d_u < deadband + 0.5) && (gain_rel < 1e-3);
if ok
    fprintf('\nPASS - the firmware corner law matches the model.\n');
else
    fprintf(2, ['\nMISMATCH - the firmware is not computing what the model does.\n' ...
        '  Check, in this order: the gain echo above; the sign and order of\n' ...
        '  the state in corner_balance_control.c; CORNER_WHEEL_OMEGA_MAX and\n' ...
        '  CORNER_CMD_DEADBAND_RAD_S against the values used here.\n']);
end

figure('Name','Corner PIL vs model','Color','w');
subplot(3,1,1);
plot(t, ref_tilt, '-', t, pil_tilt, '--'); grid on;
ylabel('tilt [deg]'); legend('MATLAB model','firmware (PIL)','Location','best');
title('Corner processor-in-the-loop vs pure simulation');
subplot(3,1,2);
plot(t, ref_x(:,5:7), '-', t, pil_x(:,5:7), '--'); grid on;
ylabel('wheel \omega [rad/s]');
subplot(3,1,3);
plot(t, ref_u, '-', t, pil_u, '--'); grid on;
ylabel('\omega_{cmd} [rad/s]'); xlabel('t [s]');

end

%% -------- helpers --------
function dx = plant(x, u, a21, k, T, P)
    th = x(1:2); thd = x(3:4); w = x(5:7);
    phi = norm(th);
    if phi < 1e-6
        sc = 1 - phi^2/6;
    else
        sc = sin(phi)/phi;
    end
    dx = [ thd;
           a21*sc*th - (k/T)*P*(u - w);
           (u - w)/T ];
end

function x = rk4(x, u, a21, k, T, P, h, sub)
    for q = 1:sub
        k1 = plant(x,        u, a21,k,T,P);
        k2 = plant(x+h/2*k1, u, a21,k,T,P);
        k3 = plant(x+h/2*k2, u, a21,k,T,P);
        k4 = plant(x+h*k3,   u, a21,k,T,P);
        x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end
end

function Kd = local_gain(a21, k, T, P, Ts)
    % Recomputed here rather than by running corner_balance_model.m: that
    % script starts with `clear`, which would wipe this function's workspace.
    Z22 = zeros(2); Z23 = zeros(2,3); Z32 = zeros(3,2);
    A = [ Z22          eye(2)   Z23
          a21*eye(2)   Z22      (k/T)*P
          Z32          Z32      -(1/T)*eye(3) ];
    B = [ Z23; -(k/T)*P; (1/T)*eye(3) ];
    sysd = c2d(ss(A,B,eye(7),zeros(7,3)), Ts, 'zoh');
    Q = diag([500 500, 10 10, 0.02 0.02 0.02]);
    Kd = dlqr(sysd.A, sysd.B, Q, 0.1*eye(3));
end

function ok = wait_for(s, tag, tries)
    % Opening the port can reset the board, and its boot log is far longer than
    % a handful of lines, so this has to out-wait the whole banner rather than
    % giving up after a few reads. Re-ping periodically in case the board came
    % up before MATLAB was listening and its one startup PILREADY was missed.
    ok = false;
    for i = 1:tries
        try
            ln = readline(s);
        catch
            writeline(s, "PILPING"); continue;
        end
        if startsWith(strtrim(ln), tag), ok = true; return; end
        if mod(i, 10) == 0, writeline(s, "PILPING"); end
    end
end

function body = read_tagged(s, tag, tries)
    body = '';
    for i = 1:tries
        try
            ln = strtrim(readline(s));
        catch
            return;
        end
        if startsWith(ln, tag)
            body = char(extractAfter(ln, tag));
            return;
        end
        % anything else is console noise - keep looking. Be patient: a task
        % logging mid-exchange can put a dozen lines between the query and the
        % reply (BLE/WiFi bring-up did exactly that, 2026-09-28), so giving up
        % after a handful of lines reports a failure the board never had. The
        % firmware now silences logs in PIL mode; this is the second line of
        % defence.
    end
end
