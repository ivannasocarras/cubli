%% pil_edge_balance.m
% Processor-in-the-loop: MATLAB simulates the cube, the ESP32 runs the REAL
% firmware control law (balance_control.c), and the two exchange over serial
% once per control step.
%
%   MATLAB -> board :  PILQ,<theta>,<theta_dot>,<omega>
%   board -> MATLAB :  PILR,<omega_cmd>,<effort_pct>,<dir_cw>,<stopped>
%
% Then it re-runs the identical scenario purely in MATLAB and overlays them.
% If the curves sit on top of each other, the C implementation of the gains,
% signs, clamping and speed mapping is correct. If they diverge, there is a
% firmware bug - found from your desk, without the cube.
%
% Usage:
%   Flash with CUBLI_MODE = CUBLI_MODE_PIL, close any serial monitor, then
%   pil_edge_balance("COM7")
%
% This validates the control MATHS only. Timing, jitter, encoder quantization
% and the motor driver still need hardware.

function pil_edge_balance(port, theta0_deg)

if nargin < 1 || isempty(port)
    p = serialportlist("available");
    if isempty(p), error('No serial ports available.'); end
    port = p(1);
    fprintf('No port given, using %s\n', port);
end
if nargin < 2 || isempty(theta0_deg), theta0_deg = 5; end

%% -------- Plant parameters (must match edge_balance_model.m) --------
m=1.146; l=0.100; I1=0.0200; I2=0.000189; g=9.81;
T = 0.30; w_max = 800; fs = 200; Ts = 1/fs;
J = I1+I2; k = I2/J; a21 = m*g*l/J;

plant = @(x,u) [ x(2);
                 a21*sin(x(1)) - (k/T)*(u - x(3));
                 (u - x(3))/T ];

Tend = 3.0; nsteps = round(Tend/Ts); sub = 10; h = Ts/sub;

%% -------- Open the link --------
% The port closes when s goes out of scope as this function returns or errors,
% so no explicit cleanup handler is needed.
s = serialport(port, 115200, "Timeout", 5);
configureTerminator(s, "LF");
flush(s);

% Sync: ping until the board answers, so a mid-boot log burst can't be
% mistaken for a reply.
writeline(s, "PILPING");
if ~wait_for(s, "PILREADY", 20)
    error(['No PILREADY from the board. Check that it is flashed with ' ...
           'CUBLI_MODE_PIL and that no serial monitor holds the port.']);
end
fprintf('Board ready on %s. Running %d steps...\n', port, nsteps);

%% -------- PIL run --------
x = [theta0_deg*pi/180; 0; 0];
pil_x = zeros(nsteps,3); pil_u = zeros(nsteps,1);
t = (0:nsteps-1)'*Ts;

tic;
for i = 1:nsteps
    writeline(s, sprintf("PILQ,%.6f,%.6f,%.4f", x(1), x(2), x(3)));

    reply = read_tagged(s, "PILR,", 10);
    if isempty(reply)
        error('No PILR reply at step %d (t=%.3f s).', i, t(i));
    end
    v = sscanf(reply, '%f,%f,%f,%f');
    u = v(1);

    pil_x(i,:) = x.'; pil_u(i) = u;

    for q = 1:sub                       % RK4 with ZOH input
        k1=plant(x,u); k2=plant(x+h/2*k1,u); k3=plant(x+h/2*k2,u); k4=plant(x+h*k3,u);
        x = x + h/6*(k1+2*k2+2*k3+k4);
    end
end
el = toc;
fprintf('PIL run done in %.1f s (%.1f exchanges/s).\n', el, nsteps/el);

%% -------- Same scenario, pure MATLAB --------
% Gain recomputed here rather than loading a params script - those start with
% `clear`, which would wipe this function's workspace.
Kd = local_gain(a21,k,T,Ts);
x = [theta0_deg*pi/180; 0; 0];
ref_x = zeros(nsteps,3); ref_u = zeros(nsteps,1);
for i = 1:nsteps
    u = max(min(-Kd*x, w_max), -w_max);
    ref_x(i,:) = x.'; ref_u(i) = u;
    for q = 1:sub
        k1=plant(x,u); k2=plant(x+h/2*k1,u); k3=plant(x+h/2*k2,u); k4=plant(x+h*k3,u);
        x = x + h/6*(k1+2*k2+2*k3+k4);
    end
end

%% -------- Compare --------
d_theta = max(abs(pil_x(:,1)-ref_x(:,1)))*180/pi;
d_u     = max(abs(pil_u-ref_u));
fprintf('\nmax |theta| divergence : %.4f deg\n', d_theta);
fprintf('max |cmd|   divergence : %.2f rad/s\n', d_u);
if d_theta < 0.05 && d_u < 1.0
    fprintf('PASS - firmware control law matches the model.\n');
else
    fprintf(2,['MISMATCH - the firmware is not computing what the model does.\n' ...
        '  Check LQR_K, the sign of theta, the speed map, and the clamp\n' ...
        '  limits in balance_control.h against edge_balance_model.m.\n']);
end

figure('Name','PIL vs model','Color','w');
subplot(2,1,1); plot(t, ref_x(:,1)*180/pi, '-', t, pil_x(:,1)*180/pi, '--'); grid on;
ylabel('\theta [deg]'); legend('MATLAB model','firmware (PIL)','Location','best');
title('Processor-in-the-loop vs pure simulation');
subplot(2,1,2); plot(t, ref_u, '-', t, pil_u, '--'); grid on;
ylabel('\omega_{cmd} [rad/s]'); xlabel('t [s]');

end

%% -------- helpers --------
function ok = wait_for(s, tag, tries)
    ok = false;
    for i = 1:tries
        try
            ln = readline(s);
        catch
            writeline(s, "PILPING"); continue;
        end
        if startsWith(strtrim(ln), tag), ok = true; return; end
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
        % anything else is console noise - keep looking
    end
end

function Kd = local_gain(a21,k,T,Ts)
    A = [0 1 0; a21 0 k/T; 0 0 -1/T];
    B = [0; -k/T; 1/T];
    sysd = c2d(ss(A,B,eye(3),zeros(3,1)), Ts, 'zoh');
    Kd = dlqr(sysd.A, sysd.B, diag([500 10 0.02]), 0.1);
end
