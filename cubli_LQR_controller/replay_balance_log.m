%% replay_balance_log.m
% Takes a BCSV log from balance_task and (a) plots the run, (b) fits the
% model's two physical parameters from the measured data, so edge_balance_model.m
% can be corrected from reality instead of from estimates.
%
% Usage:
%   idf.py monitor > balance_run.log      (with CUBLI_MODE = BALANCE)
%   replay_balance_log('balance_run.log')
%
% The plant the firmware is actually running on is
%       theta'' = a21*sin(theta) - (k/T)*(u - omega)
% Every quantity on the right is logged, and theta'' can be differentiated
% from the logged gyro rate, so a21 and (k/T) drop straight out of a linear
% least squares - no optimizer, no guessing at inertias.
%
%       theta'' = [ sin(theta) , -(u - omega) ] * [ a21 ; k/T ]

function replay_balance_log(logfile)

if nargin < 1 || isempty(logfile), logfile = 'balance_run.log'; end

STATE_ACTIVE = 2;   % must match balance_state_t in balance_task.h

%% -------- Parse --------
txt  = readlines(logfile);
rows = extractAfter(txt(contains(txt,'BCSV,')), 'BCSV,');
rows = rows(~startsWith(rows,'t_s'));
p    = split(rows, ',');

t         = str2double(p(:,1));
state     = str2double(p(:,2));
theta     = str2double(p(:,3));
theta_dot = str2double(p(:,4));
omega     = str2double(p(:,5));
omega_cmd = str2double(p(:,6));

fprintf('Parsed %d samples (%.1f s), %d in ACTIVE.\n', ...
    numel(t), max(t)-min(t), nnz(state==STATE_ACTIVE));

%% -------- Plot the run --------
figure('Name','Balance run','Color','w');
ax(1)=subplot(4,1,1); plot(t, theta*180/pi); grid on; ylabel('\theta [deg]');
title('Logged balance run'); yline(0,'r--');
ax(2)=subplot(4,1,2); plot(t, theta_dot); grid on; ylabel('\theta dot [rad/s]');
ax(3)=subplot(4,1,3); plot(t, omega, t, omega_cmd,'--'); grid on;
ylabel('\omega [rad/s]'); legend('measured','commanded','Location','best');
ax(4)=subplot(4,1,4); stairs(t, state); grid on; ylabel('state'); xlabel('t [s]');
yticks(0:3); yticklabels({'CAPTURE','IDLE','ACTIVE','FAULT'});
linkaxes(ax,'x');

%% -------- Fit a21 and k/T from the data --------
act = (state == STATE_ACTIVE);
if nnz(act) < 50
    fprintf(2,'\nNot enough ACTIVE samples to fit -- get a longer balancing run.\n');
    return;
end

ta = t(act); th = theta(act); thd = theta_dot(act);
w  = omega(act); u = omega_cmd(act);

% theta'' by differentiating the measured rate. The rate is already a direct
% gyro reading (not itself a derivative), so one smoothed difference is enough.
thd_s = movmean(thd, 5);
thdd  = gradient(thd_s, ta);

% Trim the ends: gradient() is one-sided there and the transients into/out of
% ACTIVE are not representative.
n = numel(ta); keep = false(n,1); keep(6:n-5) = true;
if nnz(keep) < 30, fprintf(2,'\nToo few interior samples to fit.\n'); return; end

A_ls = [ sin(th(keep)), -(u(keep) - w(keep)) ];
b_ls = thdd(keep);
prm  = A_ls \ b_ls;
a21_fit = prm(1);
kT_fit  = prm(2);

pred = A_ls*prm;
R2   = 1 - sum((b_ls-pred).^2)/sum((b_ls-mean(b_ls)).^2);

fprintf('\n--- fitted from hardware ---\n');
fprintf('a21 = m*g*l/J   = %8.3f  1/s^2      (fall rate %.2f rad/s)\n', a21_fit, sqrt(max(a21_fit,0)));
fprintf('k/T = I2/(J*T)  = %8.5f  1/s        (control authority)\n', kT_fit);
fprintf('fit quality R^2 = %.3f\n', R2);

if R2 < 0.5
    fprintf(2,['\nWARNING: poor fit. Likely causes: not enough excitation (the\n' ...
        '  cube barely moved), a wrong balance offset, or the wheel speed sign\n' ...
        '  disagreeing with the command sign.\n']);
end
if a21_fit <= 0
    fprintf(2,['\nWARNING: a21 came out <= 0, which is not physical for an\n' ...
        '  inverted pendulum. Check the sign convention on theta.\n']);
end

fprintf(['\nPut these in edge_balance_model.m and re-run it:\n' ...
    '  a21 measured  -> choose m,l,I1,I2 consistent with a21 = m*g*l/J\n' ...
    '  k/T measured  -> %.5f  (use it directly in A(2,3) and -B(2))\n'], kT_fit);

end
