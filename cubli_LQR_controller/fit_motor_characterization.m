%% fit_motor_characterization.m
% Fits the CSV produced by the firmware's motor_characterization routine and
% turns it into the numbers the LQR model needs.
%
% Usage:
%   1. Flash the firmware with motor_characterization_task_start() in main.c
%   2. Capture the console:  idf.py monitor > <logfile>
%   3. fit_motor_characterization()          <- uses DEFAULT_LOG below
%      fit_motor_characterization('other.log')
%
% DEFAULT_LOG is the 2026-08-18 21:20 run: the newest capture, taken after the
% Y motor was fixed, and the only one with all three axes sweeping correctly.
% 20754 MCSV samples, axes 0/1/2 both directions, drive+release+brake.
% Earlier logs in cubli_firmware/ are partial or pre-fix -- do not fit them.
%
% What it answers:
%   - Is the wheel SPEED-controlled or TORQUE-controlled? If settled speed is
%     roughly proportional to commanded effort, the Nidec's internal driver is
%     regulating speed, and the LQR must command wheel acceleration (integrated
%     into a speed setpoint) rather than torque.
%   - Drag coefficient b and drive torque per effort level, from the spin-up
%     time constant and the release decay.
%
% Model assumed for one wheel:   Iw*dw/dt = tau_drive - b*w
%   spin-up : w(t) = w_ss*(1 - exp(-t/T)),  T = Iw/b,  tau_drive = b*w_ss
%   release : w(t) = w0*exp(-t/T)           (same T, no drive)

function fit_motor_characterization(logfile, Iw)

DEFAULT_LOG = fullfile(fileparts(mfilename('fullpath')), '..', ...
    'cubli_firmware', 'log.cubli_firmware.20260818212042.txt');
if nargin < 1 || isempty(logfile), logfile = DEFAULT_LOG; end
if ~isfile(logfile)
    error('Log not found: %s', logfile);
end
% Wheel inertia [kg m^2]. Replace with YOUR measured value -- every torque
% number below scales linearly with it. The drag time constants do not.
if nargin < 2 || isempty(Iw), Iw = 0.000189; end

%% -------- Parse --------
txt = readlines(logfile);
keep = contains(txt, 'MCSV,');
rows = extractAfter(txt(keep), 'MCSV,');          % strip any console prefix
rows = rows(~startsWith(rows, 'axis'));           % drop the header row

parts = split(rows, ',');
axis_id = str2double(parts(:,1));
dir_cw  = str2double(parts(:,2));
effort  = str2double(parts(:,3));
phase   = strtrim(parts(:,4));
t_s     = str2double(parts(:,5));
omega   = str2double(parts(:,7));

fprintf('Parsed %d samples from %s\n\n', numel(omega), logfile);

axes_present = unique(axis_id).';
names = {'X','Y','Z'};

fprintf('%-5s %-4s %-8s %10s %10s %10s %12s\n', ...
    'axis','dir','effort%','w_ss[rad/s]','T_up[s]','T_rel[s]','tau[mN*m]');
fprintf('%s\n', repmat('-',1,66));

summary = [];
figure('Name','Motor characterization','Color','w');

for a = axes_present
    for d = [1 0]
        sel_ad = (axis_id==a) & (dir_cw==d);
        lv = unique(effort(sel_ad)).';
        wss_list = []; eff_list = [];

        for e = lv
            % --- drive phase: settled speed + spin-up time constant ---
            s = sel_ad & (effort==e) & strcmp(phase,'drive');
            td = t_s(s); wd = omega(s);
            if numel(td) < 5, continue; end
            [td,ord] = sort(td); wd = wd(ord);

            w_ss = mean(wd(td > 0.7*max(td)));            % settle over last 30%
            T_up = time_to_63pct(td, wd, w_ss);

            % --- release phase: decay time constant (drag only) ---
            s2 = sel_ad & (effort==e) & strcmp(phase,'release');
            tr = t_s(s2); wr = omega(s2);
            [tr,ord2] = sort(tr); wr = wr(ord2);
            T_rel = decay_time_constant(tr, wr);

            % b from whichever time constant is available; torque = b*w_ss
            T_use = T_up; if ~isfinite(T_use) || T_use<=0, T_use = T_rel; end
            b     = Iw / T_use;
            tau   = b * w_ss;

            fprintf('%-5s %-4s %-8d %10.1f %10.3f %10.3f %12.2f\n', ...
                names{a+1}, ternary(d==1,'CW','CCW'), e, w_ss, T_up, T_rel, tau*1000);

            wss_list(end+1) = w_ss; %#ok<AGROW>
            eff_list(end+1) = e;    %#ok<AGROW>
            summary(end+1,:) = [a d e w_ss T_up T_rel tau]; %#ok<AGROW>
        end

        if ~isempty(eff_list)
            subplot(1,2,1); hold on; grid on;
            plot(eff_list, abs(wss_list), 'o-', ...
                'DisplayName', sprintf('%s %s', names{a+1}, ternary(d==1,'CW','CCW')));
        end
    end
end

subplot(1,2,1);
xlabel('commanded effort [%]'); ylabel('|settled speed| [rad/s]');
title('Steady-state: effort \rightarrow speed'); legend('show','Location','northwest');

%% -------- Verdict: speed-controlled or torque-controlled? --------
subplot(1,2,2); axis off;
if isempty(summary)
    fprintf('\nNo usable data parsed -- check the capture.\n'); return;
end
e = summary(:,3); w = abs(summary(:,4));
p = polyfit(e, w, 1);
resid = w - polyval(p, e);
R2 = 1 - sum(resid.^2)/sum((w-mean(w)).^2);

fprintf('\nLinear fit  |w_ss| = %.2f * effort%% + %.1f   (R^2 = %.3f)\n', p(1), p(2), R2);
if R2 > 0.9
    verdict = sprintf(['SPEED-CONTROLLED (R^2=%.2f).\n' ...
        'Settled speed tracks commanded duty, so the driver regulates speed.\n' ...
        'The LQR must output wheel ACCELERATION, integrated into a speed\n' ...
        'setpoint -- do NOT feed it torque directly.'], R2);
else
    verdict = sprintf(['NOT cleanly speed-controlled (R^2=%.2f).\n' ...
        'Inspect the curve before assuming either model.'], R2);
end
fprintf('\n%s\n', verdict);
text(0,0.5,verdict,'FontName','FixedWidth','Interpreter','none','VerticalAlignment','middle');

fprintf('\nMean drag b = %.3e N*m*s/rad   (Iw = %.3e kg*m^2)\n', ...
    Iw/mean(summary(isfinite(summary(:,5)) & summary(:,5)>0,5)), Iw);

%% -------- Brake timing: does the jump-up (EDGE mode) have a chance? --------
% The reaction impulse only lifts the cube if the wheel's momentum is dumped
% in far less time than the body takes to swing up. See jumpup_feasibility.m
% for where this budget comes from.
BODY_RISE_S = 0.28;                 % re-run jumpup_feasibility.m if geometry changes
budget = BODY_RISE_S/3;

fprintf('\n--- brake timing ---\n');
brake_phases = {'brake_coast','brake_hard'};
found_any = false;

for bp = brake_phases
    for a = axes_present
        s = (axis_id==a) & strcmp(phase,bp{1});
        if nnz(s) < 3, continue; end
        found_any = true;

        tb = t_s(s); wb = omega(s); cb = str2double(parts(s,6));
        [tb,ord] = sort(tb); wb = wb(ord); cb = cb(ord);

        w_start = max(abs(wb(1:min(3,end))));
        idx = find(cb == 0, 1);                     % first empty sample window
        if isempty(idx)
            fprintf('%-5s %-12s from %5.0f rad/s: still turning at end of window\n', ...
                names{a+1}, bp{1}, w_start);
        else
            fprintf('%-5s %-12s from %5.0f rad/s: stopped in %5.0f ms   %s\n', ...
                names{a+1}, bp{1}, w_start, tb(idx)*1000, ...
                ternary(tb(idx) <= budget, 'OK for jump-up', 'TOO SLOW for jump-up'));
        end
    end
end

if ~found_any
    fprintf(['(no brake phases in this log - reflash with the current\n' ...
             ' motor_characterization.c, which adds them)\n']);
else
    fprintf(['budget is %.0f ms (body takes ~%.2f s to swing up).\n' ...
        'brake_hard is the one that matters: brake_coast is the PWM ramp-down\n' ...
        'and is not what a jump-up would use.\n'], budget*1000, BODY_RISE_S);
end

end

%% -------- helpers --------
function T = time_to_63pct(t, w, w_ss)
% First-order rise: time to reach 63.2% of the settled value.
T = NaN;
if w_ss == 0, return; end
target = 0.632*w_ss;
if w_ss > 0, idx = find(w >= target, 1); else, idx = find(w <= target, 1); end
if ~isempty(idx), T = t(idx); end
end

function T = decay_time_constant(t, w)
% Log-linear fit of the coast-down; only uses samples above the noise floor.
T = NaN;
if numel(t) < 5, return; end
w0 = mean(w(1:min(3,end)));
if abs(w0) < 1e-6, return; end
good = (abs(w) > 0.15*abs(w0)) & (sign(w) == sign(w0));
if nnz(good) < 4, return; end
c = polyfit(t(good), log(abs(w(good))), 1);
if c(1) < 0, T = -1/c(1); end
end

function out = ternary(c,a,b)
if c, out = a; else, out = b; end
end
