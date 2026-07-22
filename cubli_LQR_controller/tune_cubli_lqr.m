%% tune_cubli_lqr.m
% Q/R tuning study: how the LQR weights trade recovery speed against control
% effort (peak motor voltage) and peak reaction-wheel speed. Simulates the
% linear closed loop from the paper's initial tilt for several weight choices
% and reports a comparison table + overlaid plots.
%
% Intuition:
%   - Larger R  => voltage penalized more => gentler, slower recovery.
%   - Larger Q on the wheel-speed states (6,7,8) => lower peak wheel speed.

run(fullfile(fileparts(mfilename('fullpath')),'cubli_lqr_params.m'));

t = 0:0.002:1.5;

% name, Q diagonal, R diagonal
presets = {
    'Aggressive (paper)', 100*ones(1,8),                 0.01*ones(1,3)
    'Moderate',           100*ones(1,8),                 0.1*ones(1,3)
    'Gentle',             100*ones(1,8),                 1.0*ones(1,3)
    'Low-wheel-speed',    [100 100 100 100 100 50 50 50], 0.01*ones(1,3)
};

fprintf('\n%-20s %12s %12s %14s %14s\n', ...
    'Preset','Kgain norm','settle a,b[s]','peak |V|[V]','peak wheel[rad/s]');
fprintf('%s\n', repmat('-',1,76));

figure('Name','LQR Q/R tuning','Color','w');
colors = lines(size(presets,1));

for i = 1:size(presets,1)
    Qi = diag(presets{i,2});
    Ri = diag(presets{i,3});
    Ki = lqr(A,B,Qi,Ri);

    sysCL = ss(A-B*Ki, zeros(8,1), eye(8), 0);
    x = initial(sysCL, x0, t);          % x is (numel(t) x 8)

    u   = -(Ki*x.').';                  % control history (numel(t) x 3)
    ab  = x(:,4:5);                     % alpha, beta
    wsp = x(:,6:8);                     % wheel speeds

    % 2% settling time of both angles
    thr = 0.02*max(abs(x0(4:5)));
    outside = any(abs(ab) > thr, 2);
    ts = t(find(outside,1,'last'));
    if isempty(ts), ts = 0; end

    fprintf('%-20s %12.1f %12.3f %14.1f %14.1f\n', ...
        presets{i,1}, norm(Ki), ts, max(abs(u(:))), max(abs(wsp(:))));

    subplot(2,1,1); hold on;
    plot(t, ab(:,1)*180/pi, 'Color', colors(i,:), 'DisplayName', presets{i,1});
    subplot(2,1,2); hold on;
    plot(t, max(abs(wsp),[],2), 'Color', colors(i,:), 'DisplayName', presets{i,1});
end

subplot(2,1,1); grid on; ylabel('\alpha [deg]');
title('Pitch angle recovery'); legend('show','Location','northeast');
subplot(2,1,2); grid on; ylabel('max |wheel speed| [rad/s]');
xlabel('time [s]'); title('Peak reaction-wheel speed');
