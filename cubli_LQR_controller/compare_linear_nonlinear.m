%% compare_linear_nonlinear.m
% Tests how far the small-angle linearization holds. The same LQR gain K (from
% the linear model) closes the loop on BOTH:
%   - the linear model   x' = (A - B*K) x
%   - the true nonlinear model  x' = cubli_nl_plant(-K*x, x)
% for a sweep of initial tilt angles. Small tilt: the two agree. Large tilt:
% the nonlinear gravity torque makes them diverge, and eventually the linear-
% designed controller no longer recovers the real plant.

run(fullfile(fileparts(mfilename('fullpath')),'cubli_lqr_params.m'));

tilt_deg = [10 20 30 45 60];        % initial alpha = +tilt, beta = -tilt
tspan = [0 2];

figure('Name','Linear vs nonlinear closed loop','Color','w');
colors = lines(numel(tilt_deg));

for i = 1:numel(tilt_deg)
    th = tilt_deg(i)*pi/180;
    x0i = [0 0 0  th  -th  0 0 0]';

    % Linear closed loop
    [tL,xL] = ode45(@(t,x) (A-B*K)*x, tspan, x0i);
    % Nonlinear closed loop (same K, saturating to Vmax)
    [tN,xN] = ode45(@(t,x) cubli_nl_plant(sat(-K*x,Vmax), x), tspan, x0i);

    subplot(numel(tilt_deg),1,i); hold on; grid on;
    plot(tL, xL(:,4)*180/pi, '-',  'Color', colors(i,:), 'DisplayName','linear \alpha');
    plot(tN, xN(:,4)*180/pi, '--', 'Color', colors(i,:), 'DisplayName','nonlinear \alpha');
    ylabel(sprintf('%d deg', tilt_deg(i)));
    if i==1, title('\alpha recovery: linear (solid) vs nonlinear (dashed)'); legend('show'); end
    if i==numel(tilt_deg), xlabel('time [s]'); end
end

% one-line saturation helper
function y = sat(u,lim)
    y = max(min(u,lim),-lim);
end
