%% build_cubli_observer_model.m
% Builds a Simulink model of the LQR controller driven by a Luenberger
% observer (paper Section IV-D). The controller uses the ESTIMATED state xhat,
% not the true state -- so this is the realistic case where dalpha, dbeta are
% not measured and must be reconstructed from y = C*x.
%
%   u = -K*xhat
%   plant :    x'    = A x    + B u ,   y = C x           (6 measured outputs)
%   observer:  xhat' = A xhat + B u + L (y - C xhat)
%
% The plant starts tilted (x0), the observer starts at zero (x0_obs), and the
% EstError scope shows the estimation error decaying to zero while the Angles
% scope shows the cube still balancing.

run(fullfile(fileparts(mfilename('fullpath')),'cubli_lqr_params.m'));

mdl = 'cubli_lqr_observer';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);
open_system(mdl);

add = @(name,src,pos) add_block(src,[mdl '/' name],'Position',pos);

%% -------- Blocks --------
% Plant: outputs the full state x (for the true-state scope and feedback error)
add('Plant','simulink/Continuous/State-Space',[300 40 380 100]);
set_param([mdl '/Plant'],'A','A','B','B','C','eye(8)','D','zeros(8,3)','X0','x0');

% Measurement y = C*x (paper's 6-row C)
add('Cmeas','simulink/Math Operations/Gain',[430 55 480 95]);
set_param([mdl '/Cmeas'],'Gain','C','Multiplication','Matrix(K*u)');

% Stack [u; y] into the 9-wide observer input
add('Mux_obs','simulink/Signal Routing/Mux',[540 120 545 210]);
set_param([mdl '/Mux_obs'],'Inputs','2');

% Observer: xhat' = (A-L*C) xhat + [B L]*[u;y]
add('Observer','simulink/Continuous/State-Space',[600 130 700 200]);
set_param([mdl '/Observer'], ...
    'A','A-L*C','B','[B L]','C','eye(8)','D','zeros(8,9)','X0','x0_obs');

% Controller: u = -K*xhat
add('Kctrl','simulink/Math Operations/Gain',[300 250 380 310]);
set_param([mdl '/Kctrl'],'Gain','-K','Multiplication','Matrix(K*u)','Orientation','left');

% Estimation error e = x - xhat
add('Err','simulink/Math Operations/Sum',[760 130 780 170]);
set_param([mdl '/Err'],'Inputs','+-');
add('EstError','simulink/Sinks/Scope',[820 135 850 165]);

% True-angle scope (alpha, beta)
add('Demux_x','simulink/Signal Routing/Demux',[430 130 435 240]);
set_param([mdl '/Demux_x'],'Outputs','8');
add('Mux_ang','simulink/Signal Routing/Mux',[500 150 505 190]);
set_param([mdl '/Mux_ang'],'Inputs','2');
add('Angles','simulink/Sinks/Scope',[540 155 570 185]);

%% -------- Wiring --------
% control signal u -> plant and observer
add_line(mdl,'Kctrl/1','Plant/1','autorouting','on');
add_line(mdl,'Kctrl/1','Mux_obs/1','autorouting','on');

% plant state x -> measurement, error, true-angle demux
add_line(mdl,'Plant/1','Cmeas/1','autorouting','on');
add_line(mdl,'Plant/1','Err/1','autorouting','on');
add_line(mdl,'Plant/1','Demux_x/1','autorouting','on');

% measurement y -> observer input stack
add_line(mdl,'Cmeas/1','Mux_obs/2','autorouting','on');
add_line(mdl,'Mux_obs/1','Observer/1','autorouting','on');

% observer estimate xhat -> controller and error
add_line(mdl,'Observer/1','Kctrl/1','autorouting','on');
add_line(mdl,'Observer/1','Err/2','autorouting','on');

% scopes
add_line(mdl,'Err/1','EstError/1','autorouting','on');
add_line(mdl,'Demux_x/4','Mux_ang/1','autorouting','on');   % alpha
add_line(mdl,'Demux_x/5','Mux_ang/2','autorouting','on');   % beta
add_line(mdl,'Mux_ang/1','Angles/1','autorouting','on');

%% -------- Solver + self-contained params + save --------
set_param(mdl,'Solver','ode45','StopTime',num2str(Tstop));
set_param(mdl,'PreLoadFcn','cubli_lqr_params');
set_param(mdl,'InitFcn','cubli_lqr_params');
save_system(mdl);
fprintf('Built and saved %s.slx\n', mdl);
