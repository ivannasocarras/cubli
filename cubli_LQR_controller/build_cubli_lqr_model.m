%% build_cubli_lqr_model.m
% Simulink model of the Cubli LQR full-state-feedback
% regulator, then opens and runs it. 
%
% Closed loop:   u = u_ext - K*x ,  plant  x' = A x + B u ,  full-state output x
%
%   [u_ext] --(+)--> [Sat] --> [ Plant (A,B,I,0) ] --+--> [Demux] --> scopes
%             (-)                                     |
%              ^-------------- [ Gain K ] <-----------+   (state feedback)
%
% Requires the variables from cubli_lqr_params.m in the base workspace.

run(fullfile(fileparts(mfilename('fullpath')),'cubli_lqr_params.m'));

mdl = 'cubli_lqr';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);
open_system(mdl);

add = @(name,src,pos) add_block(src,[mdl '/' name],'Position',pos);

%% -------- Blocks --------
add('u_ext','simulink/Sources/Constant',[40 20 70 50]);
set_param([mdl '/u_ext'],'Value','[0;0;0]');            % reference / disturbance

add('Sum','simulink/Math Operations/Sum',[110 15 130 55]);
set_param([mdl '/Sum'],'Inputs','+-');                  % u_ext (+),  K*x (-)

add('Vsat','simulink/Discontinuities/Saturation',[160 15 200 55]);
set_param([mdl '/Vsat'],'UpperLimit','Vmax','LowerLimit','-Vmax');

add('Plant','simulink/Continuous/State-Space',[240 8 330 62]);
set_param([mdl '/Plant'], ...
    'A','A','B','B','C','eye(8)','D','zeros(8,3)','X0','x0');

add('Demux','simulink/Signal Routing/Demux',[380 5 385 115]);
set_param([mdl '/Demux'],'Outputs','8');

% State-feedback gain (drawn flowing right-to-left back to the Sum)
add('K_lqr','simulink/Math Operations/Gain',[240 130 330 180]);
set_param([mdl '/K_lqr'],'Gain','K','Multiplication','Matrix(K*u)', ...
    'Orientation','left');

% Angle scope: alpha (state 4), beta (state 5)
add('Mux_ang','simulink/Signal Routing/Mux',[450 25 455 65]);
set_param([mdl '/Mux_ang'],'Inputs','2');
add('Angles','simulink/Sinks/Scope',[500 30 530 60]);

% Wheel-speed scope: dthetaA/B/C (states 6,7,8)
add('Mux_whl','simulink/Signal Routing/Mux',[450 95 455 145]);
set_param([mdl '/Mux_whl'],'Inputs','3');
add('WheelSpeeds','simulink/Sinks/Scope',[500 100 530 130]);

%% -------- Wiring --------
add_line(mdl,'u_ext/1','Sum/1','autorouting','on');
add_line(mdl,'Sum/1','Vsat/1','autorouting','on');
add_line(mdl,'Vsat/1','Plant/1','autorouting','on');
add_line(mdl,'Plant/1','Demux/1','autorouting','on');

% state feedback: tap the state vector, through K, back to Sum's (-) input
add_line(mdl,'Plant/1','K_lqr/1','autorouting','on');
add_line(mdl,'K_lqr/1','Sum/2','autorouting','on');

% scopes
add_line(mdl,'Demux/4','Mux_ang/1','autorouting','on');   % alpha
add_line(mdl,'Demux/5','Mux_ang/2','autorouting','on');   % beta
add_line(mdl,'Mux_ang/1','Angles/1','autorouting','on');
add_line(mdl,'Demux/6','Mux_whl/1','autorouting','on');   % dthetaA
add_line(mdl,'Demux/7','Mux_whl/2','autorouting','on');   % dthetaB
add_line(mdl,'Demux/8','Mux_whl/3','autorouting','on');   % dthetaC
add_line(mdl,'Mux_whl/1','WheelSpeeds/1','autorouting','on');

%% -------- Solver + save --------
set_param(mdl,'Solver','ode45','StopTime',num2str(Tstop));

% Make the .slx self-contained: load the model parameters (A, B, K, x0, Vmax)
% automatically when the model is opened and before each simulation run, so you
% can just open cubli_lqr.slx and press Play without running any script first.
set_param(mdl,'PreLoadFcn','cubli_lqr_params');
set_param(mdl,'InitFcn','cubli_lqr_params');

save_system(mdl);
fprintf('Built and saved %s.slx\n', mdl);

% Uncomment to run headless and plot alpha/beta convergence:
% out = sim(mdl);
% Simulink.sdi.view;   % or open the Angles / WheelSpeeds scopes
