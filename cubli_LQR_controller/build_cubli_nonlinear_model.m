%% build_cubli_nonlinear_model.m
% Builds a Simulink model where the LQR gain K (designed on the LINEAR model)
% drives the true NONLINEAR plant (gravity torque ~ sin/cos, not linearized).
% Use it to see how far the small-angle linearization holds: at modest tilt the
% response matches the linear model; push x0 toward 45-60 deg and the nonlinear
% gravity makes the recovery differ (and eventually fail).
%
%   u = -K*x  ->  [ MATLAB Fcn: xdot = cubli_nl_plant(u,x) ]  ->  1/s  ->  x
%
% The plant is a MATLAB Function block calling cubli_nl_plant.m (same physics
% used by the ode45 comparison script), integrated by a single Integrator.

run(fullfile(fileparts(mfilename('fullpath')),'cubli_lqr_params.m'));

mdl = 'cubli_lqr_nonlinear';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);
open_system(mdl);

add = @(name,src,pos) add_block(src,[mdl '/' name],'Position',pos);

%% -------- Blocks --------
% Controller u = -K*x
add('Kctrl','simulink/Math Operations/Gain',[120 40 200 100]);
set_param([mdl '/Kctrl'],'Gain','-K','Multiplication','Matrix(K*u)');

% Voltage saturation (set Vmax ~ 24 in the params to expose actuator limits)
add('Vsat','simulink/Discontinuities/Saturation',[240 50 280 90]);
set_param([mdl '/Vsat'],'UpperLimit','Vmax','LowerLimit','-Vmax');
% Disable zero-crossing detection: when the aggressive gain drives the control
% deep into saturation, the solver otherwise chatters at the limit until the
% step size collapses.
set_param([mdl '/Vsat'],'ZeroCross','off');

% Nonlinear plant derivative as a MATLAB Function block
add('Plant','simulink/User-Defined Functions/MATLAB Function',[320 35 440 105]);
plantCode = sprintf(['function xdot = fcn(u, x)\n' ...
                     '%%#codegen\n' ...
                     'xdot = cubli_nl_plant(u, x);\n' ...
                     'end\n']);
% write the block's function body
sf = sfroot();
blk = sf.find('-isa','Stateflow.EMChart','Path',[mdl '/Plant']);
blk.Script = plantCode;

% Pin the input port sizes so Simulink can resolve the feedback loop's signal
% widths (the Integrator's width doesn't propagate backward before parse).
dat = blk.find('-isa','Stateflow.Data');
for k = 1:numel(dat)
    switch dat(k).Name
        case 'u', dat(k).Props.Array.Size = '3';
        case 'x', dat(k).Props.Array.Size = '8';
    end
end

% Integrator: x' -> x, with the paper's initial tilt
add('Int','simulink/Continuous/Integrator',[490 45 530 85]);
set_param([mdl '/Int'],'InitialCondition','x0');

% Scopes
add('Demux','simulink/Signal Routing/Demux',[580 30 585 140]);
set_param([mdl '/Demux'],'Outputs','8');
add('Mux_ang','simulink/Signal Routing/Mux',[650 45 655 85]);
set_param([mdl '/Mux_ang'],'Inputs','2');
add('Angles','simulink/Sinks/Scope',[700 50 730 80]);
add('Mux_whl','simulink/Signal Routing/Mux',[650 105 655 155]);
set_param([mdl '/Mux_whl'],'Inputs','3');
add('WheelSpeeds','simulink/Sinks/Scope',[700 110 730 140]);

%% -------- Wiring --------
add_line(mdl,'Kctrl/1','Vsat/1','autorouting','on');
add_line(mdl,'Vsat/1','Plant/1','autorouting','on');      % u  -> plant input port 1
add_line(mdl,'Int/1','Plant/2','autorouting','on');       % x  -> plant input port 2
add_line(mdl,'Plant/1','Int/1','autorouting','on');
add_line(mdl,'Int/1','Demux/1','autorouting','on');
add_line(mdl,'Int/1','Kctrl/1','autorouting','on');       % state feedback

add_line(mdl,'Demux/4','Mux_ang/1','autorouting','on');   % alpha
add_line(mdl,'Demux/5','Mux_ang/2','autorouting','on');   % beta
add_line(mdl,'Mux_ang/1','Angles/1','autorouting','on');
add_line(mdl,'Demux/6','Mux_whl/1','autorouting','on');
add_line(mdl,'Demux/7','Mux_whl/2','autorouting','on');
add_line(mdl,'Demux/8','Mux_whl/3','autorouting','on');
add_line(mdl,'Mux_whl/1','WheelSpeeds/1','autorouting','on');

%% -------- Solver + self-contained params + save --------
% Stiff solver: the closed loop has very fast motor modes (poles ~ -2.9e5),
% so an implicit solver takes ~100 steps where ode45 needs tens of thousands.
set_param(mdl,'Solver','ode15s','StopTime',num2str(Tstop));
set_param(mdl,'PreLoadFcn','cubli_lqr_params');
set_param(mdl,'InitFcn','cubli_lqr_params');
save_system(mdl);
fprintf('Built and saved %s.slx\n', mdl);
