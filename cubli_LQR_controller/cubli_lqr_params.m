%% cubli_lqr_params.m
% Builds the linear state-space model of the corner-balancing Cubli and the LQR gain
%
% Run this file first to populate the base workspace with A, B, C, D, K, x0, ...
% build_cubli_lqr_model.m will then reference these in the Simulink blocks.
%
% States : x  = [ dalpha  dbeta  dgamma  alpha  beta  dthetaA  dthetaB  dthetaC ]'
%          (angular rates of pitch/roll/yaw, pitch & roll angles, 3 wheel speeds)
% Inputs : u  = [ vA  vB  vC ]'                    (3 motor armature voltages)
% Outputs: y  = [ dgamma  alpha  beta  dthetaA  dthetaB  dthetaC ]'  (paper's C)

clear;

%% -------- Physical parameters (Table I) --------
Ix = 0.014484;      % body inertia about x  [kg m^2]
Iy = Ix;            % body inertia about y  [kg m^2]
Iz = 0.004026;      % body inertia about z  [kg m^2]
Iw = 0.000189;      % reaction-wheel inertia [kg m^2]
L  = 0.108;         % centroid height        [m]
m  = 1.146;         % total mass             [kg]
Kt = 0.0251;        % motor torque constant  [N m / A]  (= Ke for BLDC)
Rm = 0.0464;        % armature resistance    [ohm]
g  = 9.81;          % gravity                [m/s^2]

%% -------- State-space model (simplified, modelSelect = 0) --------
A = [ 0 0 0  m*g*L/(Iy-Iw)   0               sqrt(6)*Kt^2/(3*Rm*(Iy-Iw))  -sqrt(6)*Kt^2/(3*Rm*(Iy-Iw))  -sqrt(6)*Kt^2/(3*Rm*(Iy-Iw));
      0 0 0  0               m*g*L/(Ix-Iw)   0                             sqrt(2)*Kt^2/(2*Rm*(Ix-Iw))  -sqrt(2)*Kt^2/(2*Rm*(Ix-Iw));
      0 0 0  0               0              -sqrt(3)*Kt^2/(3*Rm*(Iz-Iw))  -sqrt(3)*Kt^2/(3*Rm*(Iz-Iw))  -sqrt(3)*Kt^2/(3*Rm*(Iz-Iw));
      1 0 0  0               0               0                             0                             0;
      0 1 0  0               0               0                             0                             0;
      0 0 0  0               0              -Kt^2/(Iw*Rm)                  0                             0;
      0 0 0  0               0               0                            -Kt^2/(Iw*Rm)                  0;
      0 0 0  0               0               0                             0                            -Kt^2/(Iw*Rm) ];

B = [ -sqrt(6)*Kt/(3*Rm*(Iy-Iw))   sqrt(6)*Kt/(6*Rm*(Iy-Iw))   sqrt(6)*Kt/(6*Rm*(Iy-Iw));
       0                          -sqrt(2)*Kt/(2*Rm*(Ix-Iw))   sqrt(2)*Kt/(2*Rm*(Ix-Iw));
      -sqrt(3)*Kt/(3*Rm*(Iz-Iw))  -sqrt(3)*Kt/(3*Rm*(Iz-Iw))  -sqrt(3)*Kt/(3*Rm*(Iz-Iw));
       0                           0                           0;
       0                           0                           0;
       Kt/(Rm*Iw)                  0                           0;
       0                           Kt/(Rm*Iw)                  0;
       0                           0                           Kt/(Rm*Iw) ];

% Paper's output matrix (drops dalpha, dbeta; keeps the rest). Used for the
% observability check and if you want the paper's exact y. The Simulink model
% instead outputs the full state (eye(8)) so all 8 states are available for
% full-state feedback.
C = [ 0 0 1 0 0 0 0 0;
      0 0 0 1 0 0 0 0;
      0 0 0 0 1 0 0 0;
      0 0 0 0 0 1 0 0;
      0 0 0 0 0 0 1 0;
      0 0 0 0 0 0 0 1 ];
D = zeros(6,3);

sys = ss(A,B,C,D);

%% -------- Sanity checks (paper Section IV-A) --------
fprintf('rank(ctrb) = %d  (8 => controllable)\n', rank(ctrb(A,B)));
fprintf('rank(obsv) = %d  (8 => observable)\n',   rank(obsv(A,C)));
fprintf('open-loop eigenvalues:\n'); disp(eig(A).');

%% -------- LQR design (paper Section IV-C) --------
Q = diag(100*ones(1,8));     % penalize all states
R = diag(0.01*ones(1,3));    % lightly penalize input => aggressive control
K = lqr(A,B,Q,R);            % u = -K x

fprintf('closed-loop eigenvalues (A-B*K):\n'); disp(eig(A-B*K).');

%% -------- Luenberger observer (paper Section IV-D) --------
% The paper solves an LMI (cvx) for L. Here we use the dual-LQR (Kalman-like)
% design instead, so no cvx toolbox is needed. The observer estimates all 8
% states from the reduced measurement y = C*x (which drops dalpha, dbeta):
%     xhat' = A*xhat + B*u + L*(y - C*xhat) = (A - L*C)*xhat + B*u + L*y
% Small Ro => trust the sensors => fast observer (A - L*C well into the LHP).
% Heavy weight on the unmeasured rates (states 1,2 = dalpha,dbeta) so the
% observer reconstructs them fast; otherwise those weakly-observable modes give
% slow (~ -1 rad/s) estimation poles that lag the controller.
Qo = diag([100 100 1 1 1 1 1 1]);   % process weighting
Ro = 1e-4*eye(6);                    % measurement weighting
L  = lqr(A', C', Qo, Ro)';
fprintf('observer eigenvalues (A-L*C):\n'); disp(eig(A-L*C).');

x0_obs = zeros(8,1);    % observer starts ignorant of the true tilt

%% -------- Simulation setup --------
% Initial tilt used by the paper's LQR test: alpha = +20 deg, beta = -30 deg.
x0 = [0 0 0  20/180*pi  -30/180*pi  0 0 0]';

% Voltage saturation limit for the Simulink Saturation block [V].
% Default is large so the base run reproduces the paper's linear result
% (Fig. 4) exactly. Set Vmax ~ 24 (or your 4S bus voltage) to see the
% controller hit real actuator limits at large initial tilt.
Vmax = 1e4;

Tstop = 1.0;    % simulation stop time [s]
