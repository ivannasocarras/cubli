function xdot = cubli_nl_plant(u, x)
%#codegen
% CUBLI_NL_PLANT  Nonlinear state derivative of the corner-balancing Cubli.
%
%   xdot = cubli_nl_plant(u, x)
%     u : [vA; vB; vC]                      motor voltages (3x1)
%     x : [da db dg a b dthA dthB dthC]'    state (8x1)
%
% This is the simplified model of the paper (Section III-F) BEFORE the
% small-angle linearization. It is built from exactly the same A and B as
% cubli_lqr_params.m, with only the gravity torques kept nonlinear:
%
%     linear model : gravity ~ m g L * alpha            (and * beta)
%     here         : gravity   m g L * sin(a)*cos(b)    (and sin(b)*cos(a))
%
% Because d/da[sin(a)cos(b)]=1 and d/db[...]=0 at the origin, the Jacobian of
% this function at x=0 equals the linear A exactly. So the LQR gain designed on
% (A,B) is being tested on a plant that agrees with it to first order -- the
% honest test of how far the linearization holds at large tilt.

% --- Physical parameters (Table I) ---
Ix = 0.014484; Iy = Ix; Iz = 0.004026; Iw = 0.000189;
Lc = 0.108; m = 1.146; Kt = 0.0251; Rm = 0.0464; g = 9.81;

% --- Same A, B as cubli_lqr_params.m ---
A = [ 0 0 0  m*g*Lc/(Iy-Iw)  0               sqrt(6)*Kt^2/(3*Rm*(Iy-Iw))  -sqrt(6)*Kt^2/(3*Rm*(Iy-Iw))  -sqrt(6)*Kt^2/(3*Rm*(Iy-Iw));
      0 0 0  0               m*g*Lc/(Ix-Iw)  0                             sqrt(2)*Kt^2/(2*Rm*(Ix-Iw))  -sqrt(2)*Kt^2/(2*Rm*(Ix-Iw));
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

% Strip the linear gravity terms; inject the nonlinear versions below.
A(1,4) = 0;
A(2,5) = 0;

a = x(4); b = x(5);
grav = zeros(8,1);
grav(1) = m*g*Lc/(Iy-Iw) * sin(a)*cos(b);
grav(2) = m*g*Lc/(Ix-Iw) * sin(b)*cos(a);

xdot = A*x + B*u + grav;
end
