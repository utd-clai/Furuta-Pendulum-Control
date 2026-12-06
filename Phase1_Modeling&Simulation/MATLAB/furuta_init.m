% Run before most code.
% Initial Conditions
x0 = [0;0;deg2rad(10);0];
tauT_sig = 0;
tauP_sig = 0;

% Physical Parameters
la = 0.25;              % Motor shaft to pendulum hinge (m)
lp = 0.4125;              % Pendulum hinge to tip (m)
ma = 0.072;
mp = 0.00775;
J = 9.72e-5;
M = 0.02025;
g = 9.81;

% Model Parameters
alpha = J + (M + ma/3 + mp)*la^2;
beta  = (M + mp/3)*lp^2;
gamma = (M + mp/2)*la*lp;
delta = (M + mp/2)*g*lp;
d = alpha*beta - gamma^2;

lockArm = false;   % Set true to lock arm

parameters = [alpha, beta, gamma, delta, lockArm];

% Full State Feedback Parameters
omega1 = 4;
omega2 = 8;
damp1 = 0.7;
damp2 = 0.7;


%Friction and motor Parameters

%kc = 0.010;   % Coulomb's friction torque
kc = 0;   % Coulomb's friction torque
kv = 1e-4;  % Viscous Friction
frictionParameters = [kc,kv];


% A and B for each equilibrium point
% Upright equilibrium: theta = 0
A_up = [0  1   0               0;
    0  -beta*kv/d  -gamma*delta/d   0;
    0  0   0               1;
    0  gamma*kv/d   alpha*delta/d   0];

B_up = [0          0;
    beta/d    -gamma/d;
    0          0;
    -gamma/d    alpha/d];
b_up = B_up(:,1);

A_up_eig = eig(A_up);

% Downward equilibrium: theta = pi
A_down = [0  1   0               0;
    0  -beta*kv/d  -gamma*delta/d   0;
    0  0   0               1;
    0  -gamma*kv/d   -alpha*delta/d   0];

B_down = [0         0;
    beta/d    gamma/d;
    0         0;
    gamma/d   alpha/d];
A_down_eig = eig(A_down);

% Feedback Equations
lphi = -(omega1^2*omega2^2*(alpha*beta-gamma^2))/delta;
lphidot = -(omega1*omega2*(-2*damp2*gamma^2*omega1-2*damp1*gamma^2*omega2 ...
    +2*alpha*beta*damp2*omega1+2*alpha*beta*damp1*omega2)+delta*kv)/delta;
ltheta = -alpha*delta/gamma ...
    -(alpha*beta-gamma^2)/gamma ...
    *(beta/delta*omega1^2*omega2^2 ...
    +omega1^2+omega2^2+4*omega1*omega2*damp1*damp2);
lthetadot = -(2*(alpha*beta-gamma^2)*(beta*damp2*omega1^2*omega2 ...
    +beta*damp1*omega1*omega2^2+damp1*delta*omega1+damp2*delta*omega2))/(delta*gamma);

L = [lphi lphidot ltheta lthetadot];
% Verification
A_cl = A_up - b_up*L;
poles = [-damp1*omega1 + omega1*sqrt(damp1^2-1), ...
    -damp1*omega1 - omega1*sqrt(damp1^2-1), ...
    -damp2*omega2 + omega2*sqrt(damp2^2-1), ...
    -damp2*omega2 - omega2*sqrt(damp2^2-1)];

L_verify = place(A_up,b_up,poles);
