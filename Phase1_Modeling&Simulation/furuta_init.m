% Run before most code.
% Initial Conditions
x0 = [0;0;deg2rad(90);0];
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

lockArm = false;   % Set true to lock arm

parameters = [alpha, beta, gamma, delta, lockArm];

d = alpha*beta - gamma^2;

%Friction and motor Parameters
tauC = 0.010;   % Coulomb's friction torque
tauV = 1e-4;  % Viscous Friction
frictionParameters = [tauC,tauV];
