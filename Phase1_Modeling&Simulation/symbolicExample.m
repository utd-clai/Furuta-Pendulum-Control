syms theta(t) phi(t) tau_phi(t) tau_theta(t)
thetadot(t) = diff(theta(t),t);
phidot(t) = diff(phi(t),t);
syms la lp M g J

x = la*cos(phi(t)) - lp*sin(phi(t))*sin(theta(t));
y = la*sin(phi(t)) + lp*cos(phi(t))*sin(theta(t));
z = lp*cos(theta(t));
position = [x; y; z];
velocity = diff(position, t);

v_squared = simplify(velocity(1)^2 + velocity(2)^2 + velocity(3)^2);

T = (1/2)*J*phidot(t)^2+(1/2)*M*v_squared;
V = M*g*z;
L = simplify(T - V);

L_theta = diff(L,theta(t));
L_thetadot = diff(L,thetadot(t));
EL_theta = simplify(diff(L_thetadot,t) - L_theta == tau_theta);

L_phi = diff(L,phi(t));
L_phidot = diff(L,phidot(t));
EL_phi = simplify(diff(L_phidot,t) - L_phi == tau_phi);

syms alpha beta gamma delta

alpha_sub = J+M*la^2;
beta_sub = M*lp^2;
gamma_sub = M*la*lp;
delta_sub = M*g*lp;

D = [alpha + beta*sin(theta(t))^2, gamma*cos(theta);
     gamma*cos(theta), beta];
C = [beta*sin(theta(t))*cos(theta(t))*thetadot(t), ...
    beta*sin(theta(t))*cos(theta(t))*phidot(t) ...
    - gamma*sin(theta)*thetadot(t);
    -beta*sin(theta(t))*cos(theta(t))*phidot(t), 0];
g = [0; -delta*sin(theta)];
tau = [tau_phi,tau_theta];

N = simplify(diff(D,t) - 2*C);
skew_check = simplify(N + N.')