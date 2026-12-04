syms ma la mp lp theta(t) phi(t) thetadot(t) phidot(t) Tp

v_squared = (la^2+lp^2*sin(theta(t))^2)*phidot(t)^2+2*la*lp*cos(theta(t))...
    *phidot(t)*thetadot(t)+lp^2*thetadot(t)^2;

Tp_eq = simplify((1/2)*(mp/lp)*int(v_squared,lp,[0 lp])) == Tp;
Tp_eq = Tp_eq*2;
Tp_eq = collect(Tp_eq,[theta(t) phi(t) thetadot(t) phidot(t)])