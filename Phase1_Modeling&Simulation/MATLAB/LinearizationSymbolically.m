syms theta(t) thetadot(t) phi(t) phidot(t)
syms tauT(t) tauP(t)
syms alpha beta gamma delta positive

assumeAlso(alpha*beta>gamma^2)
% Shortcuts
deno = alpha*beta-gamma^2+(beta^2+gamma^2)*sin(theta(t))^2;
s = sin(theta(t));
c = cos(theta(t));
tau = [tauP(t);tauT(t)];

% Integration Model
x = [phi(t);phidot(t);theta(t);thetadot(t)];
xdot(1) = phidot(t);
xdot(2) = (1/deno)*(beta*gamma*(s^2-1)*s*phidot(t)^2-2*beta^2 ...
 *c*s*phidot(t)*thetadot(t)+beta*gamma*s*thetadot(t)^2 ...
 -gamma*delta*c*s+beta*tauP(t)-gamma*c*tauT(t));
xdot(3) = thetadot(t);
xdot(4) = (1/deno)*(beta*(alpha + beta*s^2)*c*s*phidot(t)^2 ...
    + 2*beta*gamma*(1 - s^2)*s*phidot(t)*thetadot(t) ...
    - gamma^2*c*s*thetadot(t)^2 + delta*(alpha + beta*s^2)*s ...
    - gamma*c*tauP(t) + (alpha + beta*s^2)*tauT(t));

xdot = xdot(:);

% Find Equilibrium Points
syms theta0;
eq1 = xdot == 0;
x0 =[0;0;theta0;0];
tau0 = 0;
eq_equilibrium = simplify(subs(eq1, [x; tauP(t); tauT(t)], [x0; 0; 0]));
theta_eq = solve(eq_equilibrium, theta0,"ReturnConditions",true);
theta0_vals = [0;pi];

% Linearize at equilibrium points tauP = 0
A = jacobian(xdot,x);
B = jacobian(xdot,tau);

variables = [x;tau];
up = [0;0;0;0;0;0];
down = [0;0;sym(pi);0;0;0];

A_up = simplify(subs(A,variables,up)) %[output:7b157e33]
B_up = simplify(subs(B,variables,up)) %[output:33545bca]
eigan_up = eig(A_up)' %[output:560f9c68]

A_down = simplify(subs(A,variables,down)) %[output:1972f9eb]
B_down = simplify(subs(B,variables,down)) %[output:4d747b25]
eigan_down = eig(A_down)' %[output:45fab150]

% Controllability
b_up = B_up(:,1);
CNTRL = @(A,b) [b,A*b,A^2*b,A^3*b];
Cntrl_rank_up = rank(CNTRL(A_up,b_up)) %[output:89a01544]

CNTRL_gamma0 = subs(CNTRL(A_up,b_up),gamma,0);
Cntrl_rank_up_uncoupled = rank(CNTRL_gamma0) %[output:16f4ce41]

% Observability 
C = [1 0 0 0; 0 0 1 0]; %[output:9fdcd919]
Observ = @(A,C) [C; C*A; C*A^2;C*A^3];
Obs_rank_up = rank(Observ(A_up,C)) %[output:1369382c]


%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright","rightPanelPercent":38.9}
%---
%[output:7b157e33]
%   data: {"dataType":"symbolic","outputData":{"name":"A_up","value":"$$ \\left(\\begin{array}{cccc}\n0 & 1 & 0 & 0\\\\\n0 & 0 & -\\frac{\\delta \\,\\gamma }{\\alpha \\,\\beta -\\gamma^2 } & 0\\\\\n0 & 0 & 0 & 1\\\\\n0 & 0 & \\frac{\\alpha \\,\\delta }{\\alpha \\,\\beta -\\gamma^2 } & 0\n\\end{array}\\right) $$"}}
%---
%[output:33545bca]
%   data: {"dataType":"symbolic","outputData":{"name":"B_up","value":"$$ \\left(\\begin{array}{cc}\n0 & 0\\\\\n\\frac{\\beta }{\\alpha \\,\\beta -\\gamma^2 } & -\\frac{\\gamma }{\\alpha \\,\\beta -\\gamma^2 }\\\\\n0 & 0\\\\\n-\\frac{\\gamma }{\\alpha \\,\\beta -\\gamma^2 } & \\frac{\\alpha }{\\alpha \\,\\beta -\\gamma^2 }\n\\end{array}\\right) $$"}}
%---
%[output:560f9c68]
%   data: {"dataType":"symbolic","outputData":{"name":"eigan_up","value":"$$ \\left(\\begin{array}{cccc}\n0 & 0 & \\frac{\\sqrt{\\alpha }\\,\\sqrt{\\delta }}{\\sqrt{\\alpha \\,\\beta -\\gamma^2 }} & -\\frac{\\sqrt{\\alpha }\\,\\sqrt{\\delta }}{\\sqrt{\\alpha \\,\\beta -\\gamma^2 }}\n\\end{array}\\right) $$"}}
%---
%[output:1972f9eb]
%   data: {"dataType":"symbolic","outputData":{"name":"A_down","value":"$$ \\left(\\begin{array}{cccc}\n0 & 1 & 0 & 0\\\\\n0 & 0 & -\\frac{\\delta \\,\\gamma }{\\alpha \\,\\beta -\\gamma^2 } & 0\\\\\n0 & 0 & 0 & 1\\\\\n0 & 0 & -\\frac{\\alpha \\,\\delta }{\\alpha \\,\\beta -\\gamma^2 } & 0\n\\end{array}\\right) $$"}}
%---
%[output:4d747b25]
%   data: {"dataType":"symbolic","outputData":{"name":"B_down","value":"$$ \\left(\\begin{array}{cc}\n0 & 0\\\\\n\\frac{\\beta }{\\alpha \\,\\beta -\\gamma^2 } & \\frac{\\gamma }{\\alpha \\,\\beta -\\gamma^2 }\\\\\n0 & 0\\\\\n\\frac{\\gamma }{\\alpha \\,\\beta -\\gamma^2 } & \\frac{\\alpha }{\\alpha \\,\\beta -\\gamma^2 }\n\\end{array}\\right) $$"}}
%---
%[output:45fab150]
%   data: {"dataType":"symbolic","outputData":{"name":"eigan_down","value":"$$ \\left(\\begin{array}{cccc}\n0 & 0 & \\frac{\\sqrt{\\alpha }\\,\\sqrt{\\delta }\\,\\mathrm{i}}{\\sqrt{\\alpha \\,\\beta -\\gamma^2 }} & -\\frac{\\sqrt{\\alpha }\\,\\sqrt{\\delta }\\,\\mathrm{i}}{\\sqrt{\\alpha \\,\\beta -\\gamma^2 }}\n\\end{array}\\right) $$"}}
%---
%[output:89a01544]
%   data: {"dataType":"textualVariable","outputData":{"name":"Cntrl_rank_up","value":"4"}}
%---
%[output:16f4ce41]
%   data: {"dataType":"textualVariable","outputData":{"name":"Cntrl_rank_up_uncoupled","value":"2"}}
%---
%[output:9fdcd919]
%   data: {"dataType":"matrix","outputData":{"columns":4,"name":"C","rows":2,"type":"double","value":[["1","0","0","0"],["0","0","1","0"]]}}
%---
%[output:1369382c]
%   data: {"dataType":"textualVariable","outputData":{"name":"Obs_rank_up","value":"4"}}
%---
