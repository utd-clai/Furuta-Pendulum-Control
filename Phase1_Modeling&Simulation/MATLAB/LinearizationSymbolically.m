
syms theta(t) theta_dot(t) phi(t) phi_dot(t)
syms tauT(t) tauP(t)
syms alpha beta gamma delta positive

assumeAlso(alpha*beta>gamma^2)
% Shortcuts
deno = alpha*beta-gamma^2+(beta^2+gamma^2)*sin(theta(t))^2;
sine = sin(theta(t));
c = cos(theta(t));
tau = [tauP(t);tauT(t)];

% Integration Model
x = [phi(t);phi_dot(t);theta(t);theta_dot(t)];
xdot(1) = phi_dot(t);
xdot(2) = (1/deno)*(beta*gamma*(sine^2-1)*sine*phi_dot(t)^2-2*beta^2 ...
 *c*sine*phi_dot(t)*theta_dot(t)+beta*gamma*sine*theta_dot(t)^2 ...
 -gamma*delta*c*sine+beta*tauP(t)-gamma*c*tauT(t));
xdot(3) = theta_dot(t);
xdot(4) = (1/deno)*(beta*(alpha + beta*sine^2)*c*sine*phi_dot(t)^2 ...
    + 2*beta*gamma*(1 - sine^2)*sine*phi_dot(t)*theta_dot(t) ...
    - gamma^2*c*sine*theta_dot(t)^2 + delta*(alpha + beta*sine^2)*sine ...
    - gamma*c*tauP(t) + (alpha + beta*sine^2)*tauT(t));

xdot = xdot(:);

% Add Viscous Friction
syms kv real
TauF = -kv*phi_dot(t);
xdot = subs(xdot,tauP(t),TauF+tauP(t));

% Add Motor Dynamics
% tau_u = kt/Rm*(V-km*phidot)
syms kt Rm km real
syms V(t)
tau_M(t) = kt/Rm*(V(t)-km*phi_dot(t));
xdot = subs(xdot,tauP(t),tau_M(t)) %[output:1a5096c7]
u = [V(t);tauT(t)];
variables = [x;tau];

% Find Equilibrium Points
syms theta0;
eq1 = xdot == 0;
x0 =[0;0;theta0;0];
V0 = 0;
eq_equilibrium = simplify(subs(eq1, variables, [x0; 0; 0]));
theta_eq = solve(eq_equilibrium, theta0,"ReturnConditions",true);
theta0_vals = [0;pi];

% Linearize at equilibrium points tauP = 0
A = jacobian(xdot,x);
B = jacobian(xdot,u);


up = [0;0;0;0;0;0];
down = [0;0;sym(pi);0;0;0];

A_up = simplify(subs(A,variables,up)) %[output:24347f22]
B_up = simplify(subs(B,variables,up)) %[output:065ae29e]
eigan_up = eig(A_up)' %[output:2dadf0c5]

A_down = simplify(subs(A,variables,down)) %[output:1ae25e8a]
B_down = simplify(subs(B,variables,down)) %[output:4726c485]
eigan_down = eig(A_down)' %[output:012e751a]

% Controllability
b_up = B_up(:,1);
b_down = B_down(:,1);
CNTRL = @(A,b) [b,A*b,A^2*b,A^3*b];
Cntrl_rank_up = rank(CNTRL(A_up,b_up)) %[output:2c6a381e]

CNTRL_gamma0 = subs(CNTRL(A_up,b_up),gamma,0);
Cntrl_rank_up_uncoupled = rank(CNTRL_gamma0) %[output:66f4c68a]

% Observability 
C = [1 0 0 0; 0 0 1 0];
Observ = @(A,C) [C; C*A; C*A^2;C*A^3];
Obs_rank_up = rank(Observ(A_up,C)) %[output:11f6f729]

%%
%[text] ## Balancing Controller: Full State Feedback for Upright
syms lphi lphidot ltheta lthetadot real
L = [lphi lphidot ltheta lthetadot];
V(t) = L*x %[output:580edf0f]
xdot_fs = collect(simplify(A_up*x - b_up*V(t)),x);
A_cl_up = simplify(jacobian(xdot_fs, x)) %[output:161950c0]
syms s
chareq_up = collect(charpoly(A_cl_up,s),s) %[output:49b6d637]
A_cl_down = simplify(A_down-b_down*L);
chareq_down = collect(charpoly(A_cl_down,s),s) %[output:63573600]

coeff_up = coeffs(chareq_up,s);
syms damp1 damp2 omega1 omega2
chareq_des = collect(expand((s^2+2*damp1*omega1*s+omega1^2)*(s^2+2*damp2*omega2*s+omega2^2)),s);
coeff_up_des = coeffs(chareq_des,s);
coeff_eq = coeff_up == coeff_up_des;
coeff_eq = solve(coeff_eq,L,'ReturnConditions',true);
lphi = simplify(coeff_eq.lphi) %[output:121194b6]
lphidot = simplify(coeff_eq.lphidot) %[output:302afbb8]
ltheta = simplify(coeff_eq.ltheta) %[output:2887f02f]
lthetadot = simplify(coeff_eq.lthetadot) %[output:9c06c01e]


%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright","rightPanelPercent":38.9}
%---
%[output:1a5096c7]
%   data: {"dataType":"symbolic","outputData":{"name":"xdot","value":"$$ \\begin{array}{l}\n\\left(\\begin{array}{c}\n\\dot{\\phi} \\left(t\\right)\\\\\n-\\frac{\\beta \\,\\sigma_1 +\\gamma \\,\\cos \\left(\\theta \\left(t\\right)\\right)\\,\\mathrm{tauT}\\left(t\\right)-\\beta \\,\\gamma \\,\\sin \\left(\\theta \\left(t\\right)\\right)\\,{\\dot{\\theta} \\left(t\\right)}^2 +\\delta \\,\\gamma \\,\\cos \\left(\\theta \\left(t\\right)\\right)\\,\\sin \\left(\\theta \\left(t\\right)\\right)+2\\,\\beta^2 \\,\\cos \\left(\\theta \\left(t\\right)\\right)\\,\\sin \\left(\\theta \\left(t\\right)\\right)\\,\\dot{\\phi} \\left(t\\right)\\,\\dot{\\theta} \\left(t\\right)-\\beta \\,\\gamma \\,\\sin \\left(\\theta \\left(t\\right)\\right)\\,{\\dot{\\phi} \\left(t\\right)}^2 \\,{\\left(\\sigma_3 -1\\right)}}{\\sigma_2 }\\\\\n\\dot{\\theta} \\left(t\\right)\\\\\n\\frac{\\mathrm{tauT}\\left(t\\right)\\,{\\left(\\beta \\,\\sigma_3 +\\alpha \\right)}+\\delta \\,\\sin \\left(\\theta \\left(t\\right)\\right)\\,{\\left(\\beta \\,\\sigma_3 +\\alpha \\right)}+\\gamma \\,\\cos \\left(\\theta \\left(t\\right)\\right)\\,\\sigma_1 -\\gamma^2 \\,\\cos \\left(\\theta \\left(t\\right)\\right)\\,\\sin \\left(\\theta \\left(t\\right)\\right)\\,{\\dot{\\theta} \\left(t\\right)}^2 +\\beta \\,\\cos \\left(\\theta \\left(t\\right)\\right)\\,\\sin \\left(\\theta \\left(t\\right)\\right)\\,{\\dot{\\phi} \\left(t\\right)}^2 \\,{\\left(\\beta \\,\\sigma_3 +\\alpha \\right)}-2\\,\\beta \\,\\gamma \\,\\sin \\left(\\theta \\left(t\\right)\\right)\\,\\dot{\\phi} \\left(t\\right)\\,\\dot{\\theta} \\left(t\\right)\\,{\\left(\\sigma_3 -1\\right)}}{\\sigma_2 }\n\\end{array}\\right)\\\\\n\\mathrm{}\\\\\n\\textrm{where}\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_1 =\\mathrm{kv}\\,\\dot{\\phi} \\left(t\\right)-\\frac{\\mathrm{kt}\\,{\\left(V\\left(t\\right)-\\mathrm{km}\\,\\dot{\\phi} \\left(t\\right)\\right)}}{\\mathrm{Rm}}\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_2 =\\sigma_3 \\,{\\left(\\beta^2 +\\gamma^2 \\right)}+\\alpha \\,\\beta -\\gamma^2 \\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_3 ={\\sin \\left(\\theta \\left(t\\right)\\right)}^2 \n\\end{array} $$"}}
%---
%[output:24347f22]
%   data: {"dataType":"symbolic","outputData":{"name":"A_up","value":"$$ \\left(\\begin{array}{cccc}\n0 & 1 & 0 & 0\\\\\n0 & -\\frac{\\beta \\,{\\left(\\mathrm{kv}+\\frac{\\mathrm{km}\\,\\mathrm{kt}}{\\mathrm{Rm}}\\right)}}{\\alpha \\,\\beta -\\gamma^2 } & -\\frac{\\delta \\,\\gamma }{\\alpha \\,\\beta -\\gamma^2 } & 0\\\\\n0 & 0 & 0 & 1\\\\\n0 & \\frac{\\gamma \\,{\\left(\\mathrm{kv}+\\frac{\\mathrm{km}\\,\\mathrm{kt}}{\\mathrm{Rm}}\\right)}}{\\alpha \\,\\beta -\\gamma^2 } & \\frac{\\alpha \\,\\delta }{\\alpha \\,\\beta -\\gamma^2 } & 0\n\\end{array}\\right) $$"}}
%---
%[output:065ae29e]
%   data: {"dataType":"symbolic","outputData":{"name":"B_up","value":"$$ \\left(\\begin{array}{cc}\n0 & 0\\\\\n\\frac{\\beta \\,\\mathrm{kt}}{\\mathrm{Rm}\\,{\\left(\\alpha \\,\\beta -\\gamma^2 \\right)}} & -\\frac{\\gamma }{\\alpha \\,\\beta -\\gamma^2 }\\\\\n0 & 0\\\\\n-\\frac{\\gamma \\,\\mathrm{kt}}{\\mathrm{Rm}\\,{\\left(\\alpha \\,\\beta -\\gamma^2 \\right)}} & \\frac{\\alpha }{\\alpha \\,\\beta -\\gamma^2 }\n\\end{array}\\right) $$"}}
%---
%[output:2dadf0c5]
%   data: {"dataType":"symbolic","outputData":{"name":"eigan_up","value":"$$ \\begin{array}{l}\n\\left(\\begin{array}{cccc}\n0 & \\sigma_1 +\\frac{\\sigma_3 }{\\sigma_1 }+\\sigma_2  & \\sigma_2 -\\frac{\\sigma_3 }{2\\,\\sigma_1 }-\\frac{\\sigma_1 }{2}-\\frac{\\sqrt{3}\\,{\\left(\\sigma_1 -\\frac{\\sigma_3 }{\\sigma_1 }\\right)}\\,\\mathrm{i}}{2} & \\sigma_2 -\\frac{\\sigma_3 }{2\\,\\sigma_1 }-\\frac{\\sigma_1 }{2}+\\frac{\\sqrt{3}\\,{\\left(\\sigma_1 -\\frac{\\sigma_3 }{\\sigma_1 }\\right)}\\,\\mathrm{i}}{2}\n\\end{array}\\right)\\\\\n\\mathrm{}\\\\\n\\textrm{where}\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_1 =\\overline{{{\\left(\\sqrt{{{\\left(\\frac{\\mathrm{Rm}\\,\\delta \\,\\mathrm{kv}+\\delta \\,\\mathrm{km}\\,\\mathrm{kt}}{2\\,\\sigma_6 }-\\sigma_5 +\\sigma_4 \\right)}}^2 -{\\sigma_3 }^3 }-\\frac{\\mathrm{Rm}\\,\\delta \\,\\mathrm{kv}+\\delta \\,\\mathrm{km}\\,\\mathrm{kt}}{2\\,\\sigma_6 }+\\sigma_5 -\\sigma_4 \\right)}}^{1\/3} } \\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_2 =\\frac{\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}}{3\\,\\sigma_6 }\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_3 =\\frac{{{\\left(\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}\\right)}}^2 }{9\\,{\\sigma_6 }^2 }-\\frac{\\mathrm{Rm}\\,\\alpha \\,\\delta }{3\\,\\sigma_6 }\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_4 =\\frac{\\mathrm{Rm}\\,\\alpha \\,\\delta \\,{\\left(\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}\\right)}}{6\\,{\\sigma_6 }^2 }\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_5 =\\frac{{{\\left(\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}\\right)}}^3 }{27\\,{\\sigma_6 }^3 }\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_6 =\\mathrm{Rm}\\,\\gamma^2 -\\mathrm{Rm}\\,\\alpha \\,\\beta \n\\end{array} $$"}}
%---
%[output:1ae25e8a]
%   data: {"dataType":"symbolic","outputData":{"name":"A_down","value":"$$ \\left(\\begin{array}{cccc}\n0 & 1 & 0 & 0\\\\\n0 & -\\frac{\\beta \\,{\\left(\\mathrm{kv}+\\frac{\\mathrm{km}\\,\\mathrm{kt}}{\\mathrm{Rm}}\\right)}}{\\alpha \\,\\beta -\\gamma^2 } & -\\frac{\\delta \\,\\gamma }{\\alpha \\,\\beta -\\gamma^2 } & 0\\\\\n0 & 0 & 0 & 1\\\\\n0 & -\\frac{\\gamma \\,{\\left(\\mathrm{kv}+\\frac{\\mathrm{km}\\,\\mathrm{kt}}{\\mathrm{Rm}}\\right)}}{\\alpha \\,\\beta -\\gamma^2 } & -\\frac{\\alpha \\,\\delta }{\\alpha \\,\\beta -\\gamma^2 } & 0\n\\end{array}\\right) $$"}}
%---
%[output:4726c485]
%   data: {"dataType":"symbolic","outputData":{"name":"B_down","value":"$$ \\left(\\begin{array}{cc}\n0 & 0\\\\\n\\frac{\\beta \\,\\mathrm{kt}}{\\mathrm{Rm}\\,{\\left(\\alpha \\,\\beta -\\gamma^2 \\right)}} & \\frac{\\gamma }{\\alpha \\,\\beta -\\gamma^2 }\\\\\n0 & 0\\\\\n\\frac{\\gamma \\,\\mathrm{kt}}{\\mathrm{Rm}\\,{\\left(\\alpha \\,\\beta -\\gamma^2 \\right)}} & \\frac{\\alpha }{\\alpha \\,\\beta -\\gamma^2 }\n\\end{array}\\right) $$"}}
%---
%[output:012e751a]
%   data: {"dataType":"symbolic","outputData":{"name":"eigan_down","value":"$$ \\begin{array}{l}\n\\left(\\begin{array}{cccc}\n0 & \\sigma_1 +\\frac{\\sigma_3 }{\\sigma_1 }+\\sigma_2  & \\sigma_2 -\\frac{\\sigma_3 }{2\\,\\sigma_1 }-\\frac{\\sigma_1 }{2}-\\frac{\\sqrt{3}\\,{\\left(\\sigma_1 -\\frac{\\sigma_3 }{\\sigma_1 }\\right)}\\,\\mathrm{i}}{2} & \\sigma_2 -\\frac{\\sigma_3 }{2\\,\\sigma_1 }-\\frac{\\sigma_1 }{2}+\\frac{\\sqrt{3}\\,{\\left(\\sigma_1 -\\frac{\\sigma_3 }{\\sigma_1 }\\right)}\\,\\mathrm{i}}{2}\n\\end{array}\\right)\\\\\n\\mathrm{}\\\\\n\\textrm{where}\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_1 =\\overline{{{\\left(\\frac{\\mathrm{Rm}\\,\\delta \\,\\mathrm{kv}+\\delta \\,\\mathrm{km}\\,\\mathrm{kt}}{2\\,\\sigma_6 }+\\sqrt{{{\\left(\\frac{\\mathrm{Rm}\\,\\delta \\,\\mathrm{kv}+\\delta \\,\\mathrm{km}\\,\\mathrm{kt}}{2\\,\\sigma_6 }+\\sigma_5 +\\sigma_4 \\right)}}^2 -{\\sigma_3 }^3 }+\\sigma_5 +\\sigma_4 \\right)}}^{1\/3} } \\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_2 =\\frac{\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}}{3\\,\\sigma_6 }\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_3 =\\frac{{{\\left(\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}\\right)}}^2 }{9\\,{\\sigma_6 }^2 }+\\frac{\\mathrm{Rm}\\,\\alpha \\,\\delta }{3\\,\\sigma_6 }\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_4 =\\frac{\\mathrm{Rm}\\,\\alpha \\,\\delta \\,{\\left(\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}\\right)}}{6\\,{\\sigma_6 }^2 }\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_5 =\\frac{{{\\left(\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}\\right)}}^3 }{27\\,{\\sigma_6 }^3 }\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_6 =\\mathrm{Rm}\\,\\gamma^2 -\\mathrm{Rm}\\,\\alpha \\,\\beta \n\\end{array} $$"}}
%---
%[output:2c6a381e]
%   data: {"dataType":"textualVariable","outputData":{"name":"Cntrl_rank_up","value":"4"}}
%---
%[output:66f4c68a]
%   data: {"dataType":"textualVariable","outputData":{"name":"Cntrl_rank_up_uncoupled","value":"2"}}
%---
%[output:11f6f729]
%   data: {"dataType":"textualVariable","outputData":{"name":"Obs_rank_up","value":"4"}}
%---
%[output:580edf0f]
%   data: {"dataType":"symbolic","outputData":{"name":"V(t)","value":"$$ \\mathrm{lphi}\\,\\phi \\left(t\\right)+\\mathrm{lphidot}\\,\\dot{\\phi} \\left(t\\right)+\\mathrm{ltheta}\\,\\theta \\left(t\\right)+\\mathrm{lthetadot}\\,\\dot{\\theta} \\left(t\\right) $$"}}
%---
%[output:161950c0]
%   data: {"dataType":"symbolic","outputData":{"name":"A_cl_up","value":"$$ \\begin{array}{l}\n\\left(\\begin{array}{cccc}\n0 & 1 & 0 & 0\\\\\n-\\frac{\\beta \\,\\mathrm{kt}\\,\\mathrm{lphi}}{\\sigma_1 } & -\\frac{\\beta \\,\\sigma_2 }{\\sigma_1 } & -\\frac{\\mathrm{Rm}\\,\\delta \\,\\gamma +\\beta \\,\\mathrm{kt}\\,\\mathrm{ltheta}}{\\sigma_1 } & -\\frac{\\beta \\,\\mathrm{kt}\\,\\mathrm{lthetadot}}{\\sigma_1 }\\\\\n0 & 0 & 0 & 1\\\\\n\\frac{\\gamma \\,\\mathrm{kt}\\,\\mathrm{lphi}}{\\sigma_1 } & \\frac{\\gamma \\,\\sigma_2 }{\\sigma_1 } & \\frac{\\mathrm{Rm}\\,\\alpha \\,\\delta +\\gamma \\,\\mathrm{kt}\\,\\mathrm{ltheta}}{\\sigma_1 } & \\frac{\\gamma \\,\\mathrm{kt}\\,\\mathrm{lthetadot}}{\\sigma_1 }\n\\end{array}\\right)\\\\\n\\mathrm{}\\\\\n\\textrm{where}\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_1 =\\mathrm{Rm}\\,{\\left(\\alpha \\,\\beta -\\gamma^2 \\right)}\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_2 =\\mathrm{Rm}\\,\\mathrm{kv}+\\mathrm{km}\\,\\mathrm{kt}+\\mathrm{kt}\\,\\mathrm{lphidot}\n\\end{array} $$"}}
%---
%[output:49b6d637]
%   data: {"dataType":"symbolic","outputData":{"name":"chareq_up","value":"$$ \\begin{array}{l}\n{\\left(-\\frac{\\mathrm{Rm}\\,\\gamma^2 -\\mathrm{Rm}\\,\\alpha \\,\\beta }{\\sigma_1 }\\right)}\\,s^4 +\\frac{\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}+\\beta \\,\\mathrm{kt}\\,\\mathrm{lphidot}-\\gamma \\,\\mathrm{kt}\\,\\mathrm{lthetadot}}{\\sigma_1 }\\,s^3 +{\\left(-\\frac{\\mathrm{Rm}\\,\\alpha \\,\\delta -\\beta \\,\\mathrm{kt}\\,\\mathrm{lphi}+\\gamma \\,\\mathrm{kt}\\,\\mathrm{ltheta}}{\\sigma_1 }\\right)}\\,s^2 +{\\left(-\\frac{\\mathrm{Rm}\\,\\delta \\,\\mathrm{kv}+\\delta \\,\\mathrm{km}\\,\\mathrm{kt}+\\delta \\,\\mathrm{kt}\\,\\mathrm{lphidot}}{\\sigma_1 }\\right)}\\,s-\\frac{\\delta \\,\\mathrm{kt}\\,\\mathrm{lphi}}{\\sigma_1 }\\\\\n\\mathrm{}\\\\\n\\textrm{where}\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_1 =\\mathrm{Rm}\\,{\\left(\\alpha \\,\\beta -\\gamma^2 \\right)}\n\\end{array} $$"}}
%---
%[output:63573600]
%   data: {"dataType":"symbolic","outputData":{"name":"chareq_down","value":"$$ \\begin{array}{l}\n{\\left(-\\frac{\\mathrm{Rm}\\,\\gamma^2 -\\mathrm{Rm}\\,\\alpha \\,\\beta }{\\sigma_1 }\\right)}\\,s^4 +\\frac{\\mathrm{Rm}\\,\\beta \\,\\mathrm{kv}+\\beta \\,\\mathrm{km}\\,\\mathrm{kt}+\\beta \\,\\mathrm{kt}\\,\\mathrm{lphidot}+\\gamma \\,\\mathrm{kt}\\,\\mathrm{lthetadot}}{\\sigma_1 }\\,s^3 +\\frac{\\mathrm{Rm}\\,\\alpha \\,\\delta +\\beta \\,\\mathrm{kt}\\,\\mathrm{lphi}+\\gamma \\,\\mathrm{kt}\\,\\mathrm{ltheta}}{\\sigma_1 }\\,s^2 +\\frac{\\mathrm{Rm}\\,\\delta \\,\\mathrm{kv}+\\delta \\,\\mathrm{km}\\,\\mathrm{kt}+\\delta \\,\\mathrm{kt}\\,\\mathrm{lphidot}}{\\sigma_1 }\\,s+\\frac{\\delta \\,\\mathrm{kt}\\,\\mathrm{lphi}}{\\sigma_1 }\\\\\n\\mathrm{}\\\\\n\\textrm{where}\\\\\n\\mathrm{}\\\\\n\\;\\;\\sigma_1 =\\mathrm{Rm}\\,{\\left(\\alpha \\,\\beta -\\gamma^2 \\right)}\n\\end{array} $$"}}
%---
%[output:121194b6]
%   data: {"dataType":"symbolic","outputData":{"name":"lphi","value":"$$ -\\frac{\\mathrm{Rm}\\,{\\omega_1 }^2 \\,{\\omega_2 }^2 \\,{\\left(\\alpha \\,\\beta -\\gamma^2 \\right)}}{\\delta \\,\\mathrm{kt}} $$"}}
%---
%[output:302afbb8]
%   data: {"dataType":"symbolic","outputData":{"name":"lphidot","value":"$$ -\\frac{-2\\,\\mathrm{Rm}\\,{\\textrm{damp}}_2 \\,\\gamma^2 \\,{\\omega_1 }^2 \\,\\omega_2 -2\\,\\mathrm{Rm}\\,{\\textrm{damp}}_1 \\,\\gamma^2 \\,\\omega_1 \\,{\\omega_2 }^2 +2\\,\\mathrm{Rm}\\,\\alpha \\,\\beta \\,{\\textrm{damp}}_2 \\,{\\omega_1 }^2 \\,\\omega_2 +2\\,\\mathrm{Rm}\\,\\alpha \\,\\beta \\,{\\textrm{damp}}_1 \\,\\omega_1 \\,{\\omega_2 }^2 +\\mathrm{Rm}\\,\\delta \\,\\mathrm{kv}+\\delta \\,\\mathrm{km}\\,\\mathrm{kt}}{\\delta \\,\\mathrm{kt}} $$"}}
%---
%[output:2887f02f]
%   data: {"dataType":"symbolic","outputData":{"name":"ltheta","value":"$$ -\\frac{\\mathrm{Rm}\\,{\\left(\\alpha \\,\\beta^2 \\,{\\omega_1 }^2 \\,{\\omega_2 }^2 +\\alpha \\,\\beta \\,\\delta \\,{\\omega_1 }^2 +4\\,\\alpha \\,{\\textrm{damp}}_1 \\,{\\textrm{damp}}_2 \\,\\beta \\,\\delta \\,\\omega_1 \\,\\omega_2 +\\alpha \\,\\beta \\,\\delta \\,{\\omega_2 }^2 -\\beta \\,\\gamma^2 \\,{\\omega_1 }^2 \\,{\\omega_2 }^2 +\\alpha \\,\\delta^2 -\\delta \\,\\gamma^2 \\,{\\omega_1 }^2 -4\\,{\\textrm{damp}}_1 \\,{\\textrm{damp}}_2 \\,\\delta \\,\\gamma^2 \\,\\omega_1 \\,\\omega_2 -\\delta \\,\\gamma^2 \\,{\\omega_2 }^2 \\right)}}{\\delta \\,\\gamma \\,\\mathrm{kt}} $$"}}
%---
%[output:9c06c01e]
%   data: {"dataType":"symbolic","outputData":{"name":"lthetadot","value":"$$ -\\frac{2\\,\\mathrm{Rm}\\,{\\left(\\alpha \\,\\beta -\\gamma^2 \\right)}\\,{\\left(\\beta \\,{\\textrm{damp}}_2 \\,{\\omega_1 }^2 \\,\\omega_2 +\\beta \\,{\\textrm{damp}}_1 \\,\\omega_1 \\,{\\omega_2 }^2 +{\\textrm{damp}}_1 \\,\\delta \\,\\omega_1 +{\\textrm{damp}}_2 \\,\\delta \\,\\omega_2 \\right)}}{\\delta \\,\\gamma \\,\\mathrm{kt}} $$"}}
%---
