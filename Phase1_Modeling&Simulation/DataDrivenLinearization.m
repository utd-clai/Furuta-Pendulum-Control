%[text] # Finding A and B using a data driven approach
%Dependency
run furuta_init.m

% Perturb each state and input by small epsilon around equilibrium points
% and finite difference your simulation.

model = "Furuta.slx";


in = Simulink.SimulationInput(model);
in = setModelParameter(in, 'StopTime', num2str(1));
 
%Sweep variables
epsilon = 0.01;
equilibriumPoints = [0,pi];
phi = 0;
phidot = 0;
theta = 0;
thetadot = 0;
x = [phi;phidot;theta;thetadot];
tau = zeros(2,1);
variables = [x;tau] %[output:8344af9b]
deviate = [-1,1];

% ((4 states + 2 inputs) x (2 equilibrium points))x plus/minus perturbation = 24 experiments

for eq_pts = 1:length(equilibriumPoints)
    
    for vars = 1:length(variables)
        
        for plusminus = 1:length(deviate)
            
            

        end
    end
end






%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
%[output:8344af9b]
%   data: {"dataType":"matrix","outputData":{"columns":1,"name":"variables","rows":6,"type":"double","value":[["0"],["0"],["0"],["0"],["0"],["0"]]}}
%---
