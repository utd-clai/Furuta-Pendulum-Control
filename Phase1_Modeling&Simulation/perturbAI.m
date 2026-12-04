%Dependency
run furuta_init.m

%%\ Finding A and B by perturbing the Furuta simulation
% Run the model's numeric parameter initialization first.
% Integrator initial condition: x0. Torque Constant block values:
% tauP_sig for the arm (phi) and tauT_sig for the pendulum (theta).
% NonLinear is the four-state output logged as a timeseries.
model = "Furuta";
load
equilibriumPoints = [0, pi];       % Upright, downward
epsilon = 0.01;
step = epsilon * ones(6,1);       % rad, rad/s, rad, rad/s, N*m, N*m
tstop = 0.02;                     % Only the initial response is needed
useLoggedXdot = false;            % true if xdot is logged as NonLinearDot

A_est = zeros(4,4,2);
B_est = zeros(4,2,2);

for eq_pts = 1:numel(equilibriumPoints) %[output:group:7d2ad960]
    % Order: phi, phidot, theta, thetadot, tau_phi, tau_theta
    equilibrium = [0; 0; equilibriumPoints(eq_pts); 0; 0; 0];
    jacEstimate = zeros(4,6);

    for j = 1:6
        plus = equilibrium;
        minus = equilibrium;
        plus(j) = plus(j) + step(j);
        minus(j) = minus(j) - step(j);

        fPlus = initialDerivative(model,plus(1:4),plus(5:6),tstop,useLoggedXdot); %[output:2eb66c38] %[output:3bfe781a]
        fMinus = initialDerivative(model,minus(1:4),minus(5:6),tstop,useLoggedXdot);
        jacEstimate(:,j) = (fPlus - fMinus)/(2*step(j));
    end

    A_est(:,:,eq_pts) = jacEstimate(:,1:4);
    B_est(:,:,eq_pts) = jacEstimate(:,5:6);
end %[output:group:7d2ad960]

A_up   = A_est(:,:,1) %[output:08027092]
B_up   = B_est(:,:,1) %[output:094a9a0c]
A_down = A_est(:,:,2) %[output:9326de57]
B_down = B_est(:,:,2) %[output:244d83f9]


%%\ One simulation returns the initial derivative [phidot; phiddot; thetadot; thetaddot]
function f0 = initialDerivative(model,x0,tau_cmd,tstop,useLoggedXdot)
    in = Simulink.SimulationInput(model);
    in = setVariable(in,'x0',x0);
    in = setVariable(in,'tauP_sig',tau_cmd(1));
    in = setVariable(in,'tauT_sig',tau_cmd(2));
    in = setModelParameter(in,'StartTime','0','StopTime',num2str(tstop));
    output = sim(in);
    
    if useLoggedXdot
        signal = output.NonLinearDot;
        assert(signal.Time(1) == 0,'Log NonLinearDot starting at t = 0.');
        sample = getdatasamples(signal,1);
        f0 = sample(:);
        return
    end
    
    signal = output.NonLinear;
    [t,idx] = unique(signal.Time(:),'stable');
    assert(numel(t) >= 3 && t(1) == 0, ...
        'Log NonLinear from t = 0 with at least three distinct time samples.');
    
    % Fit a quadratic through the first three velocity samples to get
    % acceleration at release. The two time intervals may be unequal.
    x = zeros(4,3);
    for k = 1:3
        sample = getdatasamples(signal,idx(k));
        x(:,k) = sample(:);
    end
    v = x([2 4],:);
    h1 = t(2) - t(1);
    h2 = t(3) - t(1);
    slope1 = (v(:,2) - v(:,1))/h1;
    slope2 = (v(:,3) - v(:,1))/h2;
    accel = (h2*slope1 - h1*slope2)/(h2 - h1);
    f0 = [v(1,1); accel(1); v(2,1); accel(2)];
  end


%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
%[output:2eb66c38]
%   data: {"dataType":"text","outputData":{"text":"Warning: Function delete has the same name as a MATLAB built-in. We suggest you rename the function to avoid a potential name conflict.\n","truncated":false}}
%---
%[output:3bfe781a]
%   data: {"dataType":"warning","outputData":{"text":"Warning: Function delete has the same name as a MATLAB built-in. We suggest you rename the function to avoid a potential name conflict."}}
%---
%[output:08027092]
%   data: {"dataType":"matrix","outputData":{"columns":4,"name":"A_up","rows":4,"type":"double","value":[["0","1.0000","0","0"],["0","0","-35.6251","0.0000"],["0","0","0","1.0000"],["0","0","47.9379","-0.0000"]]}}
%---
%[output:094a9a0c]
%   data: {"dataType":"matrix","outputData":{"columns":2,"name":"B_up","rows":4,"type":"double","value":[["0","0"],["570.0957","0"],["0","0"],["-365.0579","0"]]}}
%---
%[output:9326de57]
%   data: {"dataType":"matrix","outputData":{"columns":4,"name":"A_down","rows":4,"type":"double","value":[["0","1.0000","0","0"],["0","0","-35.6253","-0.0000"],["0","0","0","1.0000"],["0","0","-47.9381","-0.0000"]]}}
%---
%[output:244d83f9]
%   data: {"dataType":"matrix","outputData":{"columns":2,"name":"B_down","rows":4,"type":"double","value":[["0","0"],["570.0957","0"],["0","0"],["365.0580","0"]]}}
%---
