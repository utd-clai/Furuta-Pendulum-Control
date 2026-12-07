clear;
%Dependency
run furuta_init.m

% Sweeping Parameters: damp1 damp2 omega1 omega2
Design_Parameters = [
% d1 d2 w1 w2
 0.7 0.7 3 6;
 0.7 0.7 4 8;
 0.7 0.7 5 10;
];

theta0 = deg2rad([19 20 21]);
model = "Furuta.slx";

for j = 1:length(theta0)
    for k = 1:size(Design_Parameters,1)
        
        damp1 = Design_Parameters(k,1);
        damp2 = Design_Parameters(k,2);
        omega1 = Design_Parameters(k,3);
        omega2 = Design_Parameters(k,4);
    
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
        L_sweep = [lphi lphidot ltheta lthetadot];
    
        % Sweeping initial conditions
        x0_sweep = [0;0;theta0(j);0];
        in = Simulink.SimulationInput(model);
        in = setVariable(in, 'L', L_sweep);
        in = setVariable(in, 'x0', x0_sweep);
        in = setModelParameter(in, 'StopTime', num2str(4));
        
        % Data
        output = sim(in);
        signal = output.NonLinear;
        t = signal.Time;
        data = output.NonLinear.Data;
    
        if k == 1
            t_1 = t;
            phi_1 = data(:,1);
            thetadot_1 = data(:,4);
            theta_1 = data(:,3);
            tau_motor_1 = data(:,5);
        end
    
        if k == 2
            t_2 = t;
            phi_2 = data(:,1);
            thetadot_2 = data(:,4);
            theta_2 = data(:,3);
            tau_motor_2 = data(:,5);
        end
    
        if k == 3
            t_3 = t;
            phi_3 = data(:,1);
            thetadot_3 = data(:,4);
            theta_3 = data(:,3);
            tau_motor_3 = data(:,5);
        end
        
    end
    
    % Plot
    figure
    plot(t_1,rad2deg(theta_1),Color="r",LineWidth=1.5,DisplayName='Slower Design');
    hold on
    plot(t_2,rad2deg(theta_2),Color="b",LineWidth=1.5,DisplayName='Nominal Design');
    plot(t_3,rad2deg(theta_3),Color="g",LineWidth=1.5,DisplayName='Faster Design');
    hold off
    legend('Location','best')
    grid on
    ylim([-90 90])
    xlabel("Time (s)")
    ylabel("Angle (degrees)")
    title(sprintf("Angle Response at %g° Release", rad2deg(theta0(j))))

    figure
    plot(t_1,tau_motor_1,Color="r",LineWidth=1.5,DisplayName='Slower Design');
    hold on
    plot(t_2,tau_motor_2,Color="b",LineWidth=1.5,DisplayName='Nominal Design');
    plot(t_3,tau_motor_3,Color="g",LineWidth=1.5,DisplayName='Faster Design');
    hold off
    grid on
    legend('Location','best')
    ylim([-1 1])
    xlabel("Time (s)")
    ylabel("Motor Torque (Nm)")
    title(sprintf("Motor Torque Response at %g° Release", rad2deg(theta0(j))))
end



