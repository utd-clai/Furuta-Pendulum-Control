%% Animate the nonlinear Furuta pendulum after simulation
% Workspace inputs: NonLinear, la (arm length), lp (pendulum length).
% theta = 0 is upright. Both lengths are in meters.
playFurutaAnimation(NonLinear, la, lp);

function playFurutaAnimation(signal, la, lp)
[tNL, xNL] = readFurutaStates(signal);
if numel(tNL) < 2
    warning('The animation needs at least two distinct nonlinear timestamps.');
    return
end

% Construct the interpolants once. Sample at the current playback time.
phiCurve = pchip(tNL, xNL(:,1));
thetaCurve = pchip(tNL, xNL(:,3));
simTime = tNL(1);
speed = 1;

animFig = figure('Name','Furuta Pendulum - Nonlinear Animation', ...
    'NumberTitle','off','Color','w');
ax = axes('Parent',animFig,'Position',[0.13 0.23 0.75 0.66]);
hold(ax,'on');
grid(ax,'on');
axis(ax,'equal');
radius = hypot(la,lp) + 0.05;
xlim(ax,[-radius radius]);
ylim(ax,[-radius radius]);
zlim(ax,[-lp-0.08 lp+0.08]);
xlabel(ax,'X (m)');
ylabel(ax,'Y (m)');
zlabel(ax,'Z (m)');
view(ax,40,25);
rotate3d(animFig,'on');

% Stationary motor shaft and hinge path
plot3(ax,[0 0],[0 0],[-lp-0.04 0],'Color',[0.4 0.4 0.4],'LineWidth',8);
circleAngle = linspace(0,2*pi,150);
plot3(ax,la*cos(circleAngle),la*sin(circleAngle),zeros(size(circleAngle)), ...
    ':','Color',[0.6 0.6 0.6]);

arm = plot3(ax,[0 0],[0 0],[0 0], ...
    'Color',[0.00 0.45 0.74],'LineWidth',6);
pendulum = plot3(ax,[0 0],[0 0],[0 0], ...
    'Color',[0.85 0.33 0.10],'LineWidth',4);
hinge = plot3(ax,0,0,0,'ko','MarkerFaceColor','k','MarkerSize',7);
heading = title(ax,'Nonlinear Furuta Pendulum');
legend(ax,[arm pendulum],{'Motor arm','Pendulum'},'Location','northeast');

uicontrol(animFig,'Style','pushbutton','String','Replay', ...
    'Units','normalized','Position',[0.07 0.045 0.17 0.075],'Callback',@replay);
speedLabel = uicontrol(animFig,'Style','text','String','Speed 1.00x', ...
    'Units','normalized','Position',[0.27 0.045 0.22 0.06], ...
    'BackgroundColor','w');
speedSlider = uicontrol(animFig,'Style','slider','Min',0.25,'Max',4,'Value',speed, ...
    'SliderStep',[1/15 4/15],'Units','normalized','Position',[0.50 0.06 0.43 0.05], ...
    'Callback',@updateSpeedLabel);

% Drop overdue timer events so slow rendering never queues old frames.
player = timer('ExecutionMode','fixedRate','Period',0.033, ...
    'BusyMode','drop','TimerFcn',@advance);
animFig.DeleteFcn = @disposePlayer;
clockStart = [];
replay([],[]);

    function replay(~,~)
        stop(player);
        simTime = tNL(1);
        speed = speedSlider.Value;
        drawPose();
        % Finish rendering the first pose before counting playback time.
        drawnow nocallbacks;
        clockStart = tic;
        start(player);
    end

    function advance(~,~)
        elapsed = toc(clockStart);
        clockStart = tic;
        simTime = min(tNL(end), simTime + elapsed*speed);
        speed = speedSlider.Value;
        updateSpeedLabel([],[]);
        drawPose();
        if simTime >= tNL(end)
            stop(player);
        end
    end

    function updateSpeedLabel(~,~)
        speedLabel.String = sprintf('Speed %.2fx',speedSlider.Value);
    end

    function drawPose()
        phi = ppval(phiCurve,simTime);
        theta = ppval(thetaCurve,simTime);
        hx = la*cos(phi);
        hy = la*sin(phi);
        tx = hx - lp*sin(theta)*sin(phi);
        ty = hy + lp*sin(theta)*cos(phi);
        tz = lp*cos(theta);
        set(arm,'XData',[0 hx],'YData',[0 hy]);
        set(pendulum,'XData',[hx tx],'YData',[hy ty],'ZData',[0 tz]);
        set(hinge,'XData',hx,'YData',hy);
        heading.String = sprintf('t = %.2f s   |   Arm = %.1f deg   |   Pendulum = %.1f deg', ...
            simTime,rad2deg(phi),rad2deg(theta));
    end

    function disposePlayer(~,~)
        stop(player);
        delete(player);
    end
end

function [t, x] = readFurutaStates(signal)
    t = signal.Time(:);
    n = numel(t);
    if n == 0 || ~ismember(numel(signal.Data), [4 5] * n)
        error('Expected a nonempty timeseries with four states and optional motor torque.');
    end
    if signal.IsTimeFirst
        x = reshape(signal.Data, n, []);
    else
        x = reshape(signal.Data, [], n).';
    end
    x = x(:,1:4); % The fifth column, when present, is motor torque.
    % Keep the last sample for each repeated timestamp.
    [t, lastSample] = unique(t, 'last');
    x = x(lastSample,:);
end
