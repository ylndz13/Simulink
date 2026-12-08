startSPlaneDashboard(bdroot);

function startSPlaneDashboard(model)
    panel = [model '/s-plane'];
    [~, fileName] = fileparts(get_param(model, 'FileName'));
    if ~strcmp(fileName, model) || getSimulinkBlockHandle(panel) == -1
        return
    end
    tag = [model '_splane_dashboard'];
    if ~isempty(timerfindall('Tag', tag))
        return
    end
    refreshPanel(panel);
    updater = timer('Tag', tag, 'ExecutionMode', 'fixedSpacing', ...
        'Period', 0.25, 'TimerFcn', @(~, ~) refreshPanel(panel));
    start(updater);
end

function refreshPanel(panel)
    model = bdroot(panel);
    controller = [model '/Yaw Rate to Moment Request Controller'];
    tire = [model '/linearTireModel'];
    car = [model '/simplified car'];

    kp = parameter([controller '/KP_yawController'], 'Gain');
    ki = parameter([controller '/KI_yawController1'], 'Gain');
    kd = parameter([controller '/KD_yawController2'], 'Gain');
    speed = parameter([model '/Vx [m//s]'], 'Value');
    if ~all(isfinite([kp, ki, kd, speed])) || speed <= 0
        return
    end

    ts = slResolve(get_param(model, 'FixedStep'), panel);
    cf = parameter([tire '/Cf [N//rad]'], 'Gain');
    cr = parameter([tire '/Cr [N//rad]'], 'Gain');
    a = parameter([tire '/a [m]'], 'Gain');
    b = parameter([tire '/b [m]'], 'Gain');
    mass = parameter([tire '/car mass [kg]'], 'Gain');
    inverseInertia = parameter([car '/1//car_yaw_MOI [kgm^2]'], 'Gain');
    frontArm = slResolve('car_wheelbase_f', [controller '/Constant1']);
    rearArm = slResolve('car_wheelbase_r', [controller '/Constant1']);

    % State order is yaw rate, sideslip, integrated error, previous error.
    % Linearize around zero steering, with the integral moment unsaturated.
    frontForce = cf * [-a/speed, -1, 0, 0, 1];
    rearForce = cr * [b/speed, -1, 0, 0, 0];
    errorSignal = [-1, 0, 0, 0, speed/(frontArm + rearArm)];
    previousError = [0, 0, 0, 1, 0];
    integralState = [0, 0, 1, 0, 0];

    moment = 2*(frontArm*frontForce - rearArm*rearForce) + ...
        kp*errorSignal + ki*integralState + kd*(errorSignal - previousError)/ts;
    sideslipRate = 2*(frontForce + rearForce)/(mass*speed) - [1, 0, 0, 0, 0];
    update = [eye(3), zeros(3, 2); errorSignal] + ...
        ts*[inverseInertia*moment; sideslipRate; errorSignal; zeros(1, 5)];

    response = minreal(ss(update(:, 1:4), update(:, 5), [1, 0, 0, 0], 0, ts), [], false);
    sResponse = d2c(response, 'tustin');
    icon = drawPlane(pole(sResponse), zero(sResponse));
    if ~strcmp(get_param(panel, 'IconCommands'), icon)
        dirty = get_param(model, 'Dirty');
        set_param(panel, 'IconCommands', icon);
        if strcmp(dirty, 'off')
            set_param(model, 'Dirty', 'off');
        end
    end
end

function value = parameter(block, name)
    value = slResolve(get_param(block, name), block);
end

function icon = drawPlane(poles, zeros)
    candidates = [poles(:); zeros(:); 0];
    points = candidates(isfinite(candidates));
    lo = min(real(points));
    hi = max(real(points));
    padding = max(1, (hi - lo)*0.08);
    xRange = [lo - padding, hi + padding];
    yLimit = max(1, 1.15*max(abs(imag(points))));
    x = @(value) 0.15 + 0.80*(value - xRange(1))/diff(xRange);
    y = @(value) 0.49 + 0.32*value/yLimit;
    icon = sprintf([ ...
        'color(''black''); text(0.5,0.92,''s-plane (Tustin)'',''horizontalAlignment'',''center'');' ...
        'text(0.55,0.07,''Real part (1/s)'',''horizontalAlignment'',''center'');' ...
        'text(0.15,0.83,''Imaginary part (rad/s)'');' ...
        'color(''black''); plot([0.15 0.95],[0.49 0.49]);' ...
        'plot([%g %g],[0.17 0.81]);' ...
        'plot([0.15 0.95 0.95 0.15 0.15],[0.17 0.17 0.81 0.81 0.17]);' ...
        'color(''black''); text(0.025,0.81,''%.3g''); text(0.025,0.49,''0'');' ...
        'text(0.025,0.17,''%.3g''); text(0.15,0.13,''%.3g'');' ...
        'text(0.95,0.13,''%.3g'',''horizontalAlignment'',''right'');' ...
        'color(''blue''); text(0.72,0.92,''x Poles'');' ...
        'color(''red''); text(0.84,0.92,''o Zeros'');'], ...
        x(0), x(0), yLimit, -yLimit, xRange);
    icon = [icon, 'color(''blue'');'];
    for p = reshape(poles(isfinite(poles)), 1, [])
        cx = x(real(p));
        cy = y(imag(p));
        icon = [icon, sprintf('plot([%g %g],[%g %g]);plot([%g %g],[%g %g]);', ...
            cx-.012, cx+.012, cy-.016, cy+.016, cx-.012, cx+.012, cy+.016, cy-.016)];
    end
    icon = [icon, 'color(''red'');'];
    angles = linspace(0, 2*pi, 17);
    for z = reshape(zeros(isfinite(zeros)), 1, [])
        icon = [icon, sprintf('plot(%s,%s);', ...
            mat2str(x(real(z)) + .012*cos(angles), 6), ...
            mat2str(y(imag(z)) + .016*sin(angles), 6))];
    end
end
