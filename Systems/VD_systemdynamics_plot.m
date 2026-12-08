plotYawDynamics(bdroot(gcb));

function plotYawDynamics(model)
    originalPath = path;
    restorePath = onCleanup(@() path(originalPath));
    modelFolder = fileparts(get_param(model, 'FileName'));
    referenceFolder = fullfile(modelFolder, '..', 'VD', 'Simulink');
    if isempty(which('Yaw_Reference.slx')) && ...
            isfile(fullfile(referenceFolder, 'Yaw_Reference.slx'))
        addpath(referenceFolder);
    end

    [~, analysisModel] = fileparts(tempname);
    analysisModel = matlab.lang.makeValidName(analysisModel);
    removeCopy = onCleanup(@() closeAnalysisCopy(analysisModel));
    new_system(analysisModel, FromFile=get_param(model, 'FileName'));

    % Feed both the yaw reference and tire model with the steering perturbation.
    stepBlock = [analysisModel '/Step'];
    position = get_param(stepBlock, 'Position');
    stepPorts = get_param(stepBlock, 'PortHandles');
    steeringLine = get_param(stepPorts.Outport, 'Line');
    destinations = get_param(steeringLine, 'DstPortHandle');
    delete_line(steeringLine);
    delete_block(stepBlock);
    steering = add_block('simulink/Sources/In1', [analysisModel '/Steering input'], ...
        'Position', position, 'SampleTime', get_param(analysisModel, 'FixedStep'));
    steeringPorts = get_param(steering, 'PortHandles');
    for destination = reshape(destinations, 1, [])
        add_line(analysisModel, steeringPorts.Outport, destination, 'autorouting', 'on');
    end

    yaw = add_block('simulink/Sinks/Out1', [analysisModel '/Actual yaw rate'], ...
        'Position', [660, 435, 690, 455]);
    yawPorts = get_param(yaw, 'PortHandles');
    carPorts = get_param([analysisModel '/simplified car'], 'PortHandles');
    add_line(analysisModel, carPorts.Outport, yawPorts.Inport, 'autorouting', 'on');

    sampleTime = str2double(get_param(analysisModel, 'FixedStep'));
    [A, B, C, D] = dlinmod(analysisModel, sampleTime);
    response = minreal(ss(A, B, C, D, sampleTime), [], false);
    [magnitude, phase, frequency] = bode(response);

    figure('Name', 'VD system dynamics', 'NumberTitle', 'off', ...
        'Position', [100, 100, 1050, 540]);
    tiles = tiledlayout(2, 2);
    title(tiles, 'Steering angle to actual yaw rate');
    magnitudeAxes = nexttile(tiles, 1);
    semilogx(magnitudeAxes, frequency, 20*log10(squeeze(magnitude)), 'LineWidth', 1.5);
    title(magnitudeAxes, 'Bode plot');
    ylabel(magnitudeAxes, 'Magnitude (dB)');
    grid(magnitudeAxes, 'on');

    phaseAxes = nexttile(tiles, 3);
    semilogx(phaseAxes, frequency, squeeze(phase), 'LineWidth', 1.5);
    xlabel(phaseAxes, 'Frequency (rad/s)');
    ylabel(phaseAxes, 'Phase (deg)');
    grid(phaseAxes, 'on');
    linkaxes([magnitudeAxes, phaseAxes], 'x');

    % Tustin maps the discrete unit circle to the imaginary axis.
    continuousResponse = d2c(response, 'tustin');
    poles = pole(continuousResponse);
    zeros = zero(continuousResponse);
    planeAxes = nexttile(tiles, 2, [2, 1]);
    hold(planeAxes, 'on');
    poleMarkers = plot(planeAxes, real(poles), imag(poles), 'x', ...
        'MarkerSize', 9, 'LineWidth', 1.5);
    zeroMarkers = plot(planeAxes, real(zeros), imag(zeros), 'o', ...
        'MarkerSize', 8, 'LineWidth', 1.5);
    xline(planeAxes, 0, ':');
    yline(planeAxes, 0, ':');
    title(planeAxes, 's-plane (Tustin mapping)');
    xlabel(planeAxes, 'Real part (1/s)');
    ylabel(planeAxes, 'Imaginary part (rad/s)');
    legend(planeAxes, [poleMarkers, zeroMarkers], {'Poles', 'Zeros'}, 'Location', 'best');
    grid(planeAxes, 'on');
end

function closeAnalysisCopy(model)
    if bdIsLoaded(model)
        close_system(model, 0);
    end
end
