%% visualize_ARG27_Fz_and_turn.m
% Visual validation for the CURRENT ARG27_TireCapability.slx
%
% Part A: Sweep vertical load Fz and visualize how the friction ellipse
%         and FxAvail change.
%
% Part B: Simulate a real finite-radius turn below the tire limits and
%         independently verify the per-wheel FxAvail calculation.
%
% Current model root outputs:
%   1 Fx      [FL FR RL RR] [N]
%   2 Fy      [FL FR RL RR] [N]
%   3 FxAvail [FL FR RL RR] [N]
%   4 Tmax    [FL FR RL RR] [Nm]
%   5 Fz      [FL FR RL RR] [N]
%
% This script reads model parameters from the data dictionary attached
% to ARG27_TireCapability.slx. It does NOT rebuild the Simulink model.

clear;
clc;
close all;

model = 'ARG27_TireCapability';

%% ============================================================
% LOAD MODEL + FIND ATTACHED DATA DICTIONARY
% ============================================================

load_system(model);

dictName = get_param(model,'DataDictionary');

if isempty(dictName)
    error(['The model does not have a data dictionary attached. ' ...
           'Run create_ARG27_external_sldd_v2.m first.']);
end

% Try to locate the dictionary on the MATLAB path.
dictPath = which(dictName);

% If MATLAB cannot locate it, let the user point to it once.
if isempty(dictPath)

    [f,p] = uigetfile('*.sldd', ...
        ['Locate the data dictionary attached to ' model]);

    if isequal(f,0)
        error('Could not locate the model data dictionary.');
    end

    addpath(p);
    dictPath = fullfile(p,f);

end

fprintf('\nUsing data dictionary:\n%s\n',dictPath);

%% ============================================================
% READ PARAMETERS FROM DICTIONARY
% ============================================================

[dictFolder,dictFile,dictExt] = fileparts(dictPath);
dictFileName = [dictFile dictExt];

oldFolder = pwd;
cleanupCd = onCleanup(@() cd(oldFolder));

cd(dictFolder);
dictObj = Simulink.data.dictionary.open(dictFileName);
designData = getSection(dictObj,'Design Data');

frontCGtoAxle = ddValue(designData,'frontCGtoAxle');
rearCGtoAxle  = ddValue(designData,'rearCGtoAxle');
frontTrack    = ddValue(designData,'frontTrack');
rearTrack     = ddValue(designData,'rearTrack');

Re    = ddValue(designData,'Re');
VxMin = ddValue(designData,'VxMin');

muX   = ddValue(designData,'muX');
muY   = ddValue(designData,'muY');
FzRef = ddValue(designData,'FzRef');

CaRef = ddValue(designData,'CorneringStiffnessRef');
CkRef = ddValue(designData,'SlipStiffnessRef');

steeringRatio    = ddValue(designData,'steeringRatio');
steeringSensorBP = ddValue(designData,'steeringSensorBP');
steerFLTable     = ddValue(designData,'steerFLTable');
steerFRTable     = ddValue(designData,'steerFRTable');

strainGain = [ ...
    ddValue(designData,'strainToForce_FL'), ...
    ddValue(designData,'strainToForce_FR'), ...
    ddValue(designData,'strainToForce_RL'), ...
    ddValue(designData,'strainToForce_RR')];

forceOffset = [ ...
    ddValue(designData,'pushrodForceOffset_FL'), ...
    ddValue(designData,'pushrodForceOffset_FR'), ...
    ddValue(designData,'pushrodForceOffset_RL'), ...
    ddValue(designData,'pushrodForceOffset_RR')];

geomGain = [ ...
    ddValue(designData,'pushrodToFz_FL'), ...
    ddValue(designData,'pushrodToFz_FR'), ...
    ddValue(designData,'pushrodToFz_RL'), ...
    ddValue(designData,'pushrodToFz_RR')];

close(dictObj);
cd(oldFolder);
clear cleanupCd;

wheelbase = frontCGtoAxle + rearCGtoAxle;

%% ============================================================
% COMPILE CHECK
% ============================================================

fprintf('\nChecking model compilation...\n');
set_param(model,'SimulationCommand','update');
fprintf('Model compiled successfully.\n');

%% ============================================================
% PART A — SWEEP Fz
%
% Keep alpha and kappa fixed so only vertical load changes.
%
% This deliberately uses zero yaw and zero steering, with Vy chosen
% to create a known slip angle at every wheel.
% ============================================================

fprintf('\n');
fprintf('============================================\n');
fprintf('PART A — Fz SWEEP\n');
fprintf('============================================\n');

FzSweep = [300 450 600 750 900 1050];  % [N]

alphaSweep = 0.05;   % [rad], moderate lateral slip
kappaSweep = 0.03;   % [-], modest positive longitudinal slip
VxSweep    = 10;     % [m/s]

nFz = numel(FzSweep);

FxSweepActual      = zeros(nFz,1);
FySweepActual      = zeros(nFz,1);
FxAvailSweepActual = zeros(nFz,1);
TmaxSweepActual    = zeros(nFz,1);

FxSweepExpected      = zeros(nFz,1);
FySweepExpected      = zeros(nFz,1);
FxAvailSweepExpected = zeros(nFz,1);
TmaxSweepExpected    = zeros(nFz,1);

for q = 1:nFz

    FzTest = FzSweep(q);

    % --------------------------------------------------------
    % Create known alpha and kappa
    % --------------------------------------------------------

    Vx = VxSweep;
    Vy = -Vx*tan(alphaSweep);

    Ax = 0;
    Ay = 0;
    yawRate = 0;
    steerSensor = 0;

    wheelOmega = Vx*(1+kappaSweep)/Re;
    wheelSpeed = wheelOmega*ones(1,4);

    desiredFz = FzTest*ones(1,4);
    strain = (desiredFz./geomGain - forceOffset)./strainGain;

    % --------------------------------------------------------
    % Simulate
    % --------------------------------------------------------

    out = runModelCase( ...
        model, ...
        Vx,Vy,Ax,Ay,yawRate,steerSensor, ...
        wheelSpeed,strain);

    % All wheels are deliberately identical in this test.
    FxSweepActual(q)      = out.Fx(1);
    FySweepActual(q)      = out.Fy(1);
    FxAvailSweepActual(q) = out.FxAvail(1);
    TmaxSweepActual(q)    = out.Tmax(1);

    % --------------------------------------------------------
    % Independent expected math
    % --------------------------------------------------------

    FxMax = muX*FzTest;
    FyMax = muY*FzTest;

    Ca = CaRef*(FzTest/FzRef);
    Ck = CkRef*(FzTest/FzRef);

    FyExpected = clampScalar( ...
        -Ca*alphaSweep, ...
        -FyMax, ...
        FyMax);

    FxAvailExpected = ...
        FxMax*sqrt(max( ...
        0, ...
        1-(FyExpected/max(abs(FyMax),1e-6))^2));

    FxExpected = clampScalar( ...
        Ck*kappaSweep, ...
        -FxAvailExpected, ...
        FxAvailExpected);

    FxSweepExpected(q)      = FxExpected;
    FySweepExpected(q)      = FyExpected;
    FxAvailSweepExpected(q) = FxAvailExpected;
    TmaxSweepExpected(q)    = Re*FxAvailExpected;

    fprintf(['Fz = %4.0f N | Fy = %8.2f N | Fx = %8.2f N | ' ...
             'FxAvail = %8.2f N | Tmax = %7.2f Nm\n'], ...
        FzTest, ...
        FySweepActual(q), ...
        FxSweepActual(q), ...
        FxAvailSweepActual(q), ...
        TmaxSweepActual(q));
end

%% ============================================================
% FIGURE 1 — FRICTION ELLIPSES AT DIFFERENT Fz
%
% Each ellipse is the theoretical boundary for that vertical load.
%
% o = Simulink current force state (Fx,Fy)
% x = Simulink positive longitudinal capability boundary
%     (FxAvail,Fy)
% ============================================================

figure('Name','ARG27 Fz Sweep - Friction Ellipses');
hold on;
grid on;
axis equal;

theta = linspace(0,2*pi,600);

for q = 1:nFz

    FxMax = muX*FzSweep(q);
    FyMax = muY*FzSweep(q);

    ellipseFx = FxMax*cos(theta);
    ellipseFy = FyMax*sin(theta);

    plot(ellipseFx,ellipseFy,'LineWidth',1.2, ...
        'DisplayName',sprintf('F_z = %.0f N',FzSweep(q)));

    % Current force operating point
    plot(FxSweepActual(q),FySweepActual(q),'o', ...
        'MarkerSize',7,'LineWidth',1.3, ...
        'HandleVisibility','off');

    % Available +Fx boundary at current Fy
    plot(FxAvailSweepActual(q),FySweepActual(q),'x', ...
        'MarkerSize',8,'LineWidth',1.5, ...
        'HandleVisibility','off');

end

xlabel('F_x [N]');
ylabel('F_y [N]');
title(sprintf(['Friction ellipse sweep with fixed \\alpha = %.3f rad, ' ...
               '\\kappa = %.3f'],alphaSweep,kappaSweep));

legend('Location','eastoutside');

%% ============================================================
% FIGURE 2 — FxAvail VS Fz
%
% This makes the current V1 scaling behavior very obvious.
% ============================================================

figure('Name','ARG27 Fz Sweep - FxAvail');

plot(FzSweep,FxAvailSweepExpected,'-','LineWidth',1.8);
hold on;
grid on;

plot(FzSweep,FxAvailSweepActual,'o','MarkerSize',8,'LineWidth',1.5);

xlabel('F_z [N]');
ylabel('F_{x,Avail} [N]');
title(sprintf('F_{x,Avail} vs F_z at \\alpha = %.3f rad',alphaSweep));

legend('Expected equation','Simulink','Location','best');

%% ============================================================
% FIGURE 3 — Tmax VS Fz
% ============================================================

figure('Name','ARG27 Fz Sweep - Tmax');

plot(FzSweep,TmaxSweepExpected,'-','LineWidth',1.8);
hold on;
grid on;

plot(FzSweep,TmaxSweepActual,'o','MarkerSize',8,'LineWidth',1.5);

xlabel('F_z [N]');
ylabel('T_{max} [N m]');
title('Tire-limited wheel torque vs vertical load');

legend('Expected equation','Simulink','Location','best');

%% ============================================================
% PART B — REAL SUB-LIMIT TURN
%
% Construct a finite-radius right turn.
%
% 1) Choose rear-axle turn radius.
% 2) Choose yaw rate so the rear axle follows that radius.
% 3) Choose Vy_CG so the rear axle has zero lateral velocity in
%    the body frame.
% 4) Compute the no-slip center steering angle.
% 5) ADD a small steering offset. This creates a moderate front
%    tire slip angle without pushing the tire to saturation.
%
% This is more physical than simply forcing Vy to create alpha.
% ============================================================

fprintf('\n');
fprintf('============================================\n');
fprintf('PART B — SUB-LIMIT TURN\n');
fprintf('============================================\n');

turnVx = 10.0;          % CG longitudinal velocity [m/s]
turnRadiusRear = 15.0; % rear axle midpoint radius [m]

% Positive yaw/steering follows the current model convention.
turnYawRate = turnVx/turnRadiusRear;  % [rad/s]

% Makes rear axle midpoint lateral velocity zero:
% Vy_rear = Vy_CG + yawRate*(-rearCGtoAxle) = 0
turnVy = turnYawRate*rearCGtoAxle;

% Steering required for ideal no-slip geometry at this turn radius.
deltaCenterNoSlip = atan(wheelbase/turnRadiusRear);

% Add a small amount of extra steer to create moderate slip.
deltaExtra = 0.020;  % [rad] ~1.15 deg

deltaCenterCommand = deltaCenterNoSlip + deltaExtra;

% Convert road-wheel center angle back to steering-sensor angle using
% the current placeholder steering ratio.
turnSteerSensor = steeringRatio*deltaCenterCommand;

% Use the SAME lookup arrays as the model.
deltaFL = interp1( ...
    steeringSensorBP,steerFLTable,turnSteerSensor,'linear','extrap');

deltaFR = interp1( ...
    steeringSensorBP,steerFRTable,turnSteerSensor,'linear','extrap');

deltaVec = [deltaFL deltaFR 0 0];

% Wheel positions [FL FR RL RR].
xWheel = [ ...
     frontCGtoAxle, ...
     frontCGtoAxle, ...
    -rearCGtoAxle, ...
    -rearCGtoAxle];

yWheel = [ ...
    -frontTrack/2, ...
     frontTrack/2, ...
    -rearTrack/2, ...
     rearTrack/2];

% Compute expected wheel-frame velocity and slip angle independently.
VxWheelVehicle = zeros(1,4);
VyWheelVehicle = zeros(1,4);
VxWheelTire    = zeros(1,4);
VyWheelTire    = zeros(1,4);
alphaTurnExpected = zeros(1,4);

for i = 1:4

    VxWheelVehicle(i) = ...
        turnVx - turnYawRate*yWheel(i);

    VyWheelVehicle(i) = ...
        turnVy + turnYawRate*xWheel(i);

    VxWheelTire(i) = ...
        VxWheelVehicle(i)*cos(deltaVec(i)) + ...
        VyWheelVehicle(i)*sin(deltaVec(i));

    VyWheelTire(i) = ...
       -VxWheelVehicle(i)*sin(deltaVec(i)) + ...
        VyWheelVehicle(i)*cos(deltaVec(i));

    alphaTurnExpected(i) = ...
        -atan2(VyWheelTire(i),VxWheelTire(i));

end

% Give every tire a small positive longitudinal slip ratio while turning.
turnKappaTarget = 0.030;

% Set each wheel speed individually so the expected tire-frame
% longitudinal speed produces exactly that target kappa.
turnWheelSpeed = ...
    (VxWheelTire.*(1+turnKappaTarget))/Re;

% Keep Fz equal here to isolate and validate turn / tire math.
turnFz = 700*ones(1,4);

turnStrain = ...
    (turnFz./geomGain - forceOffset)./strainGain;

% Simulate the turn.
turnOut = runModelCase( ...
    model, ...
    turnVx,turnVy,0,0, ...
    turnYawRate,turnSteerSensor, ...
    turnWheelSpeed,turnStrain);

%% ============================================================
% INDEPENDENT EXPECTED TURN FORCES
% ============================================================

FxTurnExpected      = zeros(1,4);
FyTurnExpected      = zeros(1,4);
FxAvailTurnExpected = zeros(1,4);
TmaxTurnExpected    = zeros(1,4);

for i = 1:4

    FxMax = muX*turnFz(i);
    FyMax = muY*turnFz(i);

    Ca = CaRef*(turnFz(i)/FzRef);
    Ck = CkRef*(turnFz(i)/FzRef);

    FyTurnExpected(i) = ...
        clampScalar( ...
        -Ca*alphaTurnExpected(i), ...
        -FyMax, ...
         FyMax);

    FxAvailTurnExpected(i) = ...
        FxMax*sqrt(max( ...
        0, ...
        1-(FyTurnExpected(i)/max(abs(FyMax),1e-6))^2));

    FxTurnExpected(i) = ...
        clampScalar( ...
        Ck*turnKappaTarget, ...
        -FxAvailTurnExpected(i), ...
         FxAvailTurnExpected(i));

    TmaxTurnExpected(i) = ...
        Re*FxAvailTurnExpected(i);

end

%% ============================================================
% PRINT TURN RESULTS
% ============================================================

wheelNames = ["FL","FR","RL","RR"];

fprintf('\nTurn setup:\n');
fprintf('Rear-axle turn radius      = %.2f m\n',turnRadiusRear);
fprintf('Yaw rate                   = %.4f rad/s\n',turnYawRate);
fprintf('CG Vy                      = %.4f m/s\n',turnVy);
fprintf('No-slip center steer       = %.4f rad (%.2f deg)\n', ...
    deltaCenterNoSlip,rad2deg(deltaCenterNoSlip));
fprintf('Added steer                = %.4f rad (%.2f deg)\n', ...
    deltaExtra,rad2deg(deltaExtra));
fprintf('Commanded center steer     = %.4f rad (%.2f deg)\n', ...
    deltaCenterCommand,rad2deg(deltaCenterCommand));
fprintf('Steering sensor command    = %.4f rad\n',turnSteerSensor);
fprintf('\n');

for i = 1:4

    fprintf(['%s | alpha = %+7.4f rad (%+6.2f deg) | ' ...
             'Fy exp/act = %+8.2f / %+8.2f N | ' ...
             'FxAvail exp/act = %8.2f / %8.2f N | ' ...
             'Fx exp/act = %8.2f / %8.2f N\n'], ...
        wheelNames(i), ...
        alphaTurnExpected(i), ...
        rad2deg(alphaTurnExpected(i)), ...
        FyTurnExpected(i), ...
        turnOut.Fy(i), ...
        FxAvailTurnExpected(i), ...
        turnOut.FxAvail(i), ...
        FxTurnExpected(i), ...
        turnOut.Fx(i));

end

%% ============================================================
% TURN PASS / FAIL
% ============================================================

tolForce = 1e-2;
tolTorque = 1e-3;

turnPass = ...
    all(abs(turnOut.Fy-FyTurnExpected) < tolForce) && ...
    all(abs(turnOut.FxAvail-FxAvailTurnExpected) < tolForce) && ...
    all(abs(turnOut.Fx-FxTurnExpected) < tolForce) && ...
    all(abs(turnOut.Tmax-TmaxTurnExpected) < tolTorque);

if turnPass
    fprintf('\nSUB-LIMIT TURN TEST: PASS\n');
else
    fprintf('\nSUB-LIMIT TURN TEST: FAIL\n');
end

%% ============================================================
% FIGURE 4 — TURN ON FRICTION ELLIPSE
%
% All wheels use Fz = 700 N here, so one ellipse applies.
%
% o = current simulated force state
% x = FxAvail boundary at that wheel's current Fy
% ============================================================

FxMaxTurnPlot = muX*700;
FyMaxTurnPlot = muY*700;

theta = linspace(0,2*pi,600);

figure('Name','ARG27 Sub-limit Turn Validation');

plot( ...
    FxMaxTurnPlot*cos(theta), ...
    FyMaxTurnPlot*sin(theta), ...
    'LineWidth',1.8);

hold on;
grid on;
axis equal;

plot( ...
    turnOut.Fx, ...
    turnOut.Fy, ...
    'o', ...
    'MarkerSize',8, ...
    'LineWidth',1.5);

plot( ...
    turnOut.FxAvail, ...
    turnOut.Fy, ...
    'x', ...
    'MarkerSize',9, ...
    'LineWidth',1.5);

for i = 1:4

    text( ...
        turnOut.Fx(i), ...
        turnOut.Fy(i), ...
        ['  ' char(wheelNames(i))], ...
        'VerticalAlignment','bottom');

end

xlabel('F_x [N]');
ylabel('F_y [N]');
title('Sub-limit turn: current force and remaining +F_x capability');

legend( ...
    'Theoretical friction ellipse', ...
    'Current Simulink force state', ...
    'Simulink F_{x,Avail} boundary', ...
    'Location','best');

%% ============================================================
% FIGURE 5 — TURN FxAvail EXPECTED VS SIMULINK
% ============================================================

figure('Name','ARG27 Turn FxAvail Comparison');

bar( ...
    categorical(wheelNames), ...
    [FxAvailTurnExpected(:) turnOut.FxAvail(:)]);

grid on;

ylabel('F_{x,Avail} [N]');
title('Sub-limit turn: expected vs Simulink F_{x,Avail}');

legend('Expected','Simulink','Location','best');

%% ============================================================
% FIGURE 6 — TURN Fy EXPECTED VS SIMULINK
% ============================================================

figure('Name','ARG27 Turn Fy Comparison');

bar( ...
    categorical(wheelNames), ...
    [FyTurnExpected(:) turnOut.Fy(:)]);

grid on;

ylabel('F_y [N]');
title('Sub-limit turn: expected vs Simulink F_y');

legend('Expected','Simulink','Location','best');

%% ============================================================
% FINAL SUMMARY
% ============================================================

fzSweepPass = ...
    all(abs(FxSweepActual-FxSweepExpected) < tolForce) && ...
    all(abs(FySweepActual-FySweepExpected) < tolForce) && ...
    all(abs(FxAvailSweepActual-FxAvailSweepExpected) < tolForce) && ...
    all(abs(TmaxSweepActual-TmaxSweepExpected) < tolTorque);

fprintf('\n');
fprintf('============================================\n');

if fzSweepPass
    fprintf('Fz SWEEP: PASS\n');
else
    fprintf('Fz SWEEP: FAIL\n');
end

if turnPass
    fprintf('SUB-LIMIT TURN: PASS\n');
else
    fprintf('SUB-LIMIT TURN: FAIL\n');
end

if fzSweepPass && turnPass
    fprintf('\nALL VISUAL VALIDATION TESTS PASSED.\n');
end

%% ============================================================
% LOCAL FUNCTIONS
% ============================================================

function out = runModelCase( ...
    model,Vx,Vy,Ax,Ay,yawRate,steerSensor,wheelSpeed,strain)

    t = [0; 0.05];

    inputMatrix = [ ...
        t, ...
        Vx*ones(2,1), ...
        Vy*ones(2,1), ...
        Ax*ones(2,1), ...
        Ay*ones(2,1), ...
        yawRate*ones(2,1), ...
        steerSensor*ones(2,1), ...
        repmat(wheelSpeed,2,1), ...
        repmat(strain,2,1)];

    simIn = Simulink.SimulationInput(model);

    simIn = simIn.setExternalInput(inputMatrix);

    simIn = simIn.setModelParameter( ...
        'StopTime','0.05', ...
        'FixedStep','0.001', ...
        'ReturnWorkspaceOutputs','on', ...
        'SaveOutput','on', ...
        'OutputSaveName','yout', ...
        'SaveFormat','Dataset');

    simOut = sim(simIn);
    yout = simOut.get('yout');

    out.Fx      = lastVector(yout.getElement(1).Values);
    out.Fy      = lastVector(yout.getElement(2).Values);
    out.FxAvail = lastVector(yout.getElement(3).Values);
    out.Tmax    = lastVector(yout.getElement(4).Values);
    out.Fz      = lastVector(yout.getElement(5).Values);

end

function value = ddValue(sectionObj,name)

    entryObj = getEntry(sectionObj,name);
    value = getValue(entryObj);

    if isa(value,'Simulink.Parameter')
        value = value.Value;
    end

end

function y = clampScalar(x,lo,hi)

    y = min(max(x,lo),hi);

end

function v = lastVector(ts)

    d = squeeze(ts.Data(end,:,:));
    v = d(:).';

end
