%% replay_ARG26_endurance_dashboard_v6_required_fy.m
% Replay real ARG26 competition endurance telemetry through the CURRENT
% ARG27_TireCapability.slx model and animate the result.
%
% Uses REAL telemetry for:
%   - GPS speed
%   - yaw rate
%   - longitudinal / lateral acceleration
%   - four motor angular velocities
%   - four corner "Force" channels
%   - GPS latitude / longitude path
%
% HISTORICAL SENSOR SUBSTITUTES required because this CSV is missing:
%   - direct Vy sensor measurement
%   - calibrated steering-sensor angle in radians
%
% IMPORTANT ARCHITECTURE RULE:
% The test harness creates ONLY root sensor inputs.
% The ARG27 Simulink model itself must calculate:
%   - beta / sideslip
%   - FL and FR road-wheel steering angles
%   - all four slip angles
%   - all four slip ratios
%   - Fz, Fx, Fy, FxAvail and Tmax
%
% Therefore beta, delta_FL, delta_FR, alpha and kappa are NEVER supplied
% to the model or treated as external truth in this replay.
%
% This is still a HYBRID HISTORICAL REPLAY because ARG26 did not record
% every sensor expected by the ARG27 model.
%
% The script automatically selects a high-dynamics 12 s segment unless
% autoSelectSegment = false.
%
% V6 REQUIRED-FY UPDATE
% ---------------------
% - The data dictionary remains the single source of model parameters.
%   Dictionary values are stored in a script-only struct P so parameter
%   names are NOT recreated in the MATLAB base workspace.
% - The CURRENT Simulink model calculates required lateral force and uses
%   FyReserve = max(abs(FyCurrent),abs(FyRequired)) when determining FxAvail.
% - This dashboard independently recomputes the same FyRequired/FyReserve
%   equations from model-derived steering + Fz for display/cross-check only.
%   FxAvail and Tmax shown here are still the ACTUAL Simulink outputs.

clear;
clc;
close all;

%% ============================================================
% USER OPTIONS
% ============================================================

model = 'ARG27_TireCapability';

autoSelectSegment = true;

% Used only if autoSelectSegment = false.
manualStartTime = 1472.0;   % [s]
segmentDuration = 12.0;     % [s]

saveVideo = false;
videoName = 'ARG26_Endurance_Dashboard_Replay.mp4';

animationFPS = 30;
playbackSpeed = 1.0;

%% ============================================================
% CHOOSE AIM CSV
% ============================================================

[csvName,csvFolder] = uigetfile('*.csv', ...
    'Choose Comp_Endu_AllChannels CSV');

if isequal(csvName,0)
    error('No CSV selected.');
end

csvFile = fullfile(csvFolder,csvName);

fprintf('\nReading:\n%s\n',csvFile);

%% ============================================================
% READ AIM CSV
%
% AiM export structure in this file:
% lines 1-14  metadata
% line 15     channel names
% line 16     units
% line 17     blank
% line 18+    numeric data
% ============================================================

opts = detectImportOptions( ...
    csvFile, ...
    'NumHeaderLines',14, ...
    'VariableNamingRule','preserve');

opts.DataLines = [18 Inf];

opts = setvartype(opts,opts.VariableNames,'double');

T = readtable(csvFile,opts);

fprintf('Loaded %d telemetry samples.\n',height(T));

%% ============================================================
% REQUIRED TELEMETRY CHANNELS
% ============================================================

required = { ...
    'Time', ...
    'GPS Speed', ...
    'YawRate', ...
    'InlineAcc', ...
    'LateralAcc', ...
    'FL AVelocity', ...
    'FR AVelocity', ...
    'RL AVelocity', ...
    'RR AVelocity', ...
    'FL Force', ...
    'FR Force', ...
    'RL Force', ...
    'RR Force', ...
    'GPS Latitude', ...
    'GPS Longitude'};

for k = 1:numel(required)

    if ~ismember(required{k},T.Properties.VariableNames)

        error('Required telemetry channel missing: %s',required{k});

    end
end

timeAll = T.("Time");

gpsSpeedKmh = T.("GPS Speed");

yawDeg = T.("YawRate");

axG = T.("InlineAcc");
ayG = T.("LateralAcc");

motorRPM = [ ...
    T.("FL AVelocity"), ...
    T.("FR AVelocity"), ...
    T.("RL AVelocity"), ...
    T.("RR AVelocity")];

cornerForceRaw = [ ...
    T.("FL Force"), ...
    T.("FR Force"), ...
    T.("RL Force"), ...
    T.("RR Force")];

gpsLat = T.("GPS Latitude");
gpsLon = T.("GPS Longitude");

%% ============================================================
% LOAD CURRENT ARG27 MODEL PARAMETERS
% ============================================================

load_system(model);

dictName = get_param(model,'DataDictionary');

if isempty(dictName)
    error('ARG27_TireCapability has no attached data dictionary.');
end

if isfile(dictName)
    dictPath = dictName;
else
    dictPath = which(dictName);
end

if isempty(dictPath)

    [f,p] = uigetfile('*.sldd', ...
        'Locate ARG27_TireCapability.sldd');

    if isequal(f,0)
        error('Could not locate data dictionary.');
    end

    addpath(p);
    dictPath = fullfile(p,f);
end

[dictFolder,dictBase,dictExt] = fileparts(dictPath);
dictFile = [dictBase dictExt];

originalFolder = pwd;
cleanupCd = onCleanup(@() cd(originalFolder));

cd(dictFolder);

dictObj = Simulink.data.dictionary.open(dictFile);
designData = getSection(dictObj,'Design Data');

% Keep ALL dictionary values inside P so names such as P.muX, P.FzRef,
% P.steeringRatio, etc. are not recreated in the MATLAB base workspace.
P = struct();

P.frontCGtoAxle = ddValue(designData,'frontCGtoAxle');
P.rearCGtoAxle  = ddValue(designData,'rearCGtoAxle');

P.frontTrack = ddValue(designData,'frontTrack');
P.rearTrack  = ddValue(designData,'rearTrack');

P.Re    = ddValue(designData,'Re');
P.VxMin = ddValue(designData,'VxMin');

P.muX = ddValue(designData,'muX');
P.muY = ddValue(designData,'muY');

P.FzRef = ddValue(designData,'FzRef');

P.CorneringStiffnessRef = ...
    ddValue(designData,'CorneringStiffnessRef');

P.SlipStiffnessRef = ...
    ddValue(designData,'SlipStiffnessRef');

P.steeringRatio = ddValue(designData,'steeringRatio');

P.steeringSensorBP = ...
    ddValue(designData,'steeringSensorBP');

P.steerFLTable = ...
    ddValue(designData,'steerFLTable');

P.steerFRTable = ...
    ddValue(designData,'steerFRTable');

P.vehicleMass = ddValue(designData,'vehicleMass');

% SpeedBeam offsets are zero in the current model, but read them if present
% so the dashboard's required-Fy cross-check uses the same Vx_CG correction.
P.speedBeamX = ddValueOptional(designData,'speedBeamX',0);
P.speedBeamY = ddValueOptional(designData,'speedBeamY',0);

P.strainGain = [ ...
    ddValue(designData,'strainToForce_FL'), ...
    ddValue(designData,'strainToForce_FR'), ...
    ddValue(designData,'strainToForce_RL'), ...
    ddValue(designData,'strainToForce_RR')];

P.forceOffset = [ ...
    ddValue(designData,'pushrodForceOffset_FL'), ...
    ddValue(designData,'pushrodForceOffset_FR'), ...
    ddValue(designData,'pushrodForceOffset_RL'), ...
    ddValue(designData,'pushrodForceOffset_RR')];

P.geomGain = [ ...
    ddValue(designData,'pushrodToFz_FL'), ...
    ddValue(designData,'pushrodToFz_FR'), ...
    ddValue(designData,'pushrodToFz_RL'), ...
    ddValue(designData,'pushrodToFz_RR')];

fprintf('\nDictionary is the single parameter source.\n');
fprintf('No model parameter names are copied into the base workspace.\n');

close(dictObj);

cd(originalFolder);
clear cleanupCd;

wheelbase = P.frontCGtoAxle + P.rearCGtoAxle;

%% ============================================================
% BASIC TELEMETRY SUMMARY
% ============================================================

fprintf('\nREAL TELEMETRY RANGE\n');
fprintf('============================================\n');
fprintf('GPS speed:    %.1f -> %.1f km/h\n', ...
    min(gpsSpeedKmh),max(gpsSpeedKmh));

fprintf('Yaw rate:     %.1f -> %.1f deg/s\n', ...
    min(yawDeg),max(yawDeg));

fprintf('Lateral acc:  %.2f -> %.2f g\n', ...
    min(ayG),max(ayG));

fprintf('Longitudinal: %.2f -> %.2f g\n', ...
    min(axG),max(axG));

%% ============================================================
% AUTO-SELECT A HIGH-DYNAMICS SEGMENT
%
% Score uses sustained lateral + some longitudinal acceleration.
% This avoids selecting a single-sample spike.
% ============================================================

sampleDt = median(diff(timeAll));
windowSamples = max(1,round(segmentDuration/sampleDt));

dynamicScore = ...
    abs(ayG) + 0.35*abs(axG);

dynamicScore(gpsSpeedKmh < 20) = 0;

rollingScore = movmean( ...
    dynamicScore, ...
    windowSamples, ...
    'Endpoints','shrink');

if autoSelectSegment

    [~,centerIdx] = max(rollingScore);

    startTime = ...
        max(timeAll(1), ...
        timeAll(centerIdx)-segmentDuration/2);

else

    startTime = manualStartTime;

end

endTime = startTime + segmentDuration;

segmentMask = ...
    timeAll >= startTime & ...
    timeAll <= endTime;

fprintf('\nReplay segment: %.2f -> %.2f s\n', ...
    startTime,endTime);

%% ============================================================
% ESTIMATE MOTOR-TO-WHEEL SPEED RATIO
%
% Motor AVelocity is in rpm, while the tire model needs wheel rad/s.
%
% Estimate a single effective ratio from straight-ish, low-accel
% portions of the whole endurance session:
%
%   V ~= P.Re * omega_motor / G
%
% This absorbs uncertainty in the old car's exact tire radius / gearing.
% ============================================================

VxAll = gpsSpeedKmh/3.6;

meanMotorRPM = mean(abs(motorRPM),2,'omitnan');

calMask = ...
    gpsSpeedKmh > 30 & ...
    abs(yawDeg) < 10 & ...
    abs(ayG) < 0.30 & ...
    abs(axG) < 0.20 & ...
    meanMotorRPM > 500;

ratioSamples = ...
    (meanMotorRPM(calMask)*(2*pi/60)*P.Re) ...
    ./VxAll(calMask);

effectiveGearRatio = median(ratioSamples,'omitnan');

if ~isfinite(effectiveGearRatio)
    error('Could not estimate motor-to-wheel speed ratio.');
end

fprintf('Estimated effective motor:wheel ratio = %.3f : 1\n', ...
    effectiveGearRatio);

%% ============================================================
% INFER CORNER FORCE SCALE
%
% CSV units for FL/FR/RL/RR Force are "#", so absolute calibration
% is NOT documented.
%
% Preserve the measured corner-to-corner/load-transfer behavior but
% choose ONE global scale so active-session median total Fz equals:
%
%   4 * P.FzRef
%
% This is intentionally an inferred calibration.
% ============================================================

activeMask = gpsSpeedKmh > 20;

activeForceSum = ...
    sum(cornerForceRaw(activeMask,:),2);

forceRawToN = ...
    (4*P.FzRef) ...
    /median(activeForceSum,'omitnan');

fprintf('Inferred Force-channel scale = %.4f N/raw-unit\n', ...
    forceRawToN);

fprintf(['(For reference, lbf -> N is 4.4482; ' ...
         'the CSV itself does NOT confirm lbf.)\n']);

%% ============================================================
% EXTRACT SELECTED REAL SEGMENT
% ============================================================

tRaw = timeAll(segmentMask);

% Reset segment time to zero.
t = tRaw - tRaw(1);

Vx = VxAll(segmentMask);

yawRate = ...
    deg2rad(yawDeg(segmentMask));

Ax = ...
    axG(segmentMask)*9.80665;

Ay = ...
    ayG(segmentMask)*9.80665;

rpmSeg = ...
    motorRPM(segmentMask,:);

FzInput = ...
    cornerForceRaw(segmentMask,:)*forceRawToN;

% Avoid invalid negative loads caused by sensor offsets / dropouts.
FzInput = max(FzInput,75);

latSeg = gpsLat(segmentMask);
lonSeg = gpsLon(segmentMask);

N = numel(t);

%% ============================================================
% HISTORICAL SENSOR SUBSTITUTE: Vy SENSOR
%
% ARG27 expects a direct:
%
%   Vy Sensor [m/s]
%
% at the model root. ARG26 endurance telemetry does not contain that
% measurement, so this is the ONE historical substitute required for
% the lateral-velocity sensor channel.
%
% Use measured yaw-rate / speed curvature only to create a plausible
% Vy SENSOR INPUT. Do NOT calculate beta here for use by the model.
%
% The actual ARG27 model will calculate:
%
%   beta = atan2(Vy_CG,Vx_CG)
%
% and we will read diag_SideSlip afterward.
% ============================================================

curvatureMeasured = ...
    yawRate ./ max(Vx,2.0);

% Historical Vy sensor substitute.
%
% This keeps Vy finite and does not force the rear axle into zero slip.
% It is deliberately named as a sensor substitute, not as beta truth.
vyDirectionEstimate = ...
    0.45*P.rearCGtoAxle*curvatureMeasured;

vyDirectionEstimate = ...
    min(max( ...
    vyDirectionEstimate, ...
    -deg2rad(2.5)), ...
     deg2rad(2.5));

VySensorSub = ...
    Vx.*tan(vyDirectionEstimate);

%% ============================================================
% HISTORICAL SENSOR SUBSTITUTE: STEERING SENSOR
%
% ARG27 expects:
%
%   Steering Sensor [rad]
%
% at the root, then the Steering Angle subsystem maps that measurement
% through P.steeringSensorBP / P.steerFLTable / P.steerFRTable.
%
% The old CSV contains Steering Pot 1/2 in mm, but this export does not
% provide a trustworthy pot-displacement -> steering-angle calibration.
% Therefore this replay constructs ONLY the steering SENSOR input from
% the measured trajectory curvature.
%
% IMPORTANT:
% delta_FL and delta_FR are NOT calculated here.
% They must come from diag_Steer_FL / diag_Steer_FR inside Simulink.
% ============================================================

deltaCenterSensorSub = ...
    atan(wheelbase*curvatureMeasured);

% Small signed steering excess so the synthetic steering-sensor
% substitute does not impose purely kinematic front-wheel motion.
deltaCenterSensorSub = ...
    deltaCenterSensorSub + ...
    deg2rad(0.65)*tanh(curvatureMeasured/0.025);

SteeringSensorSub = ...
    P.steeringRatio*deltaCenterSensorSub;

%% ============================================================
% REAL MOTOR RPM -> WHEEL RAD/S
% ============================================================

wheelSpeed = ...
    rpmSeg;

%% ============================================================
% CONVERT REAL/INFERRED Fz TO CURRENT MODEL STRAIN INPUTS
%
% This lets the existing Fz Calculator block process the replay.
% ============================================================

strain = zeros(N,4);

for i = 1:4

    strain(:,i) = ...
        (FzInput(:,i)./P.geomGain(i) - P.forceOffset(i)) ...
        ./P.strainGain(i);

end

%% ============================================================
% BUILD ALL 14 ROOT INPUTS
% ============================================================

sensorInputMatrix = [ ...
    t, ...
    Vx, ...
    VySensorSub, ...
    Ax, ...
    Ay, ...
    yawRate, ...
    SteeringSensorSub, ...
    wheelSpeed, ...
    strain];

%% ============================================================
% RUN THE ACTUAL SIMULINK MODEL
% ============================================================

fprintf('\nRunning sensor-level historical replay through Simulink...\n');
fprintf('REAL inputs: Vx proxy, Ax, Ay, yaw, motor speeds, corner-force channels.\n');
fprintf('HISTORICAL substitutes: Vy Sensor and Steering Sensor only.\n');
fprintf('MODEL-derived: beta, FL/FR steer, alpha, kappa, tire forces/capability.\n');

simIn = Simulink.SimulationInput(model);

simIn = simIn.setExternalInput(sensorInputMatrix);

simIn = simIn.setModelParameter( ...
    'StopTime',num2str(t(end)), ...
    'FixedStep','0.001', ...
    'ReturnWorkspaceOutputs','on', ...
    'SaveOutput','on', ...
    'OutputSaveName','yout', ...
    'SaveFormat','Dataset');

simOut = sim(simIn);

yout = simOut.get('yout');

FxTS      = yout.getElement(1).Values;
FyTS      = yout.getElement(2).Values;
FxAvailTS = yout.getElement(3).Values;
TmaxTS    = yout.getElement(4).Values;
FzTS      = yout.getElement(5).Values;

tSim = FxTS.Time;

Fx = asMatrix(FxTS);
Fy = asMatrix(FyTS);
FxAvail = asMatrix(FxAvailTS);
Tmax = asMatrix(TmaxTS);
Fz = asMatrix(FzTS);

%% ============================================================
% READ ACTUAL MODEL DIAGNOSTIC PROBES
% ============================================================

alphaNames = { ...
    'diag_FL_SlipAngle', ...
    'diag_FR_SlipAngle', ...
    'diag_RL_SlipAngle', ...
    'diag_RR_SlipAngle'};

kappaNames = { ...
    'diag_FL_SlipRatio', ...
    'diag_FR_SlipRatio', ...
    'diag_RL_SlipRatio', ...
    'diag_RR_SlipRatio'};

alphaDiag = zeros(numel(tSim),4);
kappaDiag = zeros(numel(tSim),4);

for i = 1:4

    aTS = simOut.get(alphaNames{i});
    kTS = simOut.get(kappaNames{i});

    alphaDiag(:,i) = interp1( ...
        aTS.Time, ...
        squeeze(aTS.Data), ...
        tSim, ...
        'linear','extrap');

    kappaDiag(:,i) = interp1( ...
        kTS.Time, ...
        squeeze(kTS.Data), ...
        tSim, ...
        'linear','extrap');

end

% Vehicle sideslip calculated INSIDE the ARG27 model.
betaTS = simOut.get('diag_SideSlip');

betaModel = interp1( ...
    betaTS.Time, ...
    squeeze(betaTS.Data), ...
    tSim, ...
    'linear','extrap');

% Steering sensor and wheel angles calculated/logged INSIDE the model.
steeringSensorTS = simOut.get('diag_SteeringSensor');
steerFLTS = simOut.get('diag_Steer_FL');
steerFRTS = simOut.get('diag_Steer_FR');

steeringSensorModel = interp1( ...
    steeringSensorTS.Time, ...
    squeeze(steeringSensorTS.Data), ...
    tSim, ...
    'linear','extrap');

steerFLModel = interp1( ...
    steerFLTS.Time, ...
    squeeze(steerFLTS.Data), ...
    tSim, ...
    'linear','extrap');

steerFRModel = interp1( ...
    steerFRTS.Time, ...
    squeeze(steerFRTS.Data), ...
    tSim, ...
    'linear','extrap');

steerModel = [ ...
    steerFLModel, ...
    steerFRModel, ...
    zeros(numel(tSim),1), ...
    zeros(numel(tSim),1)];

%% ============================================================
% REQUIRED LATERAL FORCE / RESERVE CROSS-CHECK
%
% The CURRENT Simulink model now uses FyRequired internally to reserve
% lateral tire capacity before calculating FxAvail.
%
% The model root outputs do not expose FyRequired, so the dashboard
% recomputes the SAME equations using:
%   - model-derived delta_FL / delta_FR
%   - model output Fz
%   - the replay Vx sensor corrected to Vx_CG with the same sensor offset
%   - vehicle parameters read from the data dictionary
%
% IMPORTANT:
% FxAvail and Tmax below remain ACTUAL SIMULINK OUTPUTS. This calculation
% is only for visualization / validation of the new reserve behavior.
% ============================================================

VxSensorAtSim = ...
    interp1(t,Vx,tSim,'linear','extrap');

yawSensorAtSim = ...
    interp1(t,yawRate,tSim,'linear','extrap');

VxCGForFyReq = ...
    VxSensorAtSim + yawSensorAtSim*P.speedBeamY;

wheelbaseForFyReq = ...
    P.frontCGtoAxle + P.rearCGtoAxle;

deltaEqReq = ...
    atan(0.5*(tan(steerFLModel) + tan(steerFRModel)));

curvatureReq = ...
    tan(deltaEqReq)/wheelbaseForFyReq;

ayRequired = ...
    VxCGForFyReq.^2 .* curvatureReq;

FyTotalRequired = ...
    P.vehicleMass .* ayRequired;

FyFrontRequired = ...
    FyTotalRequired .* ...
    (P.rearCGtoAxle/wheelbaseForFyReq);

FyRearRequired = ...
    FyTotalRequired .* ...
    (P.frontCGtoAxle/wheelbaseForFyReq);

FzFrontTotal = ...
    max(Fz(:,1) + Fz(:,2),1);

FzRearTotal = ...
    max(Fz(:,3) + Fz(:,4),1);

FyRequired = zeros(numel(tSim),4);

FyRequired(:,1) = ...
    FyFrontRequired .* Fz(:,1)./FzFrontTotal;

FyRequired(:,2) = ...
    FyFrontRequired .* Fz(:,2)./FzFrontTotal;

FyRequired(:,3) = ...
    FyRearRequired .* Fz(:,3)./FzRearTotal;

FyRequired(:,4) = ...
    FyRearRequired .* Fz(:,4)./FzRearTotal;

% Reserve is deliberately NOT clamped to FyMax.
% Values above FyMax are useful: they indicate an infeasible lateral request.
FyReserve = ...
    max(abs(Fy),abs(FyRequired));

fprintf('\nDERIVED STATES ARE FROM SIMULINK\n');
fprintf('============================================\n');
fprintf('beta:        diag_SideSlip\n');
fprintf('delta_FL:    diag_Steer_FL\n');
fprintf('delta_FR:    diag_Steer_FR\n');
fprintf('alpha_i:     diag_*_SlipAngle\n');
fprintf('kappa_i:     diag_*_SlipRatio\n');

%% ============================================================
% UTILIZATION FROM ACTUAL MODEL OUTPUTS
% ============================================================

FxMax = P.muX*Fz;
FyMax = P.muY*Fz;

% Actual current tire utilization (uses current Fx and Fy).
utilization = sqrt( ...
    (Fx./max(abs(FxMax),1e-6)).^2 + ...
    (Fy./max(abs(FyMax),1e-6)).^2);

% New required-Fy reserve diagnostics.
FyReserveFraction = ...
    FyReserve ./ max(abs(FyMax),1e-6);

reserveActive = ...
    FyReserve > (abs(Fy) + 1e-6);

requiredOverCapacity = ...
    abs(FyRequired) > (abs(FyMax) + 1e-6);

% Diagnose saturation of the current linear tire approximation.
%
% These are the pre-clamp force requests implied by the model's own
% diagnostic alpha/kappa values.
CaNowAll = ...
    P.CorneringStiffnessRef*(Fz/P.FzRef);

CkNowAll = ...
    P.SlipStiffnessRef*(Fz/P.FzRef);

FyLinearRequest = ...
    -CaNowAll.*alphaDiag;

FxLinearRequest = ...
    CkNowAll.*kappaDiag;

longitudinalClamp = ...
    abs(FxLinearRequest) > (FxAvail + 1e-6);

lateralClamp = ...
    abs(FyLinearRequest) > (FyMax + 1e-6);

anyClamp = ...
    longitudinalClamp | lateralClamp;

clampPercent = ...
    100*mean(anyClamp,1,'omitnan');

fprintf('\nMODEL UTILIZATION DURING REPLAY\n');
fprintf('============================================\n');

wheelNames = ["FL","FR","RL","RR"];

for i = 1:4

    fprintf(['%s: median %.2f | 90th %.2f | max %.2f | ' ...
             'peak alpha %.2f deg | peak |kappa| %.3f\n'], ...
        wheelNames(i), ...
        median(utilization(:,i),'omitnan'), ...
        prctile(utilization(:,i),90), ...
        max(utilization(:,i)), ...
        max(abs(rad2deg(alphaDiag(:,i)))), ...
        max(abs(kappaDiag(:,i))));

end

fprintf('\nCLAMP ACTIVITY DURING REPLAY\n');
fprintf('============================================\n');

for i = 1:4
    fprintf('%s: %.1f %% of replay samples hit a force clamp\n', ...
        char(wheelNames(i)), ...
        clampPercent(i));
end

fprintf(['NOTE: clamp activity means the current linear alpha/kappa force ' ...
         'request exceeded the model envelope.\n']);
fprintf(['It does NOT by itself prove that the real tire was physically ' ...
         'at its true limit.\n']);

fprintf('\nREQUIRED-FY RESERVE ACTIVITY\n');
fprintf('============================================\n');

for i = 1:4
    fprintf(['%s: reserve dominates current Fy %.1f %% | ' ...
             'requested Fy > FyMax %.1f %% | max reserve fraction %.2f\n'], ...
        char(wheelNames(i)), ...
        100*mean(reserveActive(:,i),'omitnan'), ...
        100*mean(requiredOverCapacity(:,i),'omitnan'), ...
        max(FyReserveFraction(:,i),[],'omitnan'));
end

fprintf(['Reserve activity does not mean the tire is currently at the limit; ' ...
         'it means longitudinal capability is being held back for the ' ...
         'requested corner.\n']);

fprintf('\nSENSOR / STATE PROVENANCE\n');
fprintf('============================================\n');
fprintf('ROOT INPUTS FROM ARG26 OR ADAPTER:\n');
fprintf('  Vx, Vy, Ax, Ay, yaw, steering sensor, wheel speeds, strain\n');
fprintf('MODEL DERIVED STATES:\n');
fprintf('  beta, delta_FL, delta_FR, alpha_FL/FR/RL/RR, kappa_FL/FR/RL/RR\n');
fprintf('MODEL INTERNAL CAPABILITY LOGIC:\n');
fprintf('  FyRequired -> FyReserve -> FxAvail\n');
fprintf('MODEL OUTPUTS:\n');
fprintf('  Fx, Fy, FxAvail, Tmax, Fz\n');
fprintf('DASHBOARD CROSS-CHECK:\n');
fprintf('  recomputes FyRequired and FyReserve for display using model-derived steer/Fz\n');

%% ============================================================
% ACTUAL GPS PATH -> LOCAL METERS
% ============================================================

earthRadius = 6371000;  % [m]

lat0 = deg2rad(latSeg(1));
lon0 = deg2rad(lonSeg(1));

latRad = deg2rad(latSeg);
lonRad = deg2rad(lonSeg);

Xgps = ...
    earthRadius*cos(lat0).*(lonRad-lon0);

Ygps = ...
    earthRadius*(latRad-lat0);

% Remove any invalid GPS samples by carrying nearest valid value.
Xgps = fillmissing(Xgps,'linear','EndValues','nearest');
Ygps = fillmissing(Ygps,'linear','EndValues','nearest');

%% ============================================================
% VEHICLE DRAWING HEADING
%
% GPS Heading is not required for the tire model replay, but if available
% use it for the path visualization.
% ============================================================

if ismember('GPS Heading',T.Properties.VariableNames)

    gpsHeadingDeg = ...
        T.("GPS Heading");

    headingSeg = ...
        gpsHeadingDeg(segmentMask);

    % GPS heading: 0=N, 90=E.
    % Plot angle: 0=+X (east), +90=+Y (north).
    psiPlot = ...
        deg2rad(90-headingSeg);

else

    % Fallback: tangent to GPS path.
    psiPlot = ...
        atan2(gradient(Ygps),gradient(Xgps));

end

%% ============================================================
% INTERPOLATE PATH / DISPLAY INPUTS TO SIM TIME
% ============================================================

XSim = interp1(t,Xgps,tSim,'linear','extrap');
YSim = interp1(t,Ygps,tSim,'linear','extrap');

psiSim = ...
    interp1(t,unwrap(psiPlot),tSim,'linear','extrap');

VxSim = ...
    interp1(t,Vx,tSim,'linear','extrap');

VyInputSim = ...
    interp1(t,VySensorSub,tSim,'linear','extrap');

AxInputSim = ...
    interp1(t,Ax,tSim,'linear','extrap');

AyInputSim = ...
    interp1(t,Ay,tSim,'linear','extrap');

yawSim = ...
    interp1(t,yawRate,tSim,'linear','extrap');

steeringInputSim = ...
    interp1(t,SteeringSensorSub,tSim,'linear','extrap');

wheelSpeedInputSim = ...
    interp1(t,wheelSpeed,tSim,'linear','extrap');

strainInputSim = ...
    interp1(t,strain,tSim,'linear','extrap');

% betaModel and steerModel are already resampled to tSim from
% Simulink diagnostic signals.
deltaSim = steerModel;

%% ============================================================
% ANIMATION FRAME TIMES
% ============================================================

frameTimes = ...
    0:(playbackSpeed/animationFPS):t(end);

if frameTimes(end) < t(end)
    frameTimes(end+1) = t(end);
end

nFrames = numel(frameTimes);

%% ============================================================
% FIXED FORCE-PLOT LIMITS
% ============================================================

maxFz = max(Fz,[],'all');

maxFxAxis = 1.10*P.muX*maxFz;
maxFyAxis = 1.10*P.muY*maxFz;

thetaEllipse = linspace(0,2*pi,300);

%% ============================================================
% VEHICLE DRAWING GEOMETRY
% ============================================================

xWheel = [ ...
     P.frontCGtoAxle, ...
     P.frontCGtoAxle, ...
    -P.rearCGtoAxle, ...
    -P.rearCGtoAxle];

yWheel = [ ...
    -P.frontTrack/2, ...
     P.frontTrack/2, ...
    -P.rearTrack/2, ...
     P.rearTrack/2];

carFront = P.frontCGtoAxle + 0.35;
carRear  = -P.rearCGtoAxle - 0.35;

carHalfWidth = ...
    max(P.frontTrack,P.rearTrack)/2 + 0.18;

bodyLocal = [ ...
    carFront,  carHalfWidth; ...
    carFront, -carHalfWidth; ...
    carRear,  -carHalfWidth; ...
    carRear,   carHalfWidth];

wheelHalfLength = 0.18;

%% ============================================================
% FIGURE
% ============================================================

fig = figure( ...
    'Name','ARG26 Endurance Replay Dashboard', ...
    'Color','w');

fig.Position(3:4) = [1850 950];

% Manual normalized positions are used intentionally here instead of
% packing diagnostics into tiledlayout text objects. This gives the
% numeric tables fixed, non-overlapping space.

%% ---------------- GPS PATH / VEHICLE ----------------

axPath = axes( ...
    'Parent',fig, ...
    'Position',[0.045 0.11 0.25 0.80]);

hold(axPath,'on');
grid(axPath,'on');
axis(axPath,'equal');

pathMargin = 5;

xlim(axPath,[min(Xgps)-pathMargin max(Xgps)+pathMargin]);
ylim(axPath,[min(Ygps)-pathMargin max(Ygps)+pathMargin]);

xlabel(axPath,'East [m]');
ylabel(axPath,'North [m]');
title(axPath,'Endurance GPS segment');

% Full segment in the background.
plot(axPath,Xgps,Ygps,':','LineWidth',1);

% MATLAB's built-in AnimatedLine handles the driven path trace.
pathTrace = animatedline( ...
    axPath, ...
    'LineWidth',2);

addpoints(pathTrace,Xgps(1),Ygps(1));

bodyWorld = ...
    localToWorld(bodyLocal,Xgps(1),Ygps(1),psiPlot(1));

carPatch = patch( ...
    axPath, ...
    bodyWorld(:,1), ...
    bodyWorld(:,2), ...
    [0.86 0.86 0.86], ...
    'FaceAlpha',0.70, ...
    'LineWidth',1.4);

cgMarker = ...
    plot(axPath,Xgps(1),Ygps(1),'k.','MarkerSize',18);

wheelMarker = ...
    scatter(axPath,zeros(1,4),zeros(1,4), ...
    100*ones(1,4),'filled');

wheelLines = gobjects(1,4);
loadText = gobjects(1,4);

for i = 1:4

    wheelLines(i) = ...
        plot(axPath,nan,nan,'k-','LineWidth',2);

    loadText(i) = ...
        text(axPath,0,0,'', ...
        'FontSize',8, ...
        'HorizontalAlignment','center', ...
        'VerticalAlignment','bottom');
end

%% ---------------- FOUR TIRE PANELS ----------------

axTire = gobjects(1,4);

ellipseLine = gobjects(1,4);
forcePoint = gobjects(1,4);
availPoint = gobjects(1,4);
headroomLine = gobjects(1,4);

tirePositions = [ ...
    0.325 0.54 0.17 0.35; ...
    0.510 0.54 0.17 0.35; ...
    0.325 0.12 0.17 0.35; ...
    0.510 0.12 0.17 0.35];

for i = 1:4

    axTire(i) = axes( ...
        'Parent',fig, ...
        'Position',tirePositions(i,:));

    hold(axTire(i),'on');
    grid(axTire(i),'on');
    axis(axTire(i),'equal');

    xlim(axTire(i),[-maxFxAxis maxFxAxis]);
    ylim(axTire(i),[-maxFyAxis maxFyAxis]);

    xlabel(axTire(i),'F_x [N]');
    ylabel(axTire(i),'F_y [N]');

    title(axTire(i),wheelNames(i));

    ellipseLine(i) = ...
        plot(axTire(i),nan,nan,'LineWidth',1.7);

    forcePoint(i) = ...
        plot(axTire(i),nan,nan,'o', ...
        'MarkerSize',8, ...
        'LineWidth',1.5);

    availPoint(i) = ...
        plot(axTire(i),nan,nan,'x', ...
        'MarkerSize',9, ...
        'LineWidth',1.6);

    headroomLine(i) = ...
        plot(axTire(i),nan,nan,'--', ...
        'LineWidth',1.1);
end

%% ---------------- RIGHT-SIDE DASHBOARD ----------------

statusText = uicontrol( ...
    fig, ...
    'Style','text', ...
    'Units','normalized', ...
    'Position',[0.705 0.925 0.275 0.045], ...
    'String','', ...
    'HorizontalAlignment','left', ...
    'FontWeight','bold', ...
    'FontSize',11, ...
    'BackgroundColor','w');

inputPanel = uipanel( ...
    fig, ...
    'Units','normalized', ...
    'Position',[0.705 0.49 0.132 0.42], ...
    'Title','Inputs', ...
    'FontWeight','bold', ...
    'FontSize',10);

calcPanel = uipanel( ...
    fig, ...
    'Units','normalized', ...
    'Position',[0.848 0.49 0.132 0.42], ...
    'Title','Calculated', ...
    'FontWeight','bold', ...
    'FontSize',10);

forcePanel = uipanel( ...
    fig, ...
    'Units','normalized', ...
    'Position',[0.705 0.16 0.275 0.30], ...
    'Title','Force / capability', ...
    'FontWeight','bold', ...
    'FontSize',10);

inputTable = uitable( ...
    inputPanel, ...
    'Units','normalized', ...
    'Position',[0 0 1 1], ...
    'ColumnName',{'Signal','Value'}, ...
    'RowName',[], ...
    'ColumnWidth',{90 90}, ...
    'FontSize',9);

calculatedTable = uitable( ...
    calcPanel, ...
    'Units','normalized', ...
    'Position',[0 0 1 1], ...
    'ColumnName',{'Signal','Value'}, ...
    'RowName',[], ...
    'ColumnWidth',{90 90}, ...
    'FontSize',9);

forceTable = uitable( ...
    forcePanel, ...
    'Units','normalized', ...
    'Position',[0 0 1 1], ...
    'ColumnName',{'Fz','Fx','Fy','FyReq','FyRes','FxAvail','Tmax','State'}, ...
    'RowName',{'FL','FR','RL','RR'}, ...
    'ColumnWidth',{46 46 46 52 52 60 55 62}, ...
    'FontSize',9);

sourceText = uicontrol( ...
    fig, ...
    'Style','text', ...
    'Units','normalized', ...
    'Position',[0.705 0.085 0.275 0.055], ...
    'String', ...
    ['CSV replay. * V_y and steering are historical substitutes. ' ...
     'RESERVE = requested Fy is limiting FxAvail; REQ>CAP = requested Fy exceeds FyMax.'], ...
    'HorizontalAlignment','left', ...
    'FontSize',8.5, ...
    'BackgroundColor','w');

%% ---------------- PLAYBACK CONTROLS ----------------

setappdata(fig,'isPaused',false);
setappdata(fig,'replayRequested',false);

pauseButton = uicontrol( ...
    fig, ...
    'Style','pushbutton', ...
    'String','Pause', ...
    'Units','normalized', ...
    'Position',[0.755 0.025 0.085 0.045], ...
    'FontSize',10, ...
    'Callback',@(src,evt)togglePause(src,fig));

replayButton = uicontrol( ...
    fig, ...
    'Style','pushbutton', ...
    'String','Replay', ...
    'Units','normalized', ...
    'Position',[0.850 0.025 0.085 0.045], ...
    'FontSize',10, ...
    'Callback',@(src,evt)requestReplay(fig,pauseButton));

mainTitle = annotation( ...
    fig,'textbox', ...
    [0.04 0.955 0.63 0.035], ...
    'String','ARG26 endurance replay through ARG27 tire capability', ...
    'EdgeColor','none', ...
    'HorizontalAlignment','center', ...
    'FontWeight','bold', ...
    'FontSize',12);

%% ============================================================
% OPTIONAL VIDEO
% ============================================================

if saveVideo

    writer = VideoWriter(videoName,'MPEG-4');
    writer.FrameRate = animationFPS;
    writer.Quality = 95;
    open(writer);

end

%% ============================================================
% ANIMATION
% ============================================================

fprintf('\nAnimating endurance replay...\n');
fprintf('Pause / Resume and Replay are available in the figure.\n');
fprintf('Close the figure when finished.\n');

f = 1;
animationFinished = false;

while isgraphics(fig)

    %% ---------------------------------------------------------
    % REPLAY
    % ----------------------------------------------------------

    if getappdata(fig,'replayRequested')

        f = 1;
        animationFinished = false;

        setappdata(fig,'replayRequested',false);
        setappdata(fig,'isPaused',false);

        if isgraphics(pauseButton)
            pauseButton.String = 'Pause';
        end

        clearpoints(pathTrace);
        addpoints(pathTrace,XSim(1),YSim(1));
    end

    %% ---------------------------------------------------------
    % FINISHED
    % ----------------------------------------------------------

    if animationFinished

        statusText.String = sprintf( ...
            'FINISHED   |   session %.2f - %.2f s', ...
            startTime,endTime);

        drawnow;
        pause(0.05);
        continue;
    end

    %% ---------------------------------------------------------
    % PAUSE
    % ----------------------------------------------------------

    if getappdata(fig,'isPaused')

        statusText.String = sprintf( ...
            'PAUSED   |   %.2f / %.2f s', ...
            frameTimes(max(1,min(f,nFrames))), ...
            t(end));

        drawnow;
        pause(0.05);
        continue;
    end

    if f > nFrames

        animationFinished = true;

        if saveVideo
            break;
        end

        continue;
    end

    timeNow = frameTimes(f);

    %% ---------------------------------------------------------
    % INPUT VALUES
    % ----------------------------------------------------------

    xNow = interp1(tSim,XSim,timeNow,'linear');
    yNow = interp1(tSim,YSim,timeNow,'linear');
    psiNow = interp1(tSim,psiSim,timeNow,'linear');

    VxNow = interp1(tSim,VxSim,timeNow,'linear');
    VyNow = interp1(tSim,VyInputSim,timeNow,'linear');

    AxNow = interp1(tSim,AxInputSim,timeNow,'linear');
    AyNow = interp1(tSim,AyInputSim,timeNow,'linear');

    yawNow = interp1(tSim,yawSim,timeNow,'linear');

    steeringInputNow = ...
        interp1(tSim,steeringInputSim,timeNow,'linear');

    wheelSpeedNow = ...
        interp1(tSim,wheelSpeedInputSim,timeNow,'linear');

    strainNow = ...
        interp1(tSim,strainInputSim,timeNow,'linear');

    %% ---------------------------------------------------------
    % CALCULATED STATES
    % ----------------------------------------------------------

    betaNow = ...
        interp1(tSim,betaModel,timeNow,'linear');

    deltaNow = ...
        interp1(tSim,deltaSim,timeNow,'linear');

    alphaNow = ...
        interp1(tSim,alphaDiag,timeNow,'linear');

    kappaNow = ...
        interp1(tSim,kappaDiag,timeNow,'linear');

    %% ---------------------------------------------------------
    % FORCE / CAPABILITY OUTPUTS
    % ----------------------------------------------------------

    FxNow = interp1(tSim,Fx,timeNow,'linear');
    FyNow = interp1(tSim,Fy,timeNow,'linear');

    FxAvailNow = ...
        interp1(tSim,FxAvail,timeNow,'linear');

    TmaxNow = ...
        interp1(tSim,Tmax,timeNow,'linear');

    FzNow = ...
        interp1(tSim,Fz,timeNow,'linear');

    FyReqNow = ...
        interp1(tSim,FyRequired,timeNow,'linear');

    FyReserveNow = ...
        interp1(tSim,FyReserve,timeNow,'linear');

    reserveActiveNow = ...
        interp1( ...
        tSim, ...
        double(reserveActive), ...
        timeNow, ...
        'nearest','extrap') > 0.5;

    requiredOverCapacityNow = ...
        interp1( ...
        tSim, ...
        double(requiredOverCapacity), ...
        timeNow, ...
        'nearest','extrap') > 0.5;

    clampNow = ...
        interp1( ...
        tSim, ...
        double(anyClamp), ...
        timeNow, ...
        'nearest','extrap') > 0.5;

    %% ---------------------------------------------------------
    % PATH / VEHICLE
    % ----------------------------------------------------------

    addpoints(pathTrace,xNow,yNow);

    bodyWorld = ...
        localToWorld(bodyLocal,xNow,yNow,psiNow);

    carPatch.XData = bodyWorld(:,1);
    carPatch.YData = bodyWorld(:,2);

    cgMarker.XData = xNow;
    cgMarker.YData = yNow;

    wheelCentersLocal = [xWheel(:) yWheel(:)];

    wheelCentersWorld = ...
        localToWorld( ...
        wheelCentersLocal, ...
        xNow,yNow,psiNow);

    wheelMarker.XData = wheelCentersWorld(:,1);
    wheelMarker.YData = wheelCentersWorld(:,2);

    wheelMarker.SizeData = ...
        35 + 0.14*FzNow;

    for i = 1:4

        direction = ...
            [cos(deltaNow(i)) sin(deltaNow(i))];

        p1 = ...
            wheelCentersLocal(i,:) - ...
            wheelHalfLength*direction;

        p2 = ...
            wheelCentersLocal(i,:) + ...
            wheelHalfLength*direction;

        endpoints = ...
            localToWorld([p1;p2],xNow,yNow,psiNow);

        wheelLines(i).XData = endpoints(:,1);
        wheelLines(i).YData = endpoints(:,2);

        loadText(i).Position = [ ...
            wheelCentersWorld(i,1), ...
            wheelCentersWorld(i,2), ...
            0];

        loadText(i).String = ...
            sprintf('%s  %.0f N',wheelNames(i),FzNow(i));
    end

    %% ---------------------------------------------------------
    % CLEAN DATA TABLES
    % ----------------------------------------------------------

    statusText.String = sprintf( ...
        'PLAYING   |   %.1f km/h   |   session %.2f s', ...
        VxNow*3.6, ...
        startTime+timeNow);

    inputTable.Data = { ...
        'Vx [m/s]',          sprintf('%+.2f',VxNow); ...
        'Vy* [m/s]',         sprintf('%+.2f',VyNow); ...
        'Ax [m/s^2]',        sprintf('%+.2f',AxNow); ...
        'Ay [m/s^2]',        sprintf('%+.2f',AyNow); ...
        'Yaw [deg/s]',       sprintf('%+.1f',rad2deg(yawNow)); ...
        'Steer* [deg]',      sprintf('%+.2f',rad2deg(steeringInputNow)); ...
        'omega FL [rad/s]',  sprintf('%.1f',wheelSpeedNow(1)); ...
        'omega FR [rad/s]',  sprintf('%.1f',wheelSpeedNow(2)); ...
        'omega RL [rad/s]',  sprintf('%.1f',wheelSpeedNow(3)); ...
        'omega RR [rad/s]',  sprintf('%.1f',wheelSpeedNow(4)); ...
        'Strain FL',         sprintf('%.1f',strainNow(1)); ...
        'Strain FR',         sprintf('%.1f',strainNow(2)); ...
        'Strain RL',         sprintf('%.1f',strainNow(3)); ...
        'Strain RR',         sprintf('%.1f',strainNow(4))};

    calculatedTable.Data = { ...
        'beta [deg]',        sprintf('%+.2f',rad2deg(betaNow)); ...
        'delta FL [deg]',    sprintf('%+.2f',rad2deg(deltaNow(1))); ...
        'delta FR [deg]',    sprintf('%+.2f',rad2deg(deltaNow(2))); ...
        'alpha FL [deg]',    sprintf('%+.2f',rad2deg(alphaNow(1))); ...
        'alpha FR [deg]',    sprintf('%+.2f',rad2deg(alphaNow(2))); ...
        'alpha RL [deg]',    sprintf('%+.2f',rad2deg(alphaNow(3))); ...
        'alpha RR [deg]',    sprintf('%+.2f',rad2deg(alphaNow(4))); ...
        'kappa FL [-]',      sprintf('%+.3f',kappaNow(1)); ...
        'kappa FR [-]',      sprintf('%+.3f',kappaNow(2)); ...
        'kappa RL [-]',      sprintf('%+.3f',kappaNow(3)); ...
        'kappa RR [-]',      sprintf('%+.3f',kappaNow(4))};

    stateCell = cell(4,1);

    for i = 1:4

        if requiredOverCapacityNow(i)
            stateCell{i} = 'REQ>CAP';
        elseif clampNow(i)
            stateCell{i} = 'CLAMP';
        elseif reserveActiveNow(i)
            stateCell{i} = 'RESERVE';
        else
            stateCell{i} = 'free';
        end
    end

    forceTable.Data = { ...
        round(FzNow(1)), round(FxNow(1)), round(FyNow(1)), round(FyReqNow(1)), round(FyReserveNow(1)), round(FxAvailNow(1)), round(TmaxNow(1),1), stateCell{1}; ...
        round(FzNow(2)), round(FxNow(2)), round(FyNow(2)), round(FyReqNow(2)), round(FyReserveNow(2)), round(FxAvailNow(2)), round(TmaxNow(2),1), stateCell{2}; ...
        round(FzNow(3)), round(FxNow(3)), round(FyNow(3)), round(FyReqNow(3)), round(FyReserveNow(3)), round(FxAvailNow(3)), round(TmaxNow(3),1), stateCell{3}; ...
        round(FzNow(4)), round(FxNow(4)), round(FyNow(4)), round(FyReqNow(4)), round(FyReserveNow(4)), round(FxAvailNow(4)), round(TmaxNow(4),1), stateCell{4}};

    %% ---------------------------------------------------------
    % FOUR TIRE ELLIPSES
    % ----------------------------------------------------------

    for i = 1:4

        FxMaxNow = P.muX*FzNow(i);
        FyMaxNow = P.muY*FzNow(i);

        ellipseLine(i).XData = ...
            FxMaxNow*cos(thetaEllipse);

        ellipseLine(i).YData = ...
            FyMaxNow*sin(thetaEllipse);

        forcePoint(i).XData = FxNow(i);
        forcePoint(i).YData = FyNow(i);

        % FxAvail is the conservative longitudinal limit after the
        % required-Fy reserve. It can therefore lie INSIDE the pure
        % current-Fy ellipse boundary.
        availPoint(i).XData = FxAvailNow(i);
        availPoint(i).YData = FyNow(i);

        headroomLine(i).XData = ...
            [FxNow(i) FxAvailNow(i)];

        headroomLine(i).YData = ...
            [FyNow(i) FyNow(i)];

        % Keep graph titles clean: wheel name only.
        axTire(i).Title.String = wheelNames(i);
    end

    drawnow;

    if saveVideo

        writeVideo(writer,getframe(fig));

    else

        pause(1/animationFPS);
    end

    f = f + 1;
end

if saveVideo

    close(writer);

    fprintf('\nSaved video: %s\n',videoName);

end

fprintf('\nReplay complete.\n');

%% ============================================================
% LOCAL FUNCTIONS
% ============================================================

function togglePause(button,fig)

    if ~isgraphics(fig)
        return;
    end

    isPaused = getappdata(fig,'isPaused');
    isPaused = ~isPaused;

    setappdata(fig,'isPaused',isPaused);

    if isPaused
        button.String = 'Resume';
    else
        button.String = 'Pause';
    end
end

function requestReplay(fig,pauseButton)

    if ~isgraphics(fig)
        return;
    end

    setappdata(fig,'replayRequested',true);
    setappdata(fig,'isPaused',false);

    if isgraphics(pauseButton)
        pauseButton.String = 'Pause';
    end
end

function value = ddValue(sectionObj,name)

    entryObj = getEntry(sectionObj,name);

    value = getValue(entryObj);

    if isa(value,'Simulink.Parameter')
        value = value.Value;
    end

end

function value = ddValueOptional(sectionObj,name,defaultValue)

    try
        entryObj = getEntry(sectionObj,name);
        value = getValue(entryObj);

        if isa(value,'Simulink.Parameter')
            value = value.Value;
        end
    catch
        value = defaultValue;
    end

end

function M = asMatrix(ts)

    D = squeeze(ts.Data);

    nTime = numel(ts.Time);

    if size(D,1) == nTime
        M = D;
    elseif size(D,2) == nTime
        M = D.';
    else
        M = reshape(D,nTime,[]);
    end

end

function worldPts = localToWorld(localPts,X,Y,psi)

    c = cos(psi);
    s = sin(psi);

    R = [c -s; s c];

    worldPts = (R*localPts.').';

    worldPts(:,1) = worldPts(:,1) + X;
    worldPts(:,2) = worldPts(:,2) + Y;

end
