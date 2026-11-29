%% ============================================================
%  NTC / POWER DATA COMPARISON + 3+2+2 COUPLED FOSTER MODEL
%  Figure 7 uses the same visual settings as the thesis figure.
%  Only Figure 7 is exported: AI_drivecycle.svg
%% ============================================================
clear; clc; close all;

%% FILE NAMES
fileNTCcalib = 'NTC_calib_noATC_20kHz.txt';
fileNTC      = 'NTC_NoATC_20kHz.csv';
filePower    = 'P_noATC_20kHz_v2.csv';
outputFileFigure7 = 'AI_drivecycle.svg';

%% MANUAL TIME ALIGNMENT [s]
% Positive -> shift right; negative -> shift left.
timeShift_NTCcalib = 0;
timeShift_NTC      = 21.515;
timeShift_Power    = -39.424 - 0.1;

%% NTC REPLACEMENT RANGE [s]
replaceStart = 263;
replaceEnd   = 358;

%% OPTIMIZATION SETTINGS
trainingStart  = 50;    % [s]
numberOfStarts = 10;
validationFraction = 0.20;  % Last 20% of eligible samples; 0 = fit all.
useCorrectedNTCForModel = false; % true reproduces original NTC correction
excludeReplacementRange = true; % Exclude suspect interval from fit/metrics
powerIsTotalModule = false;     % false: CSV power is per transistor
numberOfOtherTransistors = 4;
tauLimits = [0.001 2e4];        % [s], original optimization bounds
rng(1);

%% THESIS-WIDE VISUAL SETTINGS (MATCHING REFERENCE FIGURE)
colorPower     = [0.78 0.78 0.78];
colorNTC       = [0.25 0.50 0.75];
colorMeasured  = [0.90 0.48 0.48];
colorEstimated = [0.55 0.08 0.08];
colorError     = [0.00 0.00 0.00];
colorPercentageError = [0.92 0.45 0.08];  % Orange

figureWidth    = 24.0;  % [cm]
figureHeight   = 8.02;  % [cm]
fontName       = 'Latin Modern Roman';
axisFontSize   = 12;
labelFontSize  = 13;
legendFontSize = 13;

powerLineWidth     = 1.1;
measuredLineWidth  = 1.4;
estimatedLineWidth = 2.0;
errorLineWidth     = 1.5;
axisLineWidth      = 0.8;

%% ============================================================
%  DATASET 1: OPTICAL JUNCTION TEMPERATURE
%% ============================================================
fid = fopen(fileNTCcalib,'r');
if fid == -1
    error('Cannot open file: %s',fileNTCcalib);
end
fgetl(fid);
fgetl(fid);
dataCalib = textscan(fid,'%f %f', ...
    'Delimiter',{' ','\t'},'MultipleDelimsAsOne',true);
fclose(fid);

timestamp_calib = dataCalib{1};
T_calib = dataCalib{2};
valid = isfinite(timestamp_calib) & isfinite(T_calib);
timestamp_calib = timestamp_calib(valid);
T_calib = T_calib(valid);
if isempty(timestamp_calib)
    error('No valid data found in %s.',fileNTCcalib);
end

% Optical timestamps are expressed in units of 0.1 ms.
time_calib = (timestamp_calib-timestamp_calib(1))*1e-4;
time_calib = time_calib + timeShift_NTCcalib;

[time_calib_unique,~,groupIdx_calib] = unique(time_calib);
T_calib_unique = accumarray(groupIdx_calib,T_calib,[],@mean);
duplicateCount_calib = numel(time_calib)-numel(time_calib_unique);

%% ============================================================
%  DATASET 2: NTC BASEPLATE TEMPERATURE
%% ============================================================
dataNTC = readmatrix(fileNTC,'NumHeaderLines',2);
if size(dataNTC,2) < 20
    error('File %s contains only %d columns. Expected at least 20.', ...
        fileNTC,size(dataNTC,2));
end
sample_NTC = dataNTC(:,19);
T_NTC = dataNTC(:,20);
valid = isfinite(sample_NTC) & isfinite(T_NTC);
sample_NTC = sample_NTC(valid);
T_NTC = T_NTC(valid);
if isempty(sample_NTC)
    error('No valid T_NTC data found in %s.',fileNTC);
end

% One NTC sample corresponds to one second.
time_NTC = sample_NTC + timeShift_NTC;

%% ============================================================
%  DATASET 3: POWER
%% ============================================================
dataPower = readmatrix(filePower);
if size(dataPower,2) < 2
    error('Power file does not contain two numeric columns.');
end
time_Power = dataPower(:,1);
P_noATC = dataPower(:,2);
valid = isfinite(time_Power) & isfinite(P_noATC);
time_Power = time_Power(valid);
P_noATC = P_noATC(valid);
if isempty(time_Power)
    error('No valid power data found in %s.',filePower);
end

time_Power = time_Power-time_Power(1);
time_Power = time_Power+timeShift_Power;

%% DATASET AND TIME ALIGNMENT INFORMATION
fprintf('\n=============================================\n');
fprintf('DATASET INFORMATION / TIME ALIGNMENT\n');
fprintf('=============================================\n');
fprintf('Optical duplicates removed: %d\n',duplicateCount_calib);
fprintf('Optical shift = %+.3f s\n',timeShift_NTCcalib);
fprintf('NTC shift     = %+.3f s\n',timeShift_NTC);
fprintf('Power shift   = %+.3f s\n',timeShift_Power);
fprintf('Optical time range = %.3f ... %.3f s\n', ...
    min(time_calib_unique),max(time_calib_unique));
fprintf('NTC time range     = %.3f ... %.3f s\n', ...
    min(time_NTC),max(time_NTC));
fprintf('Power time range   = %.3f ... %.3f s\n', ...
    min(time_Power),max(time_Power));

%% ============================================================
%  FIGURE 1: RAW ALIGNED DATASETS
%% ============================================================
figure(1);
set(gcf,'Position',[100 100 1250 650]);
yyaxis left;
plot(time_calib_unique,T_calib_unique,'LineWidth',1.2, ...
    'DisplayName','NTC calibration');
hold on;
plot(time_NTC,T_NTC,'LineWidth',1.2,'DisplayName','T_{NTC}');
ylabel('Temperature [^{\circ}C]');
yyaxis right;
plot(time_Power,P_noATC,'LineWidth',1.1,'DisplayName','Power');
ylabel('Power [W]');
xlabel('Time [s]');
title('Raw aligned datasets');
grid on; box on;
legend('Location','best');

%% ============================================================
%  FIGURE 2: RAW DATASETS, LINKED TIME AXIS
%% ============================================================
figure(2);
set(gcf,'Position',[100 100 1250 850]);
ax1 = subplot(3,1,1);
plot(time_calib_unique,T_calib_unique,'LineWidth',1.2);
ylabel('Temperature [^{\circ}C]'); title('NTC calibration');
grid on; box on;
ax2 = subplot(3,1,2);
plot(time_NTC,T_NTC,'LineWidth',1.2);
ylabel('Temperature [^{\circ}C]'); title('T_{NTC} - raw');
grid on; box on;
ax3 = subplot(3,1,3);
plot(time_Power,P_noATC,'LineWidth',1.2);
xlabel('Time [s]'); ylabel('Power [W]'); title('Power');
grid on; box on;
linkaxes([ax1 ax2 ax3],'x');
drawnow;

%% PAUSE FOR MANUAL ALIGNMENT CHECK
fprintf('\nCheck Figures 1 and 2 for time alignment.\n');
input('Press ENTER to continue with correction and AI... ','s');

%% ============================================================
%  REPLACE NTC WITH OPTICAL TEMPERATURE IN SELECTED RANGE
%% ============================================================
T_NTC_raw = T_NTC;
replaceIdx = time_NTC >= replaceStart & time_NTC <= replaceEnd;
if any(replaceIdx)
    replacementTime = time_NTC(replaceIdx);
    validReplacement = ...
        replacementTime >= min(time_calib_unique) & ...
        replacementTime <= max(time_calib_unique);
    replaceIndices = find(replaceIdx);
    replaceIndices = replaceIndices(validReplacement);
    replacementTime = replacementTime(validReplacement);
    T_calib_interp = interp1(time_calib_unique,T_calib_unique, ...
        replacementTime,'linear');
    T_NTC(replaceIndices) = T_calib_interp;
else
    warning('No T_NTC samples found between %.1f and %.1f s.', ...
        replaceStart,replaceEnd);
end
fprintf('NTC replacement completed for %.1f ... %.1f s.\n', ...
    replaceStart,replaceEnd);

%% ============================================================
%  FIGURE 3: CORRECTED NTC AND OPTICAL MEASUREMENT
%% ============================================================
fig3 = figure(3);
set(fig3,'Position',[100 100 1250 650], ...
    'Color','white','Renderer','painters');
axFig3 = axes('Parent',fig3);
hold(axFig3,'on');
pOptic = plot(axFig3,time_calib_unique,T_calib_unique, ...
    'Color',[0.70 0.12 0.12],'LineWidth',1.6);
pNTC3 = plot(axFig3,time_NTC,T_NTC, ...
    'Color',[0.10 0.35 0.65],'LineWidth',1.6);
xlabel(axFig3,'Time [s]','Interpreter','latex','FontSize',labelFontSize);
ylabel(axFig3,'Temperature [$^{\circ}$C]', ...
    'Interpreter','latex','FontSize',labelFontSize);
t = title(axFig3,'Temperature measurement comparison', ...
    'Interpreter','latex','FontSize',labelFontSize);
t.Units = 'normalized';
t.Position(2) = 1.04;
formatThesisAxes(axFig3,fontName,axisFontSize,axisLineWidth);
legend(axFig3,[pOptic pNTC3], ...
    {'$T_{\mathrm{j}}$ (optic measurement)','$T_{\mathrm{NTC}}$'}, ...
    'Interpreter','latex','FontSize',legendFontSize, ...
    'Location','best','Box','off');
drawnow;

%% ============================================================
%  PREPARE COMMON DATA FOR THE FOSTER MODEL
%% ============================================================
[time_NTC_unique,~,groupIdx_NTC] = unique(time_NTC);
T_NTC_unique = accumarray(groupIdx_NTC,T_NTC,[],@mean);
T_NTC_raw_unique = accumarray(groupIdx_NTC,T_NTC_raw,[],@mean);
if useCorrectedNTCForModel
    T_NTC_reference = T_NTC_unique;
else
    T_NTC_reference = T_NTC_raw_unique;
end

[time_calib_AI,~,groupIdx_calib_AI] = unique(time_calib);
T_calib_AI = accumarray(groupIdx_calib_AI,T_calib,[],@mean);

[time_Power_unique,~,groupIdx_Power] = unique(time_Power);
P_noATC_unique = accumarray(groupIdx_Power,P_noATC,[],@mean);

% Use power samples as the common model time base.
time_model = time_Power_unique;
P_model = P_noATC_unique;
if powerIsTotalModule
    P_model = P_model/(2+numberOfOtherTransistors);
end
commonStart = max([min(time_model),min(time_NTC_unique),min(time_calib_AI)]);
commonEnd = min([max(time_model),max(time_NTC_unique),max(time_calib_AI)]);
if commonEnd <= commonStart
    error('No common time range exists between the datasets.');
end
fprintf('\nCommon model time range = %.3f ... %.3f s\n', ...
    commonStart,commonEnd);
validCommon = time_model >= commonStart & time_model <= commonEnd;
time_model = time_model(validCommon);
P_model = P_model(validCommon);

% Use the selected measured NTC reference throughout model and Figure 7.
T_NTC_model = interp1(time_NTC_unique,T_NTC_reference,time_model,'linear');
T_target = interp1(time_calib_AI,T_calib_AI,time_model,'linear');
validAI = isfinite(time_model) & isfinite(P_model) & ...
    isfinite(T_NTC_model) & isfinite(T_target);
time_model = time_model(validAI);
P_model = P_model(validAI);
T_NTC_model = T_NTC_model(validAI);
T_target = T_target(validAI);

%% ============================================================
%  CALIBRATION / VALIDATION MASKS AND POWER INPUTS
%% ============================================================
eligibleIdx = time_model >= trainingStart;
if excludeReplacementRange || useCorrectedNTCForModel
    % Exclude the full replacement interval, including adjacent samples
    % affected by linear interpolation of corrected NTC values.
    left = find(time_NTC_unique < replaceStart,1,'last');
    right = find(time_NTC_unique > replaceEnd,1,'first');
    if isempty(left),  exclusionStart = replaceStart;
    else, exclusionStart = time_NTC_unique(left); end
    if isempty(right), exclusionEnd = replaceEnd;
    else, exclusionEnd = time_NTC_unique(right); end
    eligibleIdx = eligibleIdx & ...
        ~(time_model >= exclusionStart & time_model <= exclusionEnd);
end
eligibleSamples = find(eligibleIdx);
if numel(eligibleSamples) < 15
    error('Not enough eligible temperature samples for calibration.');
end
if validationFraction < 0 || validationFraction >= 1
    error('validationFraction must be in [0,1).');
end
nValidation = floor(validationFraction*numel(eligibleSamples));
nTraining = numel(eligibleSamples)-nValidation;
if nTraining < 15
    error('Not enough training samples. Reduce validationFraction.');
end
trainingIdx = false(size(time_model));
validationIdx = false(size(time_model));
trainingIdx(eligibleSamples(1:nTraining)) = true;
validationIdx(eligibleSamples(nTraining+1:end)) = true;

% All losses are assumed equal on a per-transistor basis.
P_self = P_model(:);
P_near = P_model(:);
P_other = numberOfOtherTransistors*P_model(:);
P_inputs = [P_self P_near P_other];
% Columns of branchPower select the appropriate heat source.
branchPower = P_inputs(:,[1 1 1 2 2 3 3]);
DeltaT_measured = T_target-T_NTC_model;

fprintf('\nCalibration samples: %d | Validation samples: %d\n', ...
    sum(trainingIdx),sum(validationIdx));
fprintf('NTC reference corrected: %d\n',useCorrectedNTCForModel);
fprintf('Power input: per-transistor P, adjacent P, remaining %d*P.\n', ...
    numberOfOtherTransistors);
if ~any(P_self(trainingIdx)>0)
    error('No positive power samples in training region.');
end
fprintf(['NOTE: identical losses do not identify separate physical coupling ' ...
    'impedances. Group labels assume increasing thermal time constants.\n']);

%% ============================================================
%  MULTI-START NELDER-MEAD + NONNEGATIVE LEAST SQUARES
%
%  For any candidate tau, the model is linear in R. Solve R >= 0
%  using lsqnonneg, and optimize only log(tau) using fminsearch.
%  C = tau/R for active branches. Zero R means an inactive branch.
%% ============================================================
options = optimset('Display','off','MaxIter',3000, ...
    'MaxFunEvals',20000,'TolX',1e-6,'TolFun',1e-8);

% Refit the original 3-branch model using exactly the same data and masks.
% Include the latest previously identified time constants as the seed.
tauInitial3 = [0.293508 1.481420 26.068684];
[R_base,tau_base,cost_base] = fitFosterMultiStart(time_model, ...
    repmat(P_self,1,3),DeltaT_measured,trainingIdx,tauInitial3, ...
    tauLimits,numberOfStarts,options,'3-BRANCH BASELINE');
[T_base,DeltaT_base] = simulateFosterModel(time_model, ...
    repmat(P_self,1,3),T_NTC_model,R_base,tau_base);

% Seed the seven-pole fit with baseline poles plus four additional poles.
% Sorting assigns the three fastest poles to self, next two to near,
% and last two to other. This is a modelling prior, not an observation.
tauInitial7 = sort([tau_base 0.05 3 15 100]);
[R,tau,bestCost] = fitFosterMultiStart(time_model,branchPower, ...
    DeltaT_measured,trainingIdx,tauInitial7,tauLimits, ...
    numberOfStarts,options,'7-BRANCH COUPLED MODEL');
C = nan(size(R));
activeBranches = R>0;
C(activeBranches) = tau(activeBranches)./R(activeBranches);

[T_model,DeltaT_branches] = simulateFosterModel(time_model, ...
    branchPower,T_NTC_model,R,tau);
DeltaT_self = sum(DeltaT_branches(:,1:3),2);
DeltaT_near = sum(DeltaT_branches(:,4:5),2);
DeltaT_other = sum(DeltaT_branches(:,6:7),2);

% Results in per-source units. The last two R values multiply 4*P.
R_self = R(1:3);    C_self = C(1:3);    tau_self = tau(1:3);
R_near = R(4:5);    C_near = C(4:5);    tau_near = tau(4:5);
R_other = R(6:7);   C_other = C(6:7);   tau_other = tau(6:7);
R_effective = sum(R_self)+sum(R_near)+ ...
    numberOfOtherTransistors*sum(R_other);

fprintf('\nIDENTIFIED 7-BRANCH COUPLED FOSTER MODEL\n');
fprintf(' Group     Branch       Rth [K/W]        Cth [J/K]       tau [s]\n');
branchGroup = {'Self','Self','Self','Near','Near','Other','Other'};
for i = 1:7
    fprintf(' %-8s    %d       %12.6g     %12.6g     %12.6g\n', ...
        branchGroup{i},i,R(i),C(i),tau(i));
end
fprintf('Self Rth = %.8f K/W\n',sum(R_self));
fprintf('Near Rth = %.8f K/W\n',sum(R_near));
fprintf('Other Rth (per source W) = %.8f K/W\n',sum(R_other));
fprintf('Effective Rth relative to per-transistor P = %.8f K/W\n',R_effective);
fprintf('Training MSE = %.8f degC^2\n',bestCost);
if any(~activeBranches)
    fprintf('Inactive branches have R=0 and C=NaN (undefined).\n');
end
fprintf('\nBASELINE AND COUPLED MODEL COMPARISON\n');
printAccuracy('3RC training',T_target,T_base,trainingIdx);
printAccuracy('7RC training',T_target,T_model,trainingIdx);
printAccuracy('3RC validation',T_target,T_base,validationIdx);
printAccuracy('7RC validation',T_target,T_model,validationIdx);

% Keep the familiar scalar error metrics in the workspace.
temperatureError = T_target(trainingIdx)-T_model(trainingIdx);
RMSE = sqrt(mean(temperatureError.^2));
MAE = mean(abs(temperatureError));
maxError = max(abs(temperatureError));

%% ============================================================
%  FIGURE 4: IDENTIFIED MODEL (DISPLAY ONLY, NO EXPORT)
%% ============================================================
figThermal = figure(4);
set(figThermal,'Units','centimeters', ...
    'Position',[5 5 figureWidth figureHeight], ...
    'Color','white','Renderer','painters');
axThermal = axes('Parent',figThermal);
hold(axThermal,'on');
yyaxis(axThermal,'right');
pPower = plot(axThermal,time_model,P_model, ...
    'Color',colorPower,'LineStyle','--','LineWidth',powerLineWidth);
ylabel(axThermal,'Power [W]','Interpreter','latex','FontSize',labelFontSize);
yyaxis(axThermal,'left');
pMeasured = plot(axThermal,time_model,T_target, ...
    'Color',colorMeasured,'LineWidth',measuredLineWidth);
pFitted = plot(axThermal,time_model,T_model, ...
    'Color',colorEstimated,'LineWidth',estimatedLineWidth);
ylabel(axThermal,'$T_{\mathrm{j}}$ [$^{\circ}$C]', ...
    'Interpreter','latex','FontSize',labelFontSize);
xlabel(axThermal,'Time [s]','Interpreter','latex','FontSize',labelFontSize);
formatThesisAxes(axThermal,fontName,axisFontSize,axisLineWidth);
lgd4 = legend(axThermal,[pPower pMeasured pFitted], ...
    {'$\mathit{Power}$','$T_{\mathrm{j,measured}}$','$T_{\mathrm{j,7RC}}$'}, ...
    'Interpreter','latex','FontSize',legendFontSize, ...
    'Location','northoutside','Orientation','horizontal', ...
    'NumColumns',3,'Box','off');
lgd4.ItemTokenSize = [18 8];

%% ============================================================
%  FIGURE 5: GROUPED THERMAL CONTRIBUTIONS (DISPLAY ONLY)
%% ============================================================
fig5 = figure(5);
set(fig5,'Position',[100 100 1200 800]);
axF1 = subplot(4,1,1);
plot(time_model,DeltaT_self,'Color',colorEstimated,'LineWidth',1.2);
ylabel('\DeltaT_{self} [^{\circ}C]'); title('Self-heating (3 RC branches)');
grid on; box on;
axF2 = subplot(4,1,2);
plot(time_model,DeltaT_near,'Color',[0.25 0.50 0.75],'LineWidth',1.2);
ylabel('\DeltaT_{near} [^{\circ}C]'); title('Adjacent transistor (2 RC branches)');
grid on; box on;
axF3 = subplot(4,1,3);
plot(time_model,DeltaT_other,'Color',[0.92 0.45 0.08],'LineWidth',1.2);
ylabel('\DeltaT_{other} [^{\circ}C]'); title('Remaining transistors (2 RC branches)');
grid on; box on;
axF4 = subplot(4,1,4);
plot(time_model,P_self,'Color',colorPower,'LineStyle','--','LineWidth',1.1);
xlabel('Time [s]'); ylabel('Power [W]'); title('Power per transistor');
grid on; box on;
linkaxes([axF1 axF2 axF3 axF4],'x');

%% ============================================================
%  MANUAL 3-BRANCH REFERENCE (ORIGINAL PARAMETERS RETAINED)
%% ============================================================
R_test = [0.886 1.17 0.385];
C_test = [0.121 0.429 7.138];
tau_test = R_test.*C_test;
[T_manual,DeltaT_test] = simulateFosterModel(time_model, ...
    repmat(P_self,1,3),T_NTC_model,R_test,tau_test);
printAccuracy('Manual 3RC training',T_target,T_manual,trainingIdx);
printAccuracy('Manual 3RC validation',T_target,T_manual,validationIdx);

%% ============================================================
%  FIGURE 6: BASELINE AND COUPLED MODEL COMPARISON (DISPLAY ONLY)
%% ============================================================
figTest = figure(6);
set(figTest,'Units','centimeters', ...
    'Position',[5 5 figureWidth figureHeight], ...
    'Color','white','Renderer','painters');
axTest = axes('Parent',figTest);
hold(axTest,'on');
yyaxis(axTest,'right');
pPowerTest = plot(axTest,time_model,P_model, ...
    'Color',colorPower,'LineStyle','--','LineWidth',powerLineWidth);
ylabel(axTest,'Power [W]','Interpreter','latex','FontSize',labelFontSize);
yyaxis(axTest,'left');
pMeasuredTest = plot(axTest,time_model,T_target, ...
    'Color',colorMeasured,'LineWidth',measuredLineWidth);
pBase = plot(axTest,time_model,T_base, ...
    'Color',colorNTC,'LineStyle','--','LineWidth',estimatedLineWidth);
pManual = plot(axTest,time_model,T_manual, ...
    'Color',[0.35 0.35 0.35],'LineStyle',':','LineWidth',1.4);
pTest = plot(axTest,time_model,T_model, ...
    'Color',colorEstimated,'LineWidth',estimatedLineWidth);
ylabel(axTest,'$T_{\mathrm{j}}$ [$^{\circ}$C]', ...
    'Interpreter','latex','FontSize',labelFontSize);
xlabel(axTest,'Time [s]','Interpreter','latex','FontSize',labelFontSize);
formatThesisAxes(axTest,fontName,axisFontSize,axisLineWidth);
lgdTest = legend(axTest,[pPowerTest pMeasuredTest pBase pManual pTest], ...
    {'$\mathit{Power}$','$T_{\mathrm{j,measured}}$', ...
     'Fitted 3RC','Manual 3RC','Fitted 7RC'}, ...
    'Interpreter','latex','FontSize',legendFontSize, ...
    'Location','northoutside','Orientation','horizontal', ...
    'NumColumns',3,'Box','off');
lgdTest.ItemTokenSize = [18 8];

%% ============================================================
%  FIGURE 7: COUPLED FOSTER MODEL AND TEMPERATURE ERROR
%  Only this figure is exported.
%  (a) Power, selected NTC reference, measured Tj, estimated Tj
%  (b) Temperature error [degC] and percentage error [%]
%% ============================================================
errorFig7 = T_model-T_target;
% Do not display errors in the excluded suspect NTC interval.
if excludeReplacementRange || useCorrectedNTCForModel
    excludedPlot = time_model >= exclusionStart & time_model <= exclusionEnd;
    errorFig7(excludedPlot) = NaN;
else
    excludedPlot = false(size(time_model));
end

% Calculate absolute percentage error BEFORE averaging.
% The measured optical junction temperature is the reference.
percentageErrorFig7 = NaN(size(T_target));
validMeasuredTemperature = isfinite(T_target) & abs(T_target) > 1e-12;
percentageErrorFig7(validMeasuredTemperature) = ...
    100 * abs(errorFig7(validMeasuredTemperature)) ./ ...
    abs(T_target(validMeasuredTemperature));

% Centered 1.0 s moving averages for the DISPLAYED error curves only.
% SamplePoints specifies seconds, independently of the sample rate.
errorAverageWindow = 1.0; % [s]
errorFig7_filtered = movmean(errorFig7,errorAverageWindow, ...
    'omitnan','SamplePoints',time_model);
percentageErrorFig7_filtered = movmean(percentageErrorFig7, ...
    errorAverageWindow,'omitnan','SamplePoints',time_model);
errorFig7_filtered(excludedPlot) = NaN;
percentageErrorFig7_filtered(excludedPlot) = NaN;

fig7 = figure(7);
set(fig7,'Units','centimeters', ...
    'Position',[5 5 figureWidth 1.45*figureHeight], ...
    'Color','white','Renderer','painters');
tl7 = tiledlayout(fig7,2,1, ...
    'TileSpacing','compact','Padding','compact');

%% (a) TEMPERATURES AND POWER
ax7_top = nexttile(tl7,1);
hold(ax7_top,'on');

% Right axis: light gray power in the background.
yyaxis(ax7_top,'right');
pPower7 = plot(ax7_top,time_model,P_model, ...
    'Color',colorPower,'LineStyle','--','LineWidth',powerLineWidth);
ylabel(ax7_top,'Power [W]', ...
    'Interpreter','latex','FontSize',labelFontSize);

% Left axis: the SAME NTC reference used in the coupled model.
yyaxis(ax7_top,'left');
pNTC7 = plot(ax7_top,time_model,T_NTC_model, ...
    'Color',colorNTC,'LineStyle','-', ...
    'LineWidth',measuredLineWidth);
pMeasured7 = plot(ax7_top,time_model,T_target, ...
    'Color',colorMeasured,'LineStyle','-', ...
    'LineWidth',measuredLineWidth);
pEstimated7 = plot(ax7_top,time_model,T_model, ...
    'Color',colorEstimated,'LineStyle','-', ...
    'LineWidth',estimatedLineWidth);

ylabel(ax7_top,'Temperature [$^{\circ}$C]', ...
    'Interpreter','latex','FontSize',labelFontSize);
formatThesisAxes(ax7_top,fontName,axisFontSize,axisLineWidth);
text(ax7_top,0.02,0.96,'(a)', ...
    'Units','normalized','Interpreter','latex', ...
    'FontSize',labelFontSize+1,'FontWeight','bold', ...
    'VerticalAlignment','top','Color','k');

% Common legend contains only the four signals in subplot (a).
% Restore the mathematical signal names used in the reference figure.
lgd7 = legend(ax7_top, ...
    [pPower7 pNTC7 pMeasured7 pEstimated7], ...
    {'$\mathit{Power}$', ...
     '$T_{\mathrm{NTC}}$', ...
     '$T_{\mathrm{j,measured}}$', ...
     '$T_{\mathrm{j,estimated}}$'}, ...
    'Interpreter','latex','FontSize',legendFontSize, ...
    'Location','northoutside','Orientation','horizontal', ...
    'NumColumns',4,'Box','off');
lgd7.ItemTokenSize = [18 8];
lgd7.Layout.Tile = 'north';

%% (b) ABSOLUTE AND PERCENTAGE TEMPERATURE ERRORS
ax7_bottom = nexttile(tl7,2);
hold(ax7_bottom,'on');

% Left axis: filtered signed error, estimated minus measured [degC].
yyaxis(ax7_bottom,'left');
pError7 = plot(ax7_bottom,time_model,errorFig7_filtered, ...
    'Color',colorError,'LineStyle','-', ...
    'LineWidth',errorLineWidth);
ylabel(ax7_bottom,'Temperature error [$^{\circ}$C]', ...
    'Interpreter','latex','FontSize',labelFontSize);

% Right axis: absolute error relative to measured Tj [%].
yyaxis(ax7_bottom,'right');
pPercentageError7 = plot(ax7_bottom,time_model, ...
    percentageErrorFig7_filtered, ...
    'Color',colorPercentageError,'LineStyle','-', ...
    'LineWidth',errorLineWidth);
ylabel(ax7_bottom,'Percentage error [\%]', ...
    'Interpreter','latex','FontSize',labelFontSize, ...
    'Color',colorPercentageError);

xlabel(ax7_bottom,'Time [s]', ...
    'Interpreter','latex','FontSize',labelFontSize);
formatThesisAxes(ax7_bottom,fontName,axisFontSize,axisLineWidth);

% Only subplot (b)'s percentage-error axis is orange.
ax7_bottom.YAxis(1).Color = [0 0 0];
ax7_bottom.YAxis(2).Color = colorPercentageError;
ax7_top.YAxis(1).Color = [0 0 0];
ax7_top.YAxis(2).Color = [0 0 0];

text(ax7_bottom,0.02,0.96,'(b)', ...
    'Units','normalized','Interpreter','latex', ...
    'FontSize',labelFontSize+1,'FontWeight','bold', ...
    'VerticalAlignment','top','Color','k');

% Same time range for both subplots. No bottom legend or 'Error' title.
linkaxes([ax7_top ax7_bottom],'x');
xlim(ax7_top,[min(time_model) max(time_model)]);

%% EXPORT ONLY FIGURE 7
exportgraphics(fig7,outputFileFigure7, ...
    'ContentType','vector','BackgroundColor','white');
fprintf('\nFigure 7 exported to: %s\n',outputFileFigure7);

%% ============================================================
%  LOCAL FUNCTION: MULTI-START FIT
%% ============================================================
function [bestR,bestTau,bestCost] = fitFosterMultiStart( ...
    time,branchPower,targetRise,trainingIdx,tauInitial,tauLimits, ...
    numberOfStarts,options,modelName)

    n = size(branchPower,2);
    low = log(tauLimits(1));
    high = log(tauLimits(2));
    xInitial = min(max(log(sort(tauInitial(:).')),low),high);
    bestCost = inf;
    bestR = [];
    bestTau = [];
    fprintf('\nSTARTING %s\n',modelName);

    dt = diff(time(:));
    % Cache exact time intervals for all optimization calls.
    obj = @(x) fosterCostFunction(x,dt,branchPower,targetRise, ...
        trainingIdx,low,high);
    for startNumber = 1:numberOfStarts
        if startNumber == 1
            x0 = xInitial;
        elseif mod(startNumber,3) == 0
            x0 = sort(low+(high-low)*rand(1,n));
        else
            x0 = sort(xInitial+0.8*randn(1,n));
        end
        x0 = min(max(x0,low),high);
        [initialCost,R0,tau0] = fosterCostFunction(x0,dt,branchPower, ...
            targetRise,trainingIdx,low,high);
        % Retain the seed if the optimizer fails to improve it.
        if initialCost < bestCost
            bestCost = initialCost;
            bestR = R0;
            bestTau = tau0;
        end
        xResult = fminsearch(obj,x0,options);
        [costResult,Rresult,tauResult] = fosterCostFunction(xResult, ...
            dt,branchPower,targetRise,trainingIdx,low,high);
        fprintf('Optimization %2d/%2d | Initial %.6f | Final %.6f\n', ...
            startNumber,numberOfStarts,initialCost,costResult);
        if costResult < bestCost
            bestCost = costResult;
            bestR = Rresult;
            bestTau = tauResult;
        end
    end
    if isempty(bestR) || ~isfinite(bestCost)
        error('No feasible Foster model was found.');
    end
end

%% ============================================================
%  LOCAL FUNCTION: PROFILED OPTIMIZATION COST
%% ============================================================
function [cost,R,tau] = fosterCostFunction(x,dt,branchPower, ...
    targetRise,trainingIdx,low,high)
    x = x(:).';
    R = [];
    tau = [];
    if any(~isfinite(x))
        cost = 1e20;
        return;
    end
    violation = max(low-x,0)+max(x-high,0);
    if any(violation>0)
        cost = 1e12+1e8*sum(violation.^2);
        return;
    end
    % Ordered poles provide a conventional group assignment.
    tau = exp(sort(x));
    H = fosterBasis(dt,branchPower,tau);
    A = H(trainingIdx,:);
    b = targetRise(trainingIdx);

    % Normalize basis columns to improve numerical conditioning.
    columnScale = sqrt(sum(A.^2,1));
    columnScale(columnScale==0) = 1;
    A_scaled = bsxfun(@rdivide,A,columnScale);
    % R is solved simultaneously for all branches (nonnegative).
    q = lsqnonneg(A_scaled,b);
    R = q(:).'./columnScale;
    residual = b-A*R(:);
    cost = mean(residual.^2);
    if ~isfinite(cost)
        cost = 1e20;
    end
end

%% ============================================================
%  LOCAL FUNCTION: EXACT DISCRETE FOSTER BASIS (UNIT R)
%% ============================================================
function H = fosterBasis(dt,branchPower,tau)
    N = size(branchPower,1);
    n = size(branchPower,2);
    H = zeros(N,n);
    if N < 2, return; end
    if any(dt<=0), error('Model timestamps must increase.'); end
    % Fast filter implementation only for a numerically uniform time base.
    if max(abs(dt-dt(1))) <= 1e-10*dt(1)
        alpha = exp(-dt(1)./tau);
        gain = -expm1(-dt(1)./tau);
        for i = 1:n
            H(:,i) = filter([0 gain(i)],[1 -alpha(i)],branchPower(:,i));
        end
    else
        % Exact zero-order-hold update for irregular measurement intervals.
        exponent = -bsxfun(@rdivide,dt,tau);
        alpha = exp(exponent);
        gain = -expm1(exponent);
        for k = 2:N
            H(k,:) = alpha(k-1,:).*H(k-1,:) + ...
                gain(k-1,:).*branchPower(k-1,:);
        end
    end
end

%% ============================================================
%  LOCAL FUNCTION: GENERAL FOSTER MODEL
%% ============================================================
function [Tmodel,DeltaT] = simulateFosterModel(time,branchPower,Tntc,R,tau)
    H = fosterBasis(diff(time(:)),branchPower,tau(:).');
    DeltaT = bsxfun(@times,H,R(:).');
    Tmodel = Tntc(:)+sum(DeltaT,2);
end

%% ============================================================
%  LOCAL FUNCTION: ACCURACY REPORT
%% ============================================================
function printAccuracy(label,Ttarget,Tmodel,idx)
    if ~any(idx)
        fprintf('%s: not evaluated (no samples).\n',label);
        return;
    end
    e = Ttarget(idx)-Tmodel(idx);
    fprintf('%s | RMSE %.6f degC | MAE %.6f degC | Max error %.6f degC\n', ...
        label,sqrt(mean(e.^2)),mean(abs(e)),max(abs(e)));
end

%% ============================================================
%  LOCAL FUNCTION: THESIS AXIS FORMATTING
%% ============================================================
function formatThesisAxes(ax,fontName,axisFontSize,axisLineWidth)
    ax.FontName = fontName;
    ax.FontSize = axisFontSize;
    ax.LineWidth = axisLineWidth;
    ax.TickLabelInterpreter = 'latex';
    ax.TickDir = 'out';
    ax.TickLength = [0.012 0.012];
    ax.Layer = 'top';
    ax.XMinorTick = 'on';
    ax.YMinorTick = 'on';
    ax.XAxis.Exponent = 0;
    ax.XColor = [0 0 0];
    if numel(ax.YAxis) >= 1
        ax.YAxis(1).Color = [0 0 0];
    end
    if numel(ax.YAxis) >= 2
        ax.YAxis(2).Color = [0 0 0];
    end
    grid(ax,'on');
    ax.GridAlpha = 0.16;
    ax.GridLineStyle = '-';
    ax.MinorGridAlpha = 0.08;
    ax.MinorGridLineStyle = ':';
    box(ax,'on');
end
