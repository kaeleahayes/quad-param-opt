% Script to parse .csv files into data format easily usable in further
% MATLAB script contexts
% written by Kaelea Hayes on 2026_11_29

clc, clear, close all

%% setup
trialName = 'boxdrill';

motorFileName = [trialName, '_csv/CFBolt1_motor_pwm'];
poseFileName = [trialName , '_csv/CFBolt1_pose'];
stateEstFileName = [trialName, '_csv/CFBolt1_state_estimate'];

motorTable = readtable(motorFileName);
poseTable = readtable(poseFileName);
stateEstTable = readtable(stateEstFileName);

Npose = size(poseTable,1);
Nstate = size(stateEstTable,1);
Nmotor = size(motorTable,1);

poseHz = 100; % given from measurement files
posefreq = 1/poseHz;
otherHz = 50;
otherfreq = 1/otherHz;

totalTime = Npose/poseHz;

%% process pose data
poseTimes = [0:posefreq:(totalTime-posefreq)]';
xPos = poseTable.pose_position_x;
yPos = poseTable.pose_position_y;
zPos = poseTable.pose_position_z;
xOr = poseTable.pose_orientation_x;
yOr = poseTable.pose_orientation_y;
zOr = poseTable.pose_orientation_z;
wOr = poseTable.pose_orientation_w;

poseData = [poseTimes xPos yPos zPos xOr yOr zOr wOr];

%% process motor data
motorTimes = [0:otherfreq:(totalTime-otherfreq)]';

if totalTime - motorTimes(end) > otherfreq
    motorTimes(end+1) = totalTime;
end

motorStrings = motorTable.values;

motorPWM = nan*ones(Nmotor,4);
for i = 1:Nmotor
    motorPWM(i,:) = str2num(motorStrings{i}(12:end-1));
end

motorData = [motorTimes motorPWM];

%% process state estimate data
stateEstTimes = motorTimes;

stateEstStrings = stateEstTable.values;

stateEst = nan*ones(Nstate,6);
for i = 1:Nmotor
    stateEst(i,:) = str2num(stateEstStrings{i}(12:end-1));
end

stateEstData = [stateEstTimes stateEst];

%% save and export data
exportName = [trialName, '.mat'];
save(exportName, 'poseData', 'motorData', 'stateEstData');