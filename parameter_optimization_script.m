clc, clear, close all

%% PART ONE - FIT TO FIGURE 8 DATA

global xhat; global u;

% load figure8 data
load('processed_data/figure8.mat')

% create demo plot
figure(1)
hold on
plot(stateEstData(:,2), stateEstData(:,3), 'LineWidth', 2, 'DisplayName', 'Position data')
axis equal
grid on
title('figure8')
xlabel('X [m]'), ylabel('Y [m]')
legend()

t = stateEstData(:,1);
dt = diff(t(1:2));
T = t(end);
dt = 0.02;

% set up data variables
xdata = [stateEstData(:, 2:4)];
thetadata = deg2rad([stateEstData(:,5:7)]);
u = motorData(:, 2:end);
N = size(xdata,1);

%vest = [zeros(1,3); diff(xdata)];
%vest = [gradient(xdata(:,1),dt) gradient(xdata(:,2),dt) gradient(xdata(:,3),dt)];
xs = smoothdata(movmedian(xdata, 5, 1), 1, 'sgolay', 21);
vest = [gradient(xs(:,1),dt) gradient(xs(:,2),dt) gradient(xs(:,3),dt)];
%omegaest = [zeros(1,3); diff(thetadata)];
%omegaest = [gradient(thetadata(:,1),dt) gradient(thetadata(:,2),dt) gradient(thetadata(:,3),dt)];
ths = smoothdata(movmedian(thetadata, 5, 1), 1, 'sgolay', 21);
omegaest = [gradient(ths(:,1),dt) gradient(ths(:,2),dt) gradient(ths(:,3),dt)];

xhat = [xdata, vest, thetadata, omegaest];


% limit data only to active flight
%flightIdx = xdata(:,3)>0.98;
flightIdx = stateEstData(:,1)>10.4 & stateEstData(:,1) < 20.;
xdata = xdata(flightIdx,:);
thetadata = thetadata(flightIdx,:);
thetadata(:,2) = -thetadata(:,2);
vest = vest(flightIdx,:);
omegaest = omegaest(flightIdx,:);
u = u(flightIdx,:);
N = size(xdata,1);
xhat = [xdata vest thetadata omegaest];
t = t(flightIdx);
T = t(end);

% Set up optimization parameters
A = [];
b = [];
Aeq = [];
beq = [];
% we must choose lower bound on cd to be > 0
% lb = -inf*ones(N+1,12);
% lb(N+1, 12) = 0;
lb = [];
ub = [];

% prepare x for passing in
xpi0 = ones(N+1, 6);
xpi0(N+1,:) = [0.0183 zeros(1, 5)];
xpi0(1,:) = xhat(1,1:6);

for j = 2:N
    % stack states, inputs, parameters into vector
    xupvec = [xpi0(j-1,:), xhat(j-1,7:12), u(j-1,:), xpi0(N+1,1)];

    % update only translation dynamics
    xupdate = dt.*dynamics_function(xupvec);
    posupdate = xupdate(1:2);
    velupdate = xupdate(4:6);
    orupdate = xhat(j, 7:9);
    omegaupdate = xhat(j, 10:12);

    % use model dynamics to update xpi0 at next time step
    xpi0(j,:) = [xpi0(j-1, 1:2) + posupdate, xhat(j,3), xpi0(j-1, 4:6) + velupdate];
end

% figure(444)
% hold on
% plot(xpi0(1:end-1,1), xpi0(1:end-1,2))
% figure(555)
% hold on
% plot(t, xpi0(1:end-1,3))
% figure(777)
% hold on
% plot(t, xpi0(1:end-1,1), 'DisplayName', 'x')
% plot(t, xhat(:,1), 'DisplayName', 'X-data')
% plot(t, xpi0(1:end-1,2), 'DisplayName', 'y')
% plot(t, xhat(:,2), 'DisplayName', 'Y-data')
% legend

% settings
nonlcon = @quadcopter_dynamics;
cost = @cost_function;
options = optimoptions('fmincon','Algorithm','interior-point', ...
    'HessianApproximation','lbfgs', ...
    'SubproblemAlgorithm','cg', ...
    'ScaleProblem',true, ...
    'MaxIterations',150,'OptimalityTolerance',1e-4,'ConstraintTolerance',1e-4, ...
    'Display', 'iter');
options.MaxFunctionEvaluations = 200000;

opts = optimset('TolX',1e-6,'Display','iter','MaxIter',100,'MaxFunEvals',200);
W = round(1.5/dt);
opts = optimset('TolX',1e-4,'TolFun',1e-4,'Display','iter','MaxIter',200,'MaxFunEvals',400);
p0 = [1, 0.0183];                      % [kw (PWM->rotor speed gain), cd]
[p_star, Jmin, exitflag, output] = fminsearch(@(p) cd_cost(p, dt, W), p0, opts);
kw_star = p_star(1);
cd_star = max(p_star(2), 0);
fprintf('kw = %.4f, cd = %.4f, J = %.4f\n', kw_star, cd_star, Jmin);

[~, xw] = cd_cost(p_star, dt, W);

figure(1), hold on;
plot(xw(:,1), xw(:,2), 'r.')
axis equal, legend('Data','Windowed sim')
xpistar = xw;


%% PART TWO - FIT TO BOX DATA

% load boxdrill data
load('processed_data/boxdrill.mat')

% create demo plot
figure(2)
hold on
plot(poseData(:,2), poseData(:,3), 'LineWidth', 2, 'DisplayName', 'Position data')
axis equal
grid on
title('boxdrill')
xlabel('X [m]'), ylabel('Y [m]')
legend()

t = stateEstData(:,1);
dt = diff(t(1:2));
T = t(end);
dt = 0.02;

% set up data variables
xdata = [stateEstData(:, 2:4)];
thetadata = deg2rad([stateEstData(:,5:7)]);
u = motorData(:, 2:end);
N = size(xdata,1);

%vest = [zeros(1,3); diff(xdata)];
%vest = [gradient(xdata(:,1),dt) gradient(xdata(:,2),dt) gradient(xdata(:,3),dt)];
xs = smoothdata(movmedian(xdata, 5, 1), 1, 'sgolay', 21);
vest = [gradient(xs(:,1),dt) gradient(xs(:,2),dt) gradient(xs(:,3),dt)];
%omegaest = [zeros(1,3); diff(thetadata)];
%omegaest = [gradient(thetadata(:,1),dt) gradient(thetadata(:,2),dt) gradient(thetadata(:,3),dt)];
ths = smoothdata(movmedian(thetadata, 5, 1), 1, 'sgolay', 21);
omegaest = [gradient(ths(:,1),dt) gradient(ths(:,2),dt) gradient(ths(:,3),dt)];

xhat = [xdata, vest, thetadata, omegaest];


% limit data only to active flight
%flightIdx = xdata(:,3)>0.98;
flightIdx = stateEstData(:,1)>7 & stateEstData(:,1) < 27;
xdata = xdata(flightIdx,:);
thetadata = thetadata(flightIdx,:);
thetadata(:,2) = -thetadata(:,2);
vest = vest(flightIdx,:);
omegaest = omegaest(flightIdx,:);
u = u(flightIdx,:);
N = size(xdata,1);
xhat = [xdata vest thetadata omegaest];
t = t(flightIdx);
T = t(end);

% Set up optimization parameters
A = [];
b = [];
Aeq = [];
beq = [];
% we must choose lower bound on cd to be > 0
% lb = -inf*ones(N+1,12);
% lb(N+1, 12) = 0;
lb = [];
ub = [];

% prepare x for passing in
xpi0 = ones(N+1, 6);
xpi0(N+1,:) = [0.0183 zeros(1, 5)];
xpi0(1,:) = xhat(1,1:6);

for j = 2:N
    % stack states, inputs, parameters into vector
    xupvec = [xpi0(j-1,:), xhat(j-1,7:12), u(j-1,:), xpi0(N+1,1)];

    % update only translation dynamics
    xupdate = dt.*dynamics_function(xupvec);
    posupdate = xupdate(1:2);
    velupdate = xupdate(4:6);
    orupdate = xhat(j, 7:9);
    omegaupdate = xhat(j, 10:12);

    % use model dynamics to update xpi0 at next time step
    xpi0(j,:) = [xpi0(j-1, 1:2) + posupdate, xhat(j,3), xpi0(j-1, 4:6) + velupdate];
end

%  settings
nonlcon = @quadcopter_dynamics;
cost = @cost_function;
options = optimoptions('fmincon','Algorithm','interior-point', ...
    'HessianApproximation','lbfgs', ...
    'SubproblemAlgorithm','cg', ...
    'ScaleProblem',true, ...
    'MaxIterations',150,'OptimalityTolerance',1e-4,'ConstraintTolerance',1e-4, ...
    'Display', 'iter');
options.MaxFunctionEvaluations = 200000;

opts = optimset('TolX',1e-6,'Display','iter','MaxIter',100,'MaxFunEvals',200);
%W = round(0.2/dt);
opts = optimset('TolX',1e-4,'TolFun',1e-4,'Display','iter','MaxIter',200,'MaxFunEvals',400);
p0 = [1, 0.0183];                      % [kw (PWM->rotor speed gain), cd]
[p_star, Jmin, exitflag, output] = fminsearch(@(p) cd_cost(p, dt, W), p0, opts);
kw_star = p_star(1);
cd_star = max(p_star(2), 0);
fprintf('kw = %.4f, cd = %.4f, J = %.4f\n', kw_star, cd_star, Jmin);

[~, xw] = cd_cost(p_star, dt, W);

figure(2), hold on;
plot(xw(:,1), xw(:,2), 'r.')
axis equal, legend('Data','Windowed sim')
xpistar = xw;


%% PART THREE - FIT TO SINE WAVE

% load sinewave data
load('processed_data/sinewave.mat')

% create demo plot
figure(3)
hold on
plot(poseData(:,2), poseData(:,3), 'LineWidth', 2, 'DisplayName', 'Position data')
axis equal
grid on
title('sinewave')
xlabel('X [m]'), ylabel('Y [m]')
legend()

t = stateEstData(:,1);
dt = diff(t(1:2));
T = t(end);
dt = 0.02;

% set up data variables
xdata = [stateEstData(:, 2:4)];
thetadata = deg2rad([stateEstData(:,5:7)]);
u = motorData(:, 2:end);
N = size(xdata,1);

%vest = [zeros(1,3); diff(xdata)];
%vest = [gradient(xdata(:,1),dt) gradient(xdata(:,2),dt) gradient(xdata(:,3),dt)];
xs = smoothdata(movmedian(xdata, 5, 1), 1, 'sgolay', 21);
vest = [gradient(xs(:,1),dt) gradient(xs(:,2),dt) gradient(xs(:,3),dt)];
%omegaest = [zeros(1,3); diff(thetadata)];
%omegaest = [gradient(thetadata(:,1),dt) gradient(thetadata(:,2),dt) gradient(thetadata(:,3),dt)];
ths = smoothdata(movmedian(thetadata, 5, 1), 1, 'sgolay', 21);
omegaest = [gradient(ths(:,1),dt) gradient(ths(:,2),dt) gradient(ths(:,3),dt)];

xhat = [xdata, vest, thetadata, omegaest];


% limit data only to active flight
%flightIdx = xdata(:,3)>0.98;
flightIdx = stateEstData(:,1)>12 & stateEstData(:,1) < 24;
xdata = xdata(flightIdx,:);
thetadata = thetadata(flightIdx,:);
thetadata(:,2) = -thetadata(:,2);
vest = vest(flightIdx,:);
omegaest = omegaest(flightIdx,:);
u = u(flightIdx,:);
N = size(xdata,1);
xhat = [xdata vest thetadata omegaest];
t = t(flightIdx);
T = t(end);

% Set up optimization parameters
A = [];
b = [];
Aeq = [];
beq = [];
% we must choose lower bound on cd to be > 0
% lb = -inf*ones(N+1,12);
% lb(N+1, 12) = 0;
lb = [];
ub = [];

% prepare x for passing in
xpi0 = ones(N+1, 6);
xpi0(N+1,:) = [0.0183 zeros(1, 5)];
xpi0(1,:) = xhat(1,1:6);

for j = 2:N
    % stack states, inputs, parameters into vector
    xupvec = [xpi0(j-1,:), xhat(j-1,7:12), u(j-1,:), xpi0(N+1,1)];

    % update only translation dynamics
    xupdate = dt.*dynamics_function(xupvec);
    posupdate = xupdate(1:2);
    velupdate = xupdate(4:6);
    orupdate = xhat(j, 7:9);
    omegaupdate = xhat(j, 10:12);

    % use model dynamics to update xpi0 at next time step
    xpi0(j,:) = [xpi0(j-1, 1:2) + posupdate, xhat(j,3), xpi0(j-1, 4:6) + velupdate];
end

% settings
nonlcon = @quadcopter_dynamics;
cost = @cost_function;
options = optimoptions('fmincon','Algorithm','interior-point', ...
    'HessianApproximation','lbfgs', ...
    'SubproblemAlgorithm','cg', ...
    'ScaleProblem',true, ...
    'MaxIterations',150,'OptimalityTolerance',1e-4,'ConstraintTolerance',1e-4, ...
    'Display', 'iter');
options.MaxFunctionEvaluations = 200000;

opts = optimset('TolX',1e-6,'Display','iter','MaxIter',100,'MaxFunEvals',200);
%W = round(0.2/dt);
opts = optimset('TolX',1e-4,'TolFun',1e-4,'Display','iter','MaxIter',200,'MaxFunEvals',400);
p0 = [1, 0.0183];                      % [kw (PWM->rotor speed gain), cd]
[p_star, Jmin, exitflag, output] = fminsearch(@(p) cd_cost(p, dt, W), p0, opts);
kw_star = p_star(1);
cd_star = max(p_star(2), 0);
fprintf('kw = %.4f, cd = %.4f, J = %.4f\n', kw_star, cd_star, Jmin);

[~, xw] = cd_cost(p_star, dt, W);

figure(3), hold on;
plot(xw(:,1), xw(:,2), 'r.')
axis equal, legend('Data','Windowed sim')
xpistar = xw;

