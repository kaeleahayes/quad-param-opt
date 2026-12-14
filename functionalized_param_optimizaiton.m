function [cd_avg, kw_avg] = functionalized_param_optimizaiton(time_length)

%% PART ONE - FIT TO FIGURE 8 DATA

global xhat; global u;

% load figure8 data
load('processed_data/figure8.mat')

t = stateEstData(:,1);
dt = diff(t(1:2));
T = t(end);

% set up data variables
xdata = [stateEstData(:, 2:4)];
thetadata = deg2rad([stateEstData(:,5:7)]);
u = motorData(:, 2:end);
N = size(xdata,1);

% smooth out velocity and angular velocity data
xs = smoothdata(movmedian(xdata, 5, 1), 1, 'sgolay', 21);
vest = [gradient(xs(:,1),dt) gradient(xs(:,2),dt) gradient(xs(:,3),dt)];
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

% prepare x for passing in, only index translational states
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

% Set up optimization options
opts = optimset('TolX',1e-6,'Display','off','MaxIter',100,'MaxFunEvals',200);
W = round(time_length/dt);
p0 = [1, 0.0183];                     
[p_star, Jmin, exitflag, output] = fminsearch(@(p) cd_cost(p, dt, W), p0, opts);
kw_star = p_star(1);
cd_star = max(p_star(2), 0);

[~, xw] = cd_cost(p_star, dt, W);

cd1 = cd_star;
kw1 = kw_star;

%% PART TWO - FIT TO BOX DATA

% load boxdrill data
load('processed_data/boxdrill.mat')

t = stateEstData(:,1);
dt = diff(t(1:2));
T = t(end);

% set up data variables
xdata = [stateEstData(:, 2:4)];
thetadata = deg2rad([stateEstData(:,5:7)]);
u = motorData(:, 2:end);
N = size(xdata,1);

% smooth out data
xs = smoothdata(movmedian(xdata, 5, 1), 1, 'sgolay', 21);
vest = [gradient(xs(:,1),dt) gradient(xs(:,2),dt) gradient(xs(:,3),dt)];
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

% prepare x for passing in, only use translational states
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
opts = optimset('TolX',1e-6,'Display','off','MaxIter',100,'MaxFunEvals',200);
p0 = [1, 0.0183];                     
[p_star, Jmin, exitflag, output] = fminsearch(@(p) cd_cost(p, dt, W), p0, opts);
kw_star = p_star(1);
cd_star = max(p_star(2), 0);

[~, xw] = cd_cost(p_star, dt, W);

cd2 = cd_star;
kw2 = kw_star;

%% PART THREE - FIT TO SINE WAVE

% load sinewave data
load('processed_data/sinewave.mat')

t = stateEstData(:,1);
dt = diff(t(1:2));
T = t(end);
dt = 0.02;

% set up data variables
xdata = [stateEstData(:, 2:4)];
thetadata = deg2rad([stateEstData(:,5:7)]);
u = motorData(:, 2:end);
N = size(xdata,1);

% smooth data
xs = smoothdata(movmedian(xdata, 5, 1), 1, 'sgolay', 21);
vest = [gradient(xs(:,1),dt) gradient(xs(:,2),dt) gradient(xs(:,3),dt)];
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

% prepare x for passing in, use only translational states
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
opts = optimset('TolX',1e-6,'Display','off','MaxIter',100,'MaxFunEvals',200);
p0 = [1, 0.0183];                    
[p_star, Jmin, exitflag, output] = fminsearch(@(p) cd_cost(p, dt, W), p0, opts);
kw_star = p_star(1);
cd_star = max(p_star(2), 0);

[~, xw] = cd_cost(p_star, dt, W);


cd3 = cd_star;
kw3 = kw_star;


cd_avg = mean([cd1, cd2, cd3]);
kw_avg = mean([kw1, kw2, kw3]);
end

