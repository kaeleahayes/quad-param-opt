clc, clear, close all

%% PART ONE - FIT TO FIGURE 8 DATA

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

% set up data variables
xdata = [stateEstData(:, 2:4)];
thetadata = [stateEstData(:,5:7)];
u = motorData(:, 2:end);
N = size(xdata,1);
xhat = [xdata zeros(N,3) thetadata zeros(N,3)];
t = stateEstData(:,1);
dt = diff(t(1:2));
T = t(end);

% Set up optimization parameters
A = [];
b = [];
Aeq = [];
beq = [];
lb = [];
ub = [];

% prepare x for passing in
xpi0 = ones(N+1, 12);
xpi0(N+1,:) = [0.0183 zeros(1, 11)];
xpi0(1,:) = xhat(1,:);

for j = 2:N
    if j == 226
        []
    end
    % stack states, inputs, parameters into vector
    xupvec = [xpi0(j-1,:), u(j-1,:), xpi0(N+1,1)]
    % use model dynamics to update xpi0 at next time step
    xpi0(j,:) = xpi0(j-1,1:12) + (dt.*dynamics_function(xupvec));
end

% fmincon settings
nonlcon = @quadcopter_dynamics;
cost = @cost_function;
options = optimoptions(@fmincon,'Algorithm','sqp','MaxIterations',1500);
options.MaxFunctionEvaluations = 200000;

% call fmincon
xpistar = fmincon(cost, xpi0, A, b, Aeq, beq, lb, ub, nonlcon, options);

% plot final trajectory
figure(1)
hold on
plot(xpistar(:,1), xpistar(:,2), 'LineWidth', 2, 'DisplayName', 'Optimized trajectory')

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

% fmincon call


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

% fmincon call

