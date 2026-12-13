dt = 0.02;  W = round(1/dt);
trials(1) = load_trial('processed_data/figure8.mat',   8, 20.16, dt);
trials(2) = load_trial('processed_data/boxdrill.mat',  7, 27, dt);   
trials(3) = load_trial('processed_data/sinewave.mat',  12, 24, dt);   

opts = optimset('TolX',1e-4,'TolFun',1e-4,'Display','iter','MaxIter',200,'MaxFunEvals',400);
p0 = [1, 0.0183];
[p_star, Jmin] = fminsearch(@(p) total_cost(p, trials, dt, W), p0, opts);
fprintf('kw = %.4f, cd = %.4f, J = %.4f\n', p_star(1), max(p_star(2),0), Jmin);

names = {'figure8','boxdrill','sinewave'};
for k = 1:3
    [~, xw] = cd_cost(p_star, trials(k), dt, W);
    figure(k), hold on
    plot(trials(k).xhat(:,1), trials(k).xhat(:,2), 'b', xw(:,1), xw(:,2), 'r.')
    axis equal, grid on, title(names{k}), legend('Data','Windowed sim')
end

function T = load_trial(file, tmin, tmax, dt)
    S = load(file);
    d = S.stateEstData;  m = S.motorData;
    t = d(:,1);
    idx = t > tmin & t < tmax;
    xdata = d(idx,2:4);
    th = deg2rad(d(idx,5:7));
    th(:,2) = -th(:,2);
    xs  = smoothdata(movmedian(xdata,5,1),1,'sgolay',21);
    ths = smoothdata(movmedian(th,5,1),1,'sgolay',21);
    vest = gradient(xs.',dt).';
    omegaest = gradient(ths.',dt).';
    T.xhat = [xdata vest th omegaest];
    T.u = m(idx,2:end);
    T.t = t(idx);
end

function J = total_cost(p, trials, dt, W)
    J = 0;
    for k = 1:numel(trials)
        Jk = cd_cost(p, trials(k), dt, W);
        J = J + Jk / size(trials(k).xhat,1);   % normalize so no trial dominates by length
    end
end

function [J, xw] = cd_cost(p, T, dt, W)
    xhat = T.xhat;  u = T.u;
    kw = p(1);
    cd = max(p(2), 0);
    N  = size(xhat,1);
    xw = nan(N,6);
    J  = 0;
    Q = diag([10, 10, 1, 10, 10, 1]);
    for s = 1:W:N-W
        x = xhat(s,1:6);
        xw(s,:) = x;
        for j = s+1:s+W
            xup = [x, xhat(j-1,7:12), kw*u(j-1,:), cd];
            xd  = dynamics_function(xup);
            x = [x(1:2)+dt*x(4:5), xhat(j,3), x(4:5)+dt*xd(4:5), xhat(j,6)];
            xw(j,:) = x;
            e = x(1:6) - xhat(j,1:6);
            J = J + e*Q*e.';
        end
    end
end