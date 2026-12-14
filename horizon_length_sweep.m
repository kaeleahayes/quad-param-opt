horizon_length_vector = 0.1:1:7.5;

cd_vec = nan*ones(length(horizon_length_vector),1);
kw_vec = nan*ones(length(horizon_length_vector),1);

for i = 1:length(horizon_length_vector)
    [cd, kw] = functionalized_param_optimizaiton(horizon_length_vector(i));
    disp(cd); 
    disp(kw);
    cd_vec(i) = cd;
    kw_vec(i) = kw;
end

figure(233)
hold on
plot(horizon_length_vector, cd_vec, '.b', 'MarkerSize', 30)
xlabel('horizon time length [s]')
ylabel('average c_d')

figure(745)
hold on
plot(horizon_length_vector, kw_vec, '.b', 'MarkerSize', 30)
xlabel('horizon time length [s]')
ylabel('average k_w')