%% Scenario 1
% 1 sensor
% Fix tank Config
% Stationary tank.
clear
tank = Tank(1)
q = [0;0;0;0;0];
figure(1)
clf

mins = [-10, -10, 0];
maxs = [ 10, 10, 10];
treat_gps = mins + (maxs - mins) .* rand(1, 3)

ax = show(tank.BodyTree, q);
hold(ax, 'on');
plot3(ax, treat_gps(1), treat_gps(2), treat_gps(3), 'r.', 'MarkerSize', 30);
axis(ax, [-11 11 -11 11 0 11]);
