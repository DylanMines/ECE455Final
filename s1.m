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
threat_gps = mins + (maxs - mins) .* rand(1, 3)

ax = show(tank.BodyTree, q);
hold(ax, 'on');
plot3(ax, threat_gps(1), threat_gps(2), threat_gps(3), 'r.', 'MarkerSize', 30);
axis(ax, [-11 11 -11 11 0 11]);

log = tank.defeat(threat_gps);
q(2:3) = log(2)
show(tank.BodyTree, q, 'Parent', ax);

[tip, ray_end] = log(4);
plot3(ax, ...
    [tip(1), ray_end(1)], ...
    [tip(2), ray_end(2)], ...
    [tip(3), ray_end(3)], ...
    'r-', 'LineWidth', 2);
