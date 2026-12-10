scn2 = Tank(0.4, 0.4, 4, true);
%rng(21);
%makes random target coords
while true
    x = 20 * rand - 10;
    y = 20 * rand - 10;
    z = 10 * rand;

    point = [x, y, z];
    if x > -10 && y > -10 && z > 0 && norm(point) > 2.5
        break
    end
end

target = [x y z]; %input custom value here if you want

[threat_report, sensors_idx] = scn2.get_threat_report(target); 
cm1 = scn2.CMs{1};

report_times = (0:0.5:40).';

%static threat
threat_reprts = ones(numel(report_times),1) * threat_report;

t_step = 0.1;
[t, q, qdot] = cm1.sim_tracking(report_times, threat_reprts, t_step);

%Draw stationary stuff, hull and target, etc.
figure(1); clf
ax = axes; 
config = homeConfiguration(scn2.BodyTree);

show(scn2.BodyTree, config, 'Parent', ax, 'PreservePlot', false);
hold(ax, 'on');
plot3(ax, target(1), target(2), target(3), ...
    'ro', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
text(ax, target(1), target(2), target(3), ' Threat');

% Sensor dots + FOV (recolored per frame below)
dPlot = 2;
scn2.drawSensors(ax, target, dPlot);

rayLine = plot3(ax, nan, nan, nan, 'r-', 'LineWidth', 2);

axis(ax, 'equal');
zlim(ax, [0, Inf]);
%Limits for target generation, uncomment if you want bigger, stationary
%grid
%xlim(ax, [-10 10]); ylim(ax, [-10 10]); zlim(ax, [0 10]);
grid(ax, 'on');

distanceFromTarget = zeros(length(t), 3);
for k = 1:length(t)
    config(end-1:end) = q(:,k);
    to_base = getTransform(scn2.BodyTree, config, 'turret', 'base');
    show(scn2.BodyTree, config, 'Parent', ax, ...
        'PreservePlot', false, 'FastUpdate', true);
    scn2.drawSensors(ax, target, dPlot);

    [tip, ray_end] = cm1.get_ray(q(:,k), threat_report);
    %Convert to base frame, get_ray returns info in turret frame
        % NaN threat_report gets invisable line?
    tip = hom2cart((to_base * cart2hom(tip)')');
    ray_end = hom2cart((to_base * cart2hom(ray_end)')');
    distanceFromTarget(k, :) = norm(ray_end - target);
    set(rayLine, ...
        'XData', [tip(1) ray_end(1)], ...
        'YData', [tip(2) ray_end(2)], ...
        'ZData', [tip(3) ray_end(3)]);
    
    drawnow limitrate
    pause(0.01)
end

disp("Total time to intercept: ")
disp(length(t)*t_step)
% plot results
figure(2)
subplot(2,1,1)
plot(t,q,'linewidth',2)
legend('$q_1$', '$q_2$', 'interpreter', 'latex')
subplot(2,1,2)
plot(t,qdot,'linewidth',2)
xlabel('$t$', 'Interpreter','latex')
legend('$\dot{q}_1$', '$\dot{q}_2$', 'interpreter', 'latex')

figure(3)
plot(t*t_step, distanceFromTarget, 'linewidth', 2)
legend('$distance$', 'interpreter', 'latex')
xlabel('$t$', 'Interpreter','latex')


%%TODO: fig that is zoom in of moving CM
%%TODO: Hw9 style q and qdot plots + aim error plot
%%TODO: randomize tank and threat
