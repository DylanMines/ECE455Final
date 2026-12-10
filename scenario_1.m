scn1 = Tank(0.4, 0.4, 1, true);
rng(13);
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

target = [-5.5540, -5.2492, 8.2428]; %input custom value here if you want

[threat_report, sensors] = scn1.get_threat_report(target); 
fprintf("%s spotted threat @[%.3f, %.3f, %.3f] in TURRET Frame\n", ...
    sensors(1), threat_report);
cm1 = scn1.CMs{1};

report_times = (0:0.5:40).';

%static threat
threat_reprts = ones(numel(report_times),1) * threat_report;

t_step = 0.1;
[t, q, qdot] = cm1.sim_tracking(report_times, threat_reprts, t_step);

%Draw stationary stuff, hull and target, etc.
figure(1); clf
ax = axes; 
config = homeConfiguration(scn1.BodyTree);

show(scn1.BodyTree, config, 'Parent', ax, 'PreservePlot', false);
hold(ax, 'on');
plot3(ax, target(1), target(2), target(3), ...
    'ro', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
text(ax, target(1), target(2), target(3), ' Threat');

rayLine = plot3(ax, nan, nan, nan, 'r-', 'LineWidth', 2);

axis(ax, 'equal');
%Limits for target generation, uncomment if you want bigger, stationary
%grid
%xlim(ax, [-10 10]); ylim(ax, [-10 10]); zlim(ax, [0 10]);
grid(ax, 'on');

plotter = Plotter(length(t));

for k = 1:length(t)
    config(end-1:end) = q(:,k);
    to_base = getTransform(scn1.BodyTree, config, 'turret', 'base');
    show(scn1.BodyTree, config, 'Parent', ax, ...
        'PreservePlot', false, 'FastUpdate', true);

    [tip, ray_end] = cm1.get_ray(q(:,k), threat_report);
    %Convert to base frame, get_ray returns info in turret frame
    tip = hom2cart((to_base * cart2hom(tip)')');
    ray_end = hom2cart((to_base * cart2hom(ray_end)')');
    disp(norm(ray_end - target))
    plotter.recordDistance(norm(ray_end - target), 1, k)

    set(rayLine, ...
        'XData', [tip(1) ray_end(1)], ...
        'YData', [tip(2) ray_end(2)], ...
        'ZData', [tip(3) ray_end(3)]);
    
    drawnow limitrate
    pause(0.01)
end
plotter.plotResults(t, q, qdot, t_step)


%%TODO: fig that is zoom in of moving CM
%%TODO: Hw9 style q and qdot plots + aim error plot
%%TODO: randomize tank and threat
