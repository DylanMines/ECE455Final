%Change to 4 sensors whenever merged
% done - Dylan
scn3 = Tank(0.4, 0.4, 4, false);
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

[threat_report, sensors_idx] = scn3.get_threat_report(target); 

if ~isempty(sensors_idx)
    %Choose CM based on target position
    available = scn3.can_intercept(target);
    if available(1) && ~available(2)
        cm = scn3.CMs{1};
    elseif ~available(1) && available(2)
        cm = scn3.CMs{2};
    elseif available(1) && available(2)
        turret_hull_hom = getTransform(scn3.BodyTree, homeConfiguration(scn3.BodyTree), 'turret', 'base');
        target_hull = turret_hull_hom * cart2hom(threat_report)';
        if target_hull(1) >=0
            cm = scn3.CMs{1};
        else
            cm = scn3.CMs{2};
        end
    else
        error('No available countermeasure can intercept the target.');
    end
else
    cm = scn3.CMs{1};
end

report_times = (0:0.5:40).';

%static threat
threat_reprts = ones(numel(report_times),1) * threat_report;

t_step = 0.1;
[t, q, qdot] = cm.sim_tracking(report_times, threat_reprts, t_step);

%Draw stationary stuff, hull and target, etc.
figure(2); clf
ax = axes; 
config = homeConfiguration(scn3.BodyTree);
dPlot = 2;
scn3.drawSensors(ax, target, dPlot);

show(scn3.BodyTree, config, 'Parent', ax, 'PreservePlot', false);
hold(ax, 'on');
plot3(ax, target(1), target(2), target(3), ...
    'ro', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
text(ax, target(1), target(2), target(3), ' Threat');

rayLine = plot3(ax, nan, nan, nan, 'r-', 'LineWidth', 2);

[planeY, planeZ] = meshgrid([-10 10], [0 10]);
vertices = [ 5  0  0;
             0  5  0;
            -5  0  0;
             0 -5  0;
             0  0  5];

patch(ax, 'Vertices', vertices, 'Faces', [1 2 5; 1 4 5], ...
    'FaceColor', [0 1 1], 'FaceAlpha', 0.3);
patch(ax, 'Vertices', vertices, 'Faces', [3 2 5; 3 4 5], ...
    'FaceColor', [1 0 1], 'FaceAlpha', 0.3);

axis(ax, 'equal');
%Limits for target generation, uncomment if you want bigger, stationary
%grid
%xlim(ax, [-10 10]); ylim(ax, [-10 10]); zlim(ax, [0 10]);
grid(ax, 'on');

plotter = Plotter(length(t));

for k = 1:length(t)
    config(end-1:end) = q(:,k);
    to_base = getTransform(scn3.BodyTree, config, 'turret', 'base');
    show(scn3.BodyTree, config, 'Parent', ax, ...
        'PreservePlot', false, 'FastUpdate', true);
    % comment to hide sensors
    scn2.drawSensors(ax, target, dPlot);

    [tip, ray_end] = cm.get_ray(q(:,k), threat_report);
    plotter.recordDistance(norm(ray_end - target), 1, k)
    %Convert to base frame, get_ray returns info in turret frame
    tip = hom2cart((to_base * cart2hom(tip)')');
    ray_end = hom2cart((to_base * cart2hom(ray_end)')');
    set(rayLine, ...
        'XData', [tip(1) ray_end(1)], ...
        'YData', [tip(2) ray_end(2)], ...
        'ZData', [tip(3) ray_end(3)]);
    
    drawnow limitrate
    pause(0.01)
end

plotter.plotResults(t, q, qdot, t_step)
