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
figure(2); clf
ax = axes; 
config = homeConfiguration(scn2.BodyTree);

show(scn2.BodyTree, config, 'Parent', ax, 'PreservePlot', false);
hold(ax, 'on');
plot3(ax, target(1), target(2), target(3), ...
    'ro', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
text(ax, target(1), target(2), target(3), ' Threat');

% Sensor dots + FOV frustums. Static threat: detected flags set once
% from the initial get_threat_report call above.
sensorPos = zeros(numel(scn2.Sensors), 3);
detectedFlags = false(1, numel(scn2.Sensors));
for i = 1:numel(scn2.Sensors)
    sObj = scn2.Sensors{i};
    sensorPos(i,:) = sObj.getPositionGPS();
end
if ~isempty(sensors_idx)
    detectedFlags(sensors_idx) = true;
end

sensorColors = repmat([0.55 0.55 0.55], numel(scn2.Sensors), 1);
for i = find(detectedFlags)
    sensorColors(i,:) = [0 1 0];
end

sensorDots = scatter3(ax, sensorPos(:,1), sensorPos(:,2), sensorPos(:,3), ...
    90, sensorColors, 'filled', 'MarkerEdgeColor', 'k');

dPlot = 4;
fovFaces = [1 2 3; 1 3 4; 1 4 5; 1 5 2; 2 3 4; 2 4 5];
fovPatches = gobjects(1, numel(scn2.Sensors));
for i = 1:numel(scn2.Sensors)
    sObj = scn2.Sensors{i};
    fovPatches(i) = patch(ax, ...
        'Vertices', sObj.getFOVVerticesWorld(dPlot), ...
        'Faces', fovFaces, ...
        'FaceColor', sensorColors(i,:), 'FaceAlpha', 0.08, ...
        'EdgeColor', sensorColors(i,:), 'EdgeAlpha', 0.45);
end

rayLine = plot3(ax, nan, nan, nan, 'r-', 'LineWidth', 2);

axis(ax, 'equal');
zlim(ax, [0, Inf]);
%Limits for target generation, uncomment if you want bigger, stationary
%grid
%xlim(ax, [-10 10]); ylim(ax, [-10 10]); zlim(ax, [0 10]);
grid(ax, 'on');

for k = 1:length(t)
    config(end-1:end) = q(:,k);
    to_base = getTransform(scn2.BodyTree, config, 'turret', 'base');
    show(scn2.BodyTree, config, 'Parent', ax, ...
        'PreservePlot', false, 'FastUpdate', true);

    [tip, ray_end] = cm1.get_ray(q(:,k), threat_report);
    %Convert to base frame, get_ray returns info in turret frame
        % NaN threat_report gets invisable line?
    tip = hom2cart((to_base * cart2hom(tip)')');
    ray_end = hom2cart((to_base * cart2hom(ray_end)')');
    set(rayLine, ...
        'XData', [tip(1) ray_end(1)], ...
        'YData', [tip(2) ray_end(2)], ...
        'ZData', [tip(3) ray_end(3)]);
    
    drawnow limitrate
    pause(0.01)
end

%%TODO: fig that is zoom in of moving CM
%%TODO: Hw9 style q and qdot plots + aim error plot
%%TODO: randomize tank and threat
