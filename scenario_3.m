scn3 = Tank(0.4, 0.4, 4, false);
rng(57);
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

[threat_report, sensors_idx] = scn3.get_threat_report(target); 

if isempty(sensors_idx)
    active = {scn3.CMs{1}};
else
    available = scn3.can_intercept(threat_report);
    active = scn3.CMs(available);
    if isempty(active)
        error('No available countermeasure can intercept the target.');
    end
end

%static threat
report_times = (0:0.5:40).';
threat_reprts = ones(numel(report_times),1) * threat_report;
t_step = 0.1;

n = numel(active);
q = cell(1,n);

for i = 1:n
    [t, q{i}, ~] = active{i}.sim_tracking(report_times, threat_reprts, t_step);
end

%Draw stationary stuff, hull and target, etc.
figure(2); clf
ax = axes; 
config = homeConfiguration(scn3.BodyTree);

%joints for each CM so theres no mismatches later
joint_names = {};
for i = 1:numel(scn3.BodyTree.Bodies)
    joint = scn3.BodyTree.Bodies{i}.Joint;
    if ~strcmp(joint.Type, 'fixed')
        joint_names{end+1} = joint.Name;
    end
end
idx = cell(1,n);
for i = 1:n
    idx{i} = [find(strcmp(joint_names, ['yawJoint', active{i}.tag])), ...
              find(strcmp(joint_names, ['pitchJoint', active{i}.tag]))];
end

show(scn3.BodyTree, config, 'Parent', ax, 'PreservePlot', false);
hold(ax, 'on');
plot3(ax, target(1), target(2), target(3), ...
    'ro', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
text(ax, target(1), target(2), target(3), ' Threat');

vertices = [ 5  0  0;
             0  5  0;
            -5  0  0;
             0 -5  0;
             0  0  5];

to_base = getTransform(scn3.BodyTree, config, 'turret', 'base');
zone_to_base = to_base;
zone_to_base(3,4) = 0;
vertices_base = hom2cart((zone_to_base * cart2hom(vertices)')');
zone1 = patch(ax, 'Vertices', vertices_base, 'Faces', [1 2 5; 1 4 5], ...
    'FaceColor', [0 1 1], 'FaceAlpha', 0.3);
zone2 = patch(ax, 'Vertices', vertices_base, 'Faces', [3 2 5; 3 4 5], ...
    'FaceColor', [1 0 1], 'FaceAlpha', 0.3);

axis(ax, 'equal');
%Limits for target generation, uncomment if you want bigger, stationary
%grid
%xlim(ax, [-10 10]); ylim(ax, [-10 10]); zlim(ax, [0 10]);
grid(ax, 'on');

rayLines = gobjects(1,n);
for i = 1:n, rayLines(i) = plot3(ax,nan,nan,nan,'r-','LineWidth',2); end

for k = 1:numel(t)
    for i = 1:n
        config(idx{i}) = q{i}(:,k);
    end
    to_base = getTransform(scn3.BodyTree, config, 'turret', 'base');
    show(scn3.BodyTree, config, 'Parent', ax, 'PreservePlot', false, 'FastUpdate', true);
    zone_to_base = to_base;
    zone_to_base(3,4) = 0;
    vertices_base = hom2cart((zone_to_base * cart2hom(vertices)')');
    set(zone1, 'Vertices', vertices_base);
    set(zone2, 'Vertices', vertices_base);
    for i = 1:n
        [tip, ray_end] = active{i}.get_ray(q{i}(:,k), threat_report);
        tip = hom2cart((to_base * cart2hom(tip)')');
        ray_end = hom2cart((to_base * cart2hom(ray_end)')');
        set(rayLines(i), 'XData',[tip(1) ray_end(1)], 'YData',[tip(2) ray_end(2)], 'ZData',[tip(3) ray_end(3)]);
    end
    drawnow limitrate
    pause(0.01)
end
