scn4 = Tank(0.4, 0.4, 4, false);
%Correct runs:1 4 6 7 9 13 16 17
%ODE stuck: 8
%odd fails: 2 3 5 10 11 12 15 19 20
% Top Attack: 14 18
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

target = [x y z]; %input custom value here if you want
target_end = [0,0,0]; %end at tank
    % but could be fun to do a cross shot and watch the hand off??
report_times = (0:0.5:40).';
N = numel(report_times);
alpha = linspace(0, 1, N).';
moving = target + alpha * (target_end - target);

%%spawn tank
figure(2); clf
ax = axes; 
config = homeConfiguration(scn4.BodyTree);

show(scn4.BodyTree, config, 'Parent', ax, 'PreservePlot', false);
dPlot = 2;
hold(ax, 'on');
scn4.drawSensors(ax, moving(1,:), dPlot);
threatMark = plot3(ax, moving(1,1), moving(1,2), moving(1,3), ...
    'ro', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
threatLabel = text(ax, moving(1,1), moving(1,2), moving(1,3), ' Threat');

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
zlim(ax, [0, Inf]);

drawnow; % flush tank + start threat before TR generation and the sims

%% Generate all threat reports (TURRET FRAME)
threat_reports = NaN(N,3);
sensor_spots = cell(N,1); % entry i = indices of sensors that saw threat i (variable length)
for i = 1:N
    fprintf("=%d==================\n",i);
    [threat_reports(i,:), spots_i] = scn4.get_threat_report(moving(i,:));
    sensor_spots{i} = spots_i;
end

%% Trim list for both CM based on lock outs

cm1_TRs = NaN(N,3);
cm2_TRs = NaN(N,3);
for i = 1:N
    available = scn4.can_intercept(threat_reports(i,:));
    if available(1)
        cm1_TRs(i,:) = threat_reports(i,:);
    end
    if available(2)
        cm2_TRs(i,:) = threat_reports(i,:);
    end
end

%% Run the control loop for both CMS
t_step = 0.1;
fprintf("Sim CM 1\n");
[t_cm1, q_cm1, qdot_cm1] = scn4.CMs{1}.sim_tracking(report_times, cm1_TRs, t_step);
cm1_log = {t_cm1, q_cm1, qdot_cm1};
fprintf("Sim CM 2\n");
[t_cm2, q_cm2, qdot_cm2] = scn4.CMs{2}.sim_tracking(report_times, cm2_TRs, t_step);
cm2_log = {t_cm2, q_cm2, qdot_cm2};

%% sim replay loop
hold(ax, 'on');
rayLine1 = plot3(ax, NaN, NaN, NaN, 'r-', 'LineWidth', 2);
rayLine2 = plot3(ax, NaN, NaN, NaN, 'b-', 'LineWidth', 2);

distanceFromTarget1 = NaN(length(t), 3);
distanceFromTarget2 = NaN(length(t), 3);
% config layout: [turret, cm1 yaw, cm1 pitch, cm2 yaw, cm2 pitch]
for i = 1:length(t_cm1)
    tq = t_cm1(i);
    threat_gps_now = interp1(report_times, moving, tq, 'linear', 'extrap');
    cm1_TR_now = interp1(report_times, cm1_TRs, tq, 'linear', 'extrap');
    cm2_TR_now = interp1(report_times, cm2_TRs, tq, 'linear', 'extrap');

    %% update CM config
    config(2:3) = q_cm1(:,i);
    config(4:5) = q_cm2(:,i);
    show(scn4.BodyTree, config, 'Parent', ax, ...
        'PreservePlot', false, 'FastUpdate', true);

    %% draw threat
    set(threatMark, 'XData', threat_gps_now(1), ...
        'YData', threat_gps_now(2), 'ZData', threat_gps_now(3));
    set(threatLabel, 'Position', threat_gps_now);

    %% scan
    scn4.drawSensors(ax, threat_gps_now, dPlot);

    %% active CM(s) draw ray
    if ~any(isnan(cm1_TR_now))
        [tip, ray_end] = ray_draw_helper(scn4, scn4.CMs{1}, config, q_cm1(:,i), cm1_TR_now);
         distanceFromTarget1(i, :) = norm(ray_end - threat_gps_now);
        set(rayLine1, 'XData', [tip(1) ray_end(1)], ...
            'YData', [tip(2) ray_end(2)], 'ZData', [tip(3) ray_end(3)]);
    else
        %distanceFromTarget1(i, :) = -1;
        set(rayLine1, 'XData', [NaN NaN], 'YData', [NaN NaN], 'ZData', [NaN NaN]);
    end
    if ~any(isnan(cm2_TR_now))
        [tip, ray_end] = ray_draw_helper(scn4, scn4.CMs{2}, config, q_cm2(:,i), cm2_TR_now);
         distanceFromTarget2(i, :) = norm(ray_end - threat_gps_now);
        set(rayLine2, 'XData', [tip(1) ray_end(1)], ...
            'YData', [tip(2) ray_end(2)], 'ZData', [tip(3) ray_end(3)]);
    else
        %distanceFromTarget2(i, :) = -1;
        set(rayLine2, 'XData', [NaN NaN], 'YData', [NaN NaN], 'ZData', [NaN NaN]);
    end

    drawnow limitrate
    pause(0.01)
end

figure(3)
subplot(2, 1, 1)
plot(t*t_step, distanceFromTarget1, 'linewidth', 2)
xlabel('$t$', 'Interpreter','latex')
ylabel('$distanceFromTarget$', 'Interpreter','latex')

subplot(2, 1, 2)
plot(t*t_step, distanceFromTarget2, 'linewidth', 2)
xlabel('$t$', 'Interpreter','latex')
ylabel('$distanceFromTarget$', 'Interpreter','latex')

function [tip, ray_end] = ray_draw_helper(tank, cm, config, qcol, TRrow)
    to_base = getTransform(tank.BodyTree, config, 'turret', 'base');
    [tip, ray_end] = cm.get_ray(qcol, TRrow);
    tip = hom2cart((to_base * cart2hom(tip)')');
    ray_end = hom2cart((to_base * cart2hom(ray_end)')');
end


