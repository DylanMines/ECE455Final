cm = CM(1, 0.5);
threat_mount = [4, 2, 3];
q = cm.get_targeting(threat_mount);
% cm.set_pos(q(1), q(2));   % configure the gimbal to the solution

[tip, ray_end] = cm.get_ray(q, threat_mount);

%plot
figure;
%show cm
fax = show(cm.BodyTree, q);
hold(fax, 'on');

%show threat
plot3(fax, threat_mount(1), threat_mount(2), threat_mount(3), ...
    'ro', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
text(fax, threat_mount(1), threat_mount(2), threat_mount(3), ' Threat');

%show boresight ray
plot3(fax, ...
    [tip(1), ray_end(1)], ...
    [tip(2), ray_end(2)], ...
    [tip(3), ray_end(3)], ...
    'r-', 'LineWidth', 2);

axis(fax, 'equal');
axis(fax, 'padded');
grid(fax, 'on');
hold(fax, 'off');

%% ================

cm = cm.set_pos(0,0);

report_times = (0:0.5:40).';
%static threat
threat_reprts = ones(numel(report_times),1) * threat_mount;

%shot across y
% threat_reprts = [ ...
%     10*ones(numel(report_times), 1), ...
%     linspace(-10, 10, numel(report_times)).', ...
%      3*ones(numel(report_times), 1) ];

t_step = 0.1;
[t, q, qdot] = cm.sim_tracking(report_times, threat_reprts, t_step);

figure(2)
for k = 1:length(t)
    fax = show(cm.BodyTree,q(:,k));
    plot3(fax, threat_mount(1), threat_mount(2), threat_mount(3), ...
        'ro', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
    text(fax, threat_mount(1), threat_mount(2), threat_mount(3), ' Threat');
    %show ray
    [tip, ray_end] = cm.get_ray(q(:,k), threat_mount);
    plot3(fax, ...
        [tip(1), ray_end(1)], ...
        [tip(2), ray_end(2)], ...
        [tip(3), ray_end(3)], ...
        'r-', 'LineWidth', 2);
    axis(fax, 'equal');
    axis(fax, 'padded');
    grid(fax, 'on');
    hold(fax, 'off');
    drawnow
end

figure(3)
subplot(2,1,1)
plot(t,q,'linewidth',2)
legend('$q_1$', '$q_2$', '$q_3$', 'interpreter', 'latex')
subplot(2,1,2)
plot(t,qdot,'linewidth',2)
xlabel('$t$', 'Interpreter','latex')
legend('$\dot{q}_1$', '$\dot{q}_2$', '$\dot{q}_3$', 'interpreter', 'latex')
