cm = CM(1, 0.5);
threat_mount = [10, 2, 3];
q = cm.get_targeting(threat_mount);
cm.set_pos(q(1), q(2));   % configure the gimbal to the solution

% forward kinematics to get tip
% TODO make this a cm func
T = getTransform(cm.BodyTree, q, 'launcher', 'mount_base');
tip = T(1:3, 4)';
aim = (T(1:3, 1:3) * [0; 0; 1])'; %tube faces Z

%use norm to get line lenght and scale past targ
ray_len = 1.1 * norm(threat_mount - tip);
ray_end = tip + aim * ray_len; %lin scale aim by len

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
