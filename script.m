tank4 = Tank(4);
q = [0;0;0;0;0];
figure(1)
for t = 0: 200
    q(1) = q(1) + 0.01;
    q(2) = q(2) - 0.04;
    q(3) = q(3) + 0.08;
    show(tank4.BodyTree, q, FastUpdate=true, PreservePlot=false);
    drawnow;
    pause(0.001)
end
for t = 0: 200
    q(1) = q(1) - 0.01;
    q(2) = q(2) + 0.04;
    q(3) = q(3) + 0.08;
    show(tank4.BodyTree, q);
    drawnow;
    pause(0.001)
end
%show(tank4.BodyTree, q)
tform = getFrameTransform(tank4, 'turret');

% tank4 = Tank(4);
% show(tank4.BodyTree)
% tform = getFrameTransform(tank4, 'turret')

tank = Tank(1)
threat_gps = [10, 2, 3]
tank.thowaway_example_1(threat_gps);

%Question should we instead do something like target is xyz from CM mount frame, then give the 2 Q values to gimble slew the CM to point at target? - Wesley
