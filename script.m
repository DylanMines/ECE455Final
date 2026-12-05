tanktest = Tank(0.4, 0.4, 1);
q = [0;0;0;0;0];
figure(1)
for t = 0: 200
    q(1) = q(1) + 0.01;
    q(2) = q(2) + 0.01;
    q(3) = q(3) + 0.01;
    show(tanktest.BodyTree, q, FastUpdate=true, PreservePlot=false);
    drawnow;
    pause(0.001)
end
for t = 0: 200
    q(1) = q(1) - 0.01;
    q(2) = q(2) - 0.01;
    q(3) = q(3) - 0.01;
    show(tanktest.BodyTree, q);
    drawnow;
    pause(0.001)
end

%Question should we instead do something like target is xyz from CM mount frame, then give the 2 Q values to gimble slew the CM to point at target? - Wesley
