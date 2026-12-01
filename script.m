tank4 = Tank(4);
q = [0;0;0;0;0];
figure(1)
for t = 0: 200
    q(1) = q(1) + 0.01;
    show(tank4.BodyTree, q, FastUpdate=true, PreservePlot=false);
    drawnow;
    pause(0.001)
end
for t = 0: 200
    q(1) = q(1) - 0.01;
    show(tank4.BodyTree, q);
    drawnow;
    pause(0.001)
end
%show(tank4.BodyTree, q)
tform = getFrameTransform(tank4, 'turret');