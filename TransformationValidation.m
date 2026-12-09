% ECE 455 - Independent robotic transformation validation
% Babatope Ayeni
clear; clc; close all;
angles = 0:360;
errors = zeros(numel(angles),4);
p = [2;3;4;1];
d = [1;2;3];
for i = 1:numel(angles)
    c = cosd(angles(i)); s = sind(angles(i));
    R = [c -s 0; s c 0; 0 0 1];
    T = [R d; 0 0 0 1];
    Tinv = [R' -R'*d; 0 0 0 1];
    recovered = Tinv*(T*p);
    errors(i,:) = [norm(R'*R-eye(3),'fro'), abs(det(R)-1), ...
        norm(T*Tinv-eye(4),'fro'), norm(recovered(1:3)-p(1:3))];
end
names = {'Rotation orthogonality','Determinant','Inverse consistency','Point reconstruction'};
fprintf('Number of test cases: %d\n',numel(angles));
for k = 1:4
    fprintf('%s: max = %.6e, RMS = %.6e\n',names{k},max(errors(:,k)),sqrt(mean(errors(:,k).^2)));
end
figure('Color','w');
for k = 1:4
    subplot(2,2,k);
    plot(angles,errors(:,k),'LineWidth',1.2);
    xlabel('Rotation angle (degrees)'); ylabel('Absolute error');
    title(names{k}); grid on;
end
sgtitle('Independent robotic transformation validation');
exportgraphics(gcf,'ValidationResults.png','Resolution',300);
results = array2table([angles(:),errors],'VariableNames', ...
    {'Angle_deg','OrthogonalityError','DeterminantError','InverseError','ReconstructionError'});
writetable(results,'ValidationResults.csv');
