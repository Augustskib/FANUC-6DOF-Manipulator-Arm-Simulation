function animateCircle(robot, S, Q, P)
% ANIMATECIRCLE  Animates robot drawing circle P using joint path Q.

HomeAngles = deg2rad([0 22.5 -67.5 0 0 0]);   % start pose from Part 1
Workspace  = [-400 1000 -700 700 0 900];      % plot limits (mm)

% Figure with robot at home pose
fig = figure(1); clf(fig);
fig.Name = 'FANUC LR Mate 200iD - Drawing'; fig.NumberTitle = 'off';
robot.plot(HomeAngles, 'workspace', Workspace, 'nowrist', 'noname');
hold on;

% Sphere scaled and moved to its center
[Xs, Ys, Zs] = sphere(40);
surf(S.Radius*Xs + S.SphereCenter(1), ...
    S.Radius*Ys + S.SphereCenter(2), ...
    S.Radius*Zs + S.SphereCenter(3), ...
    'FaceColor', 'cyan', 'FaceAlpha', 0.25, 'EdgeColor', [0.4 0.6 0.7]);

% Planned circle as a thin dashed line
plot3([P(1,:) P(1,1)], [P(2,:) P(2,1)], [P(3,:) P(3,1)], 'k--', 'LineWidth', 1);

axis equal; axis(Workspace); grid on;
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('FANUC LR Mate 200iD'); view(135, 25);
drawnow;

% Smooth move from home pose to the first circle point
Approach = jtraj(HomeAngles, Q(1,:), 40);
for k = 1:size(Approach, 1)
    if ~ishandle(fig), return; end      % stops if window was closed
    robot.animate(Approach(k,:));
    drawnow; pause(0.02);
end

% Go around circle, leaving red pen trace behind the tool
Pc = [P P(:,1)];                        % closes the loop
trace = plot3(NaN, NaN, NaN, 'r-', 'LineWidth', 2.5);
for k = 1:size(Pc, 2)
    if ~ishandle(fig), return; end
    robot.animate(Q(mod(k-1, S.N) + 1, :));
    set(trace, 'XData', Pc(1,1:k), 'YData', Pc(2,1:k), 'ZData', Pc(3,1:k));
    drawnow; pause(0.02);
end
end