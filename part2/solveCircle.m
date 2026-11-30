function [ok, Q, P, msg] = solveCircle(robot, lat, lon, r, S)

% Plans a circle on sphere and solves IK for the points
ok = false;
Q = [];
P = [];
msg = "";
if lat < -90 || lat > 90
    msg = 'Latitude has to be between -90 and 90 degrees'; return
end
if lon < -180 || lon > 180
    msg = 'Longitude has to be between -180 and 180 deg.'; return
end
if r <= 0 || r >= S.Radius
    msg = sprintf('Radius has to be greater than 0 and less than %g mm.', S.Radius); return
end

% Circle Geometry
% Unit vector from sphere center to circle center
a = [cosd(lat)*cosd(lon); cosd(lat)*sind(lon); sind(lat)];

% Angular radius of the circle as seen from the sphere center
Beta = asind(r / S.Radius);

% Two unit vectors u, v spanning the circle's plane
[~, j] = min(abs(a));          % a least aligned to world axis
E = eye(3);
u = cross(a, E(:,j)); u = u / norm(u);
v = cross(a, u);

% Points on the circle (each column = xyz point on sphere)
theta = linspace(0, 2*pi, S.N+1); theta(end) = [];
P = S.SphereCenter + S.Radius*cosd(Beta)*a + ...
    S.Radius*sind(Beta)*(u*cos(theta) + v*sin(theta));

% Target pen poses: pen z-axis points into the sphere
T = zeros(4, 4, S.N);

for k = 1:S.N
    z = (S.SphereCenter - P(:,k)) / S.Radius;  % inward surface normal
    x = cross(u, z); x = x / norm(x);          % smooth x axis along path
    y = cross(z, x);                           % complete right handed frame
    T(:,:,k) = [x y z P(:,k); 0 0 0 1];
end

% INVERSE KINEMATICS
try
    % try several random starting guesses, keeps the best start positions
    rng(1);                    % same guesses for every run
    Starts = zeros(0, 6);  % one row for each starting pos
    for s = 1:20
        q0 = S.Lim(:,1)' + rand(1,6) .* (S.Lim(:,2) - S.Lim(:,1))';
        [q, ~, exitflag] = robot.ikcon(T(:,:,1), q0);
        if goodSolution(robot, q, exitflag, T(:,:,1))
            if isempty(Starts) || min(max(abs(Starts - q), [], 2)) > deg2rad(10)
                Starts(end+1, :) = q;
            end
        end
    end

    % try to reach first point from the home pose
    qHome = deg2rad([0 22.5 -67.5 0 0 0]);   % home pose from Part 1
    T0 = robot.fkine(qHome);
    if isa(T0, 'SE3'), T0 = T0.T; end
    Tpath = ctraj(T0, T(:,:,1), 60);         % 60 small steps from home to first point
    if isa(Tpath, 'SE3'), Tpath = Tpath.T; end
    q = qHome;
    for k = 2:size(Tpath, 3)
        q = solveNear(robot, Tpath(:,:,k), q, S);
        if isempty(q), break; end            % could not reach this step
    end
    if ~isempty(q)
        Starts = [q; Starts];                % try this posture first
    end

    if isempty(Starts)
        msg = 'No IK solution for the first point of the circle.'; return
    end

    % Loop tries all starting positions kept
    bestReach = 0;  % try each starting posture until one can follow the whole circle
    for s = 1:size(Starts, 1)
        [Qtry, failAt] = followCircle(robot, T, Starts(s,:), S);
        if failAt == 0
            Q = Qtry; break  % full circle solved
        end
        bestReach = max(bestReach, failAt - 1);
    end
    if isempty(Q)
        msg = sprintf('IK could only follow %d of %d points.', bestReach, S.N); return
    end
catch ME
    msg = ['IK error: ' ME.message]; Q = []; return
end

% Validate full trajectory
posErr = zeros(S.N,1); angErr = zeros(S.N,1);
for k = 1:S.N
    F = robot.fkine(Q(k,:));
    if isa(F, 'SE3'), F = F.T; end
    posErr(k) = norm(F(1:3,4) - P(:,k));                          % tip error (mm)
    angErr(k) = acosd(min(1, dot(F(1:3,3), T(1:3,3,k))));         % pen axis error (deg)
end
maxStep = max(max(abs(rad2deg(diff([Q; Q(1,:)])))));             % largest joint jump (deg)
inLimits = all(all(Q >= S.Lim(:,1)' - 1e-6 & Q <= S.Lim(:,2)' + 1e-6));

% Error handling
if max(posErr) > 1
    msg = sprintf('Position error too large (%.2f mm).', max(posErr));
elseif max(angErr) > 0.5
    msg = sprintf('Pen orientation error too large (%.2f deg).', max(angErr));
elseif maxStep > 10
    msg = sprintf('Joint jump too large (%.1f deg), path not smooth.', maxStep);
elseif ~inLimits
    msg = 'Joint limits violated.';
else
    ok = true;
end
end

function [Q, failAt] = followCircle(robot, T, q1, S)
N = size(T, 3);
Q = zeros(N, 6); Q(1,:) = q1; failAt = 0;
for k = 2:N
    q = solveNear(robot, T(:,:,k), Q(k-1,:), S);
    if isempty(q)
        failAt = k; return
    end
    Q(k,:) = q;
end
end

% IK for one point, staying close to the prev posture
% returns empty [] if no good solution found
function q = solveNear(robot, Tk, qPrev, S)
q = [];
for attempt = 1:8
    if attempt == 1
        q0 = qPrev;
    else
        q0 = qPrev + deg2rad(15) * (2*rand(1,6) - 1);
        q0 = min(max(q0, S.Lim(:,1)'), S.Lim(:,2)');
    end
    [qT, ~, exitflag] = robot.ikcon(Tk, q0);
    % accepts only if it reaches target and no joint moves more than 10 deg
    if goodSolution(robot, qT, exitflag, Tk) && max(abs(qT - qPrev)) < deg2rad(10)
        q = qT; return
    end
end
end

function good = goodSolution(robot, q, exitflag, Tk)
good = false;
if exitflag <= 0 || any(~isfinite(q)), return; end  % solver failed
F = robot.fkine(q);
if isa(F, 'SE3'), F = F.T; end
posErr = norm(F(1:3,4) - Tk(1:3,4));  % tip error (mm)
angErr = acosd(min(1, dot(F(1:3,3), Tk(1:3,3)))); % pen axis error (deg)
good = posErr < 1 && angErr < 0.5;
end