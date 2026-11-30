function [robot, S] = setupRobot()

% Build the FANUC LR Mate 200iD with sphere settings

% DH table [theta d alpha sigma offset], length in mm, angles in rad
L(1) = Link([0 330  50 -pi/2 0 0]);
L(2) = Link([0   0 330   0   0 -pi/2]);
L(3) = Link([0   0  35 -pi/2 0 0]);
L(4) = Link([0 335   0  pi/2 0 0]);
L(5) = Link([0   0   0 -pi/2 0 0]);
L(6) = Link([0  80   0   0   0 0]);
robot = SerialLink(L, 'name', 'FANUC LR Mate 200iD');

% Joint limits [min max] in rad
S.Lim = deg2rad([-170 170; -100 145; -205 215; -190 190; -125 125; -360 360]);
robot.qlim = S.Lim;

% Pen tool: 100mm along flange z axis
robot.tool = transl(0,0,100);

% Sphere and path settings
S.SphereCenter = [450; 50; 150];  % sphere center (mm)
S.Radius = 100;                   % sphere radius (mm)
S.N = 100;                        % points around the circle
end