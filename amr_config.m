function cfg = amr_config()
%AMR_CONFIG  Single place for every tunable parameter of the OMRON AMR demo.
%   Edit the numbers here, then re-run  amr_build_model  only if you changed
%   the ROOM / OBSTACLES (geometry lives inside the .slx).  Speed, lidar and
%   controller changes take effect on the next  run_amr  without rebuilding.
%
%   World frame: X/Y is the floor plane, +Z is up, units are metres/radians.

%% ---------------- Robot geometry (from the SolidWorks import) -------------
cfg.wheelRadius   = 0.085;   % drive wheel radius [m]
cfg.trackWidth    = 0.370;   % distance between drive wheels [m]
cfg.robotRadius   = 0.36;    % circle that encloses the chassis footprint [m]
cfg.safetyMargin  = 0.15;    % extra clearance kept from every obstacle [m]
cfg.minMargin     = 0.04;    % margin used only if no route exists otherwise [m]
cfg.lidarOffset   = 0.269;   % lidar is 0.269 m ahead of the chassis centre [m]
cfg.lidarHeight   = 0.15;    % lidar scan plane height above the floor [m]
cfg.cameraHeight  = 0.55;    % height of the virtual "robot eye" camera [m]

%% ---------------- Speed / motion limits  (raise these to go faster) -------
cfg.maxSpeed      = 1.20;    % cruise speed [m/s]   (old model: ~0 m/s)
cfg.maxYawRate    = 1.80;    % max turn rate [rad/s]
cfg.maxAccel      = 1.20;    % linear acceleration limit [m/s^2]
cfg.maxYawAccel   = 4.00;    % angular acceleration limit [rad/s^2]
cfg.maxWheelRate  = 30;      % wheel motor limit [rad/s]  (30*0.085 = 2.55 m/s)

%% ---------------- Simulation timing ---------------------------------------
cfg.Ts            = 0.05;    % controller / lidar sample time [s]
cfg.maxFps        = 15;      % live-figure frame-rate cap (auto-reduced if the PC is slow)
cfg.replanEvery   = 0.40;    % A* replanning period [s]
cfg.stopTime      = 240;     % hard simulation time limit [s]
cfg.pacingRate    = 1;       % 1 = real time, 2 = twice real time, 0 = as fast as possible
cfg.stopAtGoal    = true;    % end the simulation when the goal is reached

%% ---------------- Lidar ----------------------------------------------------
cfg.lidarAngles   = deg2rad(-180:1:179);  % 360 beams, robot frame
cfg.lidarMaxRange = 8.0;     % [m]
cfg.lidarNoise    = 0.01;    % range noise std dev [m]

%% ---------------- Occupancy grid -------------------------------------------
cfg.worldLimits   = [-5 5; -5 5];         % [xmin xmax; ymin ymax]
cfg.mapResolution = 10;                   % cells per metre (0.1 m cells)
cfg.occThreshold  = 0.65;                 % p(occupied) treated as obstacle

%% ---------------- Path follower ---------------------------------------------
cfg.lookAheadMin  = 0.45;    % pure-pursuit look-ahead at standstill [m]
cfg.lookAheadGain = 0.25;    % extra look-ahead per m/s of speed [s]
cfg.goalTolerance = 0.10;    % "arrived" radius [m]
cfg.stopDistance  = 0.10;    % keep at least this gap to an obstacle on course [m]
cfg.slowDistance  = 1.00;    % slow down when an obstacle on course is closer [m]

%% ---------------- Start pose & default goal --------------------------------
% heading = direction the robot's nose points (0 = +X, pi/2 = +Y).
cfg.startPose     = [-3.9 -3.9 pi/2];
cfg.defaultGoal   = [ 3.9  3.9];

%% ---------------- Room: walls + obstacles ----------------------------------
% Boxes: [centreX centreY sizeX sizeY height]
wallH = 0.80; t = 0.15;
cfg.boxNames = {};
cfg.boxes    = zeros(0,5);
addBox('Wall_South',      0.000, -4.925, 10.00, t,     wallH);
addBox('Wall_North',      0.000,  4.925, 10.00, t,     wallH);
addBox('Wall_West',      -4.925,  0.000, t,     9.70,  wallH);
addBox('Wall_East',       4.925,  0.000, t,     9.70,  wallH);
% interior partitions (with doorways)
addBox('Part_West_Low',  -1.80,  -2.125, t,     5.45,  wallH);  % door y = 0.6 .. 2.2
addBox('Part_West_High', -1.80,   3.525, t,     2.65,  wallH);
addBox('Part_East_Horz',  3.025, -1.20,  3.65,  t,     wallH);  % open west end
addBox('Part_North',      1.20,   3.225, t,     3.25,  wallH);  % open south end
% furniture / crates / shelves (unknown to the robot until the lidar sees them)
addBox('Crate_1',        -3.35,  -2.00,  0.50,  0.50,  0.50);
addBox('Shelf_1',        -4.45,   2.90,  0.60,  1.20,  1.20);
addBox('Crate_2',         0.00,  -3.20,  0.70,  0.70,  0.60);
addBox('Crate_3',        -0.30,   1.30,  0.60,  0.60,  0.45);
addBox('Table_1',         3.10,   2.60,  1.00,  0.50,  0.75);
addBox('Crate_4',         3.40,  -3.30,  0.60,  0.90,  0.60);
% Cylinders: [centreX centreY radius height]
cfg.cylNames = {'Barrel_1','Barrel_2','Pillar_1','Barrel_3','Pillar_2'};
cfg.cylinders = [ ...
    -0.50  -1.00  0.25  0.90;
     2.50   0.50  0.30  0.90;
    -3.10   0.30  0.22  1.20;
     4.10  -2.40  0.25  0.90;
     0.20   3.60  0.25  1.20];

cfg.floorSize  = [10 10 0.05];
cfg.floorTopZ  = -0.025;      % top surface of the floor slab in world Z [m]

    function addBox(name,cx,cy,sx,sy,h)
        cfg.boxNames{end+1} = name;
        cfg.boxes(end+1,:)  = [cx cy sx sy h];
    end
end
