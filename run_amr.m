function run_amr(goal, varargin)
%RUN_AMR  Start the OMRON AMR lidar navigation in Simscape.
%
%   run_amr                 % opens a floor plan - CLICK the destination
%   run_amr([3.9 3.9])      % go straight to world point X=3.9, Y=3.9 [m]
%   run_amr([], 'Speed',1.5)        % override cruise speed [m/s]
%   run_amr(goal, 'Pacing',2)       % run at 2x real time
%   run_amr(goal, 'Headless',true)  % no figures, blocking (for testing)
%
%   While it runs you can CLICK on the live occupancy grid to send the robot
%   a new destination, or press the red STOP button.
%   After the run: amr_log (trajectory, speeds, map) and amr_map are in the
%   base workspace.

root = fileparts(mfilename('fullpath')); cd(root);
ip = inputParser;
ip.addParameter('Speed', []);
ip.addParameter('Pacing', []);
ip.addParameter('Headless', false);
ip.addParameter('Rebuild', false);
ip.parse(varargin{:}); o = ip.Results;

cfg = amr_config();
if ~isempty(o.Speed),  cfg.maxSpeed   = o.Speed;  end
if ~isempty(o.Pacing), cfg.pacingRate = o.Pacing; end
model = 'OMRON_AMR_Nav';
if o.Rebuild || ~isfile(fullfile(root,[model '.slx']))
    amr_build_model();
end

% ----------------------------------------------------------- destination
if nargin < 1 || isempty(goal)
    goal = pickGoal(cfg);
end
goal = goal(:)';
if ~AMRNavigator.isFreePoint(cfg, goal)
    error('Goal [%.2f %.2f] is outside the room or too close to an obstacle.', goal(1), goal(2));
end

% ------------------------------------------------------ base workspace
evalin('base',sprintf('run(''%s'');', fullfile(root,'OMRON_DataFile.m')));
assignin('base','AMR_CFG',  cfg);
assignin('base','AMR_GOAL', goal);
assignin('base','AMR_SHOW', ~o.Headless);

load_system(model);
set_param(model,'StopTime',num2str(cfg.stopTime));
fprintf('Navigating from [%.2f %.2f] to [%.2f %.2f] at up to %.2f m/s ...\n', ...
    cfg.startPose(1:2), goal, cfg.maxSpeed);

% Real-time pacing is done by the navigator itself (see AMRNavigator.step),
% Simulink's own pacing stays off.
set_param(model,'EnablePacing','off');
if o.Headless
    cfg.pacingRate = 0;                               % as fast as possible
    assignin('base','AMR_CFG', cfg);
    set_param(model,'SimMechanicsOpenEditorOnUpdate','off');
    sim(model);
    set_param(model,'SimMechanicsOpenEditorOnUpdate','on');
else
    set_param(model,'SimMechanicsOpenEditorOnUpdate','on');
    open_system(model);
    set_param(model,'SimulationCommand','start');   % returns immediately;
    % Mechanics Explorer + live map/robot-view figure update while it runs.
end
end

% =======================================================================
function goal = pickGoal(cfg)
f = figure('Name','OMRON AMR - choose destination','NumberTitle','off','Color','w', ...
    'Position',[200 120 760 760]);
ax = axes(f); hold(ax,'on'); axis(ax,'equal'); grid(ax,'on'); L = cfg.worldLimits;
axis(ax,[L(1,:) L(2,:)]); set(ax,'Color',[0.97 0.97 0.97]);
for k = 1:size(cfg.boxes,1)
    b = cfg.boxes(k,:);
    rectangle(ax,'Position',[b(1)-b(3)/2 b(2)-b(4)/2 b(3) b(4)],'FaceColor',[0.45 0.3 0.25],'EdgeColor','k');
end
for k = 1:size(cfg.cylinders,1)
    q = cfg.cylinders(k,:);
    rectangle(ax,'Position',[q(1)-q(3) q(2)-q(3) 2*q(3) 2*q(3)],'Curvature',[1 1], ...
        'FaceColor',[0.95 0.75 0.1],'EdgeColor','k');
end
s = cfg.startPose;
plot(ax,s(1),s(2),'o','MarkerSize',12,'MarkerFaceColor',[0.1 0.7 0.2],'MarkerEdgeColor','k');
quiver(ax,s(1),s(2),0.6*cos(s(3)),0.6*sin(s(3)),0,'k','LineWidth',2,'MaxHeadSize',2);
xlabel(ax,'World X [m]'); ylabel(ax,'World Y [m]');
title(ax,{'Click the DESTINATION (left click).  Green = robot start.', ...
    'The robot does not know this layout - it discovers it with its lidar.'});
while true
    [x,y,btn] = ginput(1);
    if isempty(btn) || ~isgraphics(f), error('Goal selection cancelled.'); end
    if AMRNavigator.isFreePoint(cfg,[x y]), break; end
    title(ax,sprintf('[%.2f, %.2f] is blocked / too close to an obstacle - click again',x,y),'Color','r');
end
plot(ax,x,y,'p','MarkerSize',20,'MarkerFaceColor','r','MarkerEdgeColor','k');
title(ax,sprintf('Destination [%.2f, %.2f] - starting simulation...',x,y),'Color','k');
drawnow; pause(0.6); close(f);
goal = [x y];
end
