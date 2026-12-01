function amr_build_model()
%AMR_BUILD_MODEL  Create OMRON_AMR_Nav.slx from the SolidWorks import.
%
%   Source : OMRON_Simscape.slx   (your smimport model - never modified)
%   Result : OMRON_AMR_Nav.slx
%
%   What is changed in the copy:
%     * the free 6-DOF joint + wheel/floor contact forces (which left the
%       robot practically standing still) are replaced by a PLANAR joint
%       (X, Y, yaw) that is driven by the navigation controller, so the
%       chassis moves at exactly the commanded speed;
%     * both drive wheels are driven with the matching wheel angles
%       (v = r*omega), so they roll visibly in Mechanics Explorer;
%     * the measured planar-joint pose is fed back to the controller;
%     * the room (walls, crates, shelves, barrels, pillars) is rebuilt from
%       amr_config.m, plus a green goal disc;
%     * the AMRNavigator S-function and a Stop Simulation block are added.
%
%   Re-run this whenever you change the room/obstacles in amr_config.m.

root = fileparts(mfilename('fullpath')); cd(root);
cfg  = amr_config();
src  = 'OMRON_Simscape';  dst = 'OMRON_AMR_Nav';
dstFile = fullfile(root,[dst '.slx']);

% ---------------------------------------------------------------- prepare
for m = {src, dst}
    if bdIsLoaded(m{1}), close_system(m{1},0); end
end
assignin('base','AMR_CFG',cfg);
evalin('base','clear AMR_GOAL AMR_SHOW');
evalin('base',sprintf('run(''%s'');',fullfile(root,'OMRON_DataFile.m')));
amr_model_init();
if isfile(dstFile), delete(dstFile); end
load_system(fullfile(root,[src '.slx']));
save_system(src, dstFile);                 % loaded model is now OMRON_AMR_Nav
m = dst;
fprintf('Building %s ...\n', dstFile);

% -------------------------------------------- remove what is not needed
blks = find_system(m,'SearchDepth',1,'Type','block');
names = regexprep(get_param(blks,'Name'),'\s+',' ');   % imported names contain line breaks
kill = startsWith(names,'OMRON_Wall_') | startsWith(names,'OMRON_Pose') | ...
       contains(names,'Spatial Contact') | ismember(names,{'Ramp','Ramp1','SixDOF'});
killH = cell2mat(get_param(blks(kill),'Handle'));
lines = find_system(m,'SearchDepth',1,'FindAll','on','Type','line');
for k = 1:numel(lines)
    try
        s = get_param(lines(k),'SrcBlockHandle'); d = get_param(lines(k),'DstBlockHandle');
        if any(ismember([s(:); d(:)], killH)), delete_line(lines(k)); end
    catch   % already removed together with its parent line
    end
end
delete_block(blks(kill));
% remove leftover dangling line stubs and old notes from earlier experiments
for pass = 1:3
    lines = find_system(m,'SearchDepth',1,'FindAll','on','Type','line');
    for k = 1:numel(lines)
        try
            if strcmp(get_param(lines(k),'Connected'),'off'), delete_line(lines(k)); end
        catch
        end
    end
end
delete(find_system(m,'SearchDepth',1,'FindAll','on','Type','annotation'));

blk  = @(n) [m '/' n];
port = @(n) get_param(blk(n),'PortHandles');
world = port('World'); worldR = world.RConn(1);
% The mounting Transform must no longer touch World directly (the planar
% joint goes in between), so strip every line still attached to it.
T = port('Transform');
for h = [T.LConn T.RConn]
    while get_param(h,'Line') ~= -1, delete_line(get_param(h,'Line')); end
end
    function connect(a, b)
        % connect two physical ports unless the port b is already wired
        if get_param(b,'Line') == -1, add_line(m, a, b, 'autorouting','smart'); end
    end
% keep the World frame wired to the floor and the global config blocks
p = port('Rigid Transform');         connect(worldR, p.LConn(1));
p = port('MechanismConfiguration');  p = [p.LConn p.RConn]; connect(worldR, p(1));
p = port('Solver Configuration');    p = [p.LConn p.RConn]; connect(worldR, p(1));
set_param(blk('Brick Solid'),'GraphicDiffuseColor','[0.78 0.78 0.76]');

% ------------------------------------------------ planar drive joint
pj = blk('AMR_PlanarDrive');
add_block('sm_lib/Joints/Planar Joint', pj, 'Position',[150 -330 230 -230]);
for ax = {'Px','Py','Rz'}
    set_param(pj,[ax{1} 'MotionActuationMode'],'InputMotion', ...
                 [ax{1} 'TorqueActuationMode'],'ComputedTorque'...
                 );
    set_param(pj,[ax{1} 'SensePosition'],'on');
end
P = get_param(pj,'PortHandles');      % LConn: [B Px Py Rz]  RConn: [F px py rz]
if numel(P.LConn) ~= 4 || numel(P.RConn) ~= 4
    error('Unexpected Planar Joint port layout.');
end
add_line(m, worldR,    P.LConn(1), 'autorouting','smart');
add_line(m, P.RConn(1), T.LConn(1), 'autorouting','smart');
% the Transform's right side still goes to CHASSIS port that the 6-DOF used
ch = port('CHASSIS_1_RIGID');
add_line(m, T.RConn(1), ch.LConn(1), 'autorouting','smart');

% ------------------------------------------- controller S-function chain
y0 = -600;
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', blk('AMR_Navigator'), ...
    'FunctionName','amr_nav_sfun','Parameters','AMR_CFG.Ts','Position',[-260 y0 -120 y0+120]);
add_block('simulink/Signal Routing/Demux', blk('AMR_Demux'), 'Outputs','6', ...
    'Position',[-80 y0 -75 y0+120]);
add_line(m,'AMR_Navigator/1','AMR_Demux/1','autorouting','smart');
units = {'m','m','rad'}; nm = {'AMR_X_cmd','AMR_Y_cmd','AMR_Yaw_cmd'};
for k = 1:3
    b = blk(nm{k});
    add_block('nesl_utility/Simulink-PS Converter', b, 'Position',[0 y0+(k-1)*45 40 y0+(k-1)*45+30]);
    set_param(b,'Unit',units{k},'FilteringAndDerivatives','filter', ...
        'SimscapeFilterOrder','2','InputFilterTimeConstant','0.01');
    add_line(m, sprintf('AMR_Demux/%d',k), [nm{k} '/1'], 'autorouting','smart');
    c = get_param(b,'PortHandles');
    add_line(m, c.RConn(1), P.LConn(k+1), 'autorouting','smart');
end
% wheels: 'Simulink-PS Converter' -> Revolute (WHEEL_1, right side)
%         'Simulink-PS Converter1'-> Revolute1 (WHEEL_2, left side)
wheelConv = {'Simulink-PS Converter','Simulink-PS Converter1'};
for k = 1:2
    set_param(blk(wheelConv{k}),'Unit','rad','FilteringAndDerivatives','filter', ...
        'SimscapeFilterOrder','2','InputFilterTimeConstant','0.01');
    add_line(m, sprintf('AMR_Demux/%d',k+3), [wheelConv{k} '/1'], 'autorouting','smart');
end
add_block('simulink/Sinks/Stop Simulation', blk('AMR_GoalStop'), 'Position',[40 y0+250 70 y0+280]);
add_line(m,'AMR_Demux/6','AMR_GoalStop/1','autorouting','smart');

% measured pose feedback
nm = {'AMR_X_meas','AMR_Y_meas','AMR_Yaw_meas'};
add_block('simulink/Signal Routing/Mux', blk('AMR_MeasMux'), 'Inputs','3', ...
    'Position',[-330 y0+180 -325 y0+300], 'Orientation','left');
for k = 1:3
    b = blk(nm{k});
    add_block('nesl_utility/PS-Simulink Converter', b, ...
        'Position',[-260 y0+170+(k-1)*45 -220 y0+200+(k-1)*45], 'Orientation','left');
    set_param(b,'Unit',units{k});
    c = get_param(b,'PortHandles');
    add_line(m, P.RConn(k+1), c.LConn(1), 'autorouting','smart');
    add_line(m, [nm{k} '/1'], sprintf('AMR_MeasMux/%d',k), 'autorouting','smart');
end
add_line(m,'AMR_MeasMux/1','AMR_Navigator/1','autorouting','smart');

% ---------------------------------------------------- room & obstacles
x0 = 1300; z0 = cfg.floorTopZ;
for k = 1:size(cfg.boxes,1)
    b = cfg.boxes(k,:); n = ['ENV_' cfg.boxNames{k}]; yy = 80*(k-1);
    addSolid(n, 'sm_lib/Body Elements/Brick Solid', [b(1) b(2) z0+b(5)/2], yy);
    set_param(blk([n '_Solid']),'BrickDimensions',mat2str([b(3) b(4) b(5)],6), ...
        'BrickDimensionsUnits','m','GraphicDiffuseColor',mat2str(boxColor(cfg.boxNames{k}),3));
end
base = 80*size(cfg.boxes,1);
for k = 1:size(cfg.cylinders,1)
    q = cfg.cylinders(k,:); n = ['ENV_' cfg.cylNames{k}]; yy = base + 80*(k-1);
    addSolid(n, 'sm_lib/Body Elements/Cylindrical Solid', [q(1) q(2) z0+q(4)/2], yy);
    set_param(blk([n '_Solid']),'CylinderRadius',num2str(q(3)),'CylinderRadiusUnits','m', ...
        'CylinderLength',num2str(q(4)),'CylinderLengthUnits','m', ...
        'GraphicDiffuseColor','[0.95 0.75 0.10]');
end
% green goal disc (position = AMR_GOAL, read when the simulation starts)
addSolid('ENV_GoalMarker','sm_lib/Body Elements/Cylindrical Solid', [0 0 0], base+80*size(cfg.cylinders,1));
set_param(blk('ENV_GoalMarker_Transform'),'TranslationCartesianOffset', ...
    sprintf('[AMR_GOAL(1) AMR_GOAL(2) %g]', z0+0.006));
set_param(blk('ENV_GoalMarker_Solid'),'CylinderRadius','0.30','CylinderRadiusUnits','m', ...
    'CylinderLength','0.01','CylinderLengthUnits','m','GraphicDiffuseColor','[0.1 0.85 0.2]', ...
    'GraphicOpacity','0.85');

    function addSolid(n, lib, xyz, yy)
        tb = blk([n '_Transform']); sb = blk([n '_Solid']);
        add_block('sm_lib/Frames and Transforms/Rigid Transform', tb, ...
            'Position',[x0 yy x0+60 yy+45]);
        add_block(lib, sb, 'Position',[x0+140 yy x0+230 yy+50]);
        set_param(tb,'RotationMethod','None','TranslationMethod','Cartesian', ...
            'TranslationCartesianOffset',mat2str(xyz,6),'TranslationCartesianOffsetUnits','m');
        set_param(sb,'ExportEntireGeometry','off');
        a = get_param(tb,'PortHandles'); s = get_param(sb,'PortHandles');
        add_line(m, worldR, a.LConn(1), 'autorouting','smart');
        add_line(m, a.RConn(1), s.RConn(1), 'autorouting','smart');
    end

% ------------------------------------------------------- model settings
set_param(m,'InitFcn','amr_model_init;','PreLoadFcn','','PostLoadFcn','');
set_param(m,'SolverType','Variable-step','Solver','daessc','MaxStep','0.02', ...
    'RelTol','1e-3','StopTime',num2str(cfg.stopTime));
set_param(m,'EnablePacing','off');   % real-time pacing is done in AMRNavigator
set_param(m,'ReturnWorkspaceOutputs','off');
set_param(m,'Description',['OMRON AMR lidar navigation. Run with run_amr. ' ...
    'Built by amr_build_model.m from OMRON_Simscape.slx']);
set_param(m,'SimMechanicsOpenEditorOnUpdate','off');   % no Explorer during build
set_param(m,'SimulationCommand','update');             % compile check
set_param(m,'SimMechanicsOpenEditorOnUpdate','on');    % Explorer opens on run
save_system(m, dstFile);
close_system(m, 0);
fprintf('Saved %s\n', dstFile);
end

function col = boxColor(name)
if startsWith(name,'Wall') || startsWith(name,'Part'), col = [0.80 0.36 0.22];
elseif startsWith(name,'Shelf'), col = [0.25 0.45 0.80];
elseif startsWith(name,'Table'), col = [0.55 0.38 0.25];
else, col = [0.85 0.62 0.30];
end
end
