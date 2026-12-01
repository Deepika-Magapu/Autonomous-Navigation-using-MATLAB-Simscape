function amr_nav_sfun(block)
%AMR_NAV_SFUN  Level-2 MATLAB S-function that hosts AMRNavigator in the model.
%   Input  (3): measured chassis [X Y yaw] from the Simscape planar joint
%   Output (6): commanded [X Y yaw wheelRight wheelLeft done]
setup(block);
end

function setup(block)
block.NumDialogPrms = 1;                 % controller sample time
block.NumInputPorts  = 1;
block.NumOutputPorts = 1;
block.SetPreCompPortInfoToDefaults;
block.InputPort(1).Dimensions = 3;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = false;   % breaks the algebraic loop
block.OutputPort(1).Dimensions = 6;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';
block.SampleTimes = [block.DialogPrm(1).Data 0];
block.SimStateCompliance = 'DisallowSimState';
block.RegBlockMethod('Start',     @startNav);
block.RegBlockMethod('Outputs',   @outputs);
block.RegBlockMethod('Update',    @update);
block.RegBlockMethod('Terminate', @terminate);
end

function startNav(~)
cfg  = evalin('base','AMR_CFG');
goal = evalin('base','AMR_GOAL');
show = evalin('base','AMR_SHOW');
smi  = evalin('base','smiData');
wheel0 = deg2rad([smi.RevoluteJoint(1).Rz.Pos smi.RevoluteJoint(2).Rz.Pos]);
navStore('set', AMRNavigator(cfg, goal, show, wheel0));
end

function outputs(block)
nav = navStore('get');
block.OutputPort(1).Data = nav.output();
end

function update(block)
nav = navStore('get');
nav.step(double(block.InputPort(1).Data(:))');
end

function terminate(~)
nav = navStore('get');
if ~isempty(nav), nav.finish(); end
navStore('set', []);
end

function nav = navStore(action, value)
persistent theNav
if strcmp(action,'set'), theNav = value; end
nav = theNav;
end
