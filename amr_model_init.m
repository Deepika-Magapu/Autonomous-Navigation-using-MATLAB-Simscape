function amr_model_init()
%AMR_MODEL_INIT  InitFcn of OMRON_AMR_Nav.slx - makes sure every variable the
%   model needs exists in the base workspace (so the model also runs when you
%   just press the green Run button in Simulink).
root = fileparts(mfilename('fullpath'));
if ~evalin('base','exist(''smiData'',''var'')')
    evalin('base',sprintf('run(''%s'');', fullfile(root,'OMRON_DataFile.m')));
end
if ~evalin('base','exist(''AMR_CFG'',''var'')')
    assignin('base','AMR_CFG',amr_config());
end
cfg = evalin('base','AMR_CFG');
if ~evalin('base','exist(''AMR_GOAL'',''var'')')
    assignin('base','AMR_GOAL',cfg.defaultGoal);
end
if ~evalin('base','exist(''AMR_SHOW'',''var'')')
    assignin('base','AMR_SHOW',true);
end
end
