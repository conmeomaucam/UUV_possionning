function build_calibration_replay()
% Create the Normal-mode model with a self-contained nominal input trace.
here=fileparts(mfilename('fullpath'));
root=fileparts(here);
addpath(here,fullfile(root,'algo'),fullfile(root,'Sensor'));
mdl='dvl_calibration_replay';
file=fullfile(here,[mdl '.slx']);
if bdIsLoaded(mdl), error('Close %s before rebuilding it.',mdl); end
load_system('simulink');
new_system(mdl);
cleanup=onCleanup(@() close_system(mdl,0));
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','0.01','StopTime','35','ReturnWorkspaceOutputs','on');
% Resolve the production kernel when opening the model in a fresh session.
set_param(mdl,'InitFcn',['replay_dir=fileparts(get_param(bdroot,''FileName'')); ' ...
    'addpath(replay_dir,fullfile(fileparts(replay_dir),''algo''));']);
add_block('simulink/Sources/From Workspace',[mdl '/Sensor packets'], ...
    'VariableName','sensorTrace','Interpolate','off','OutputAfterFinalValue','Holding final value', ...
    'SampleTime','0.01','Position',[35 45 150 80]);
add_block('simulink/Sources/Constant',[mdl '/Configuration'],'Value','filterConfig','Position',[35 100 150 130]);
add_block('simulink/Sources/Constant',[mdl '/Process noise'],'Value','processNoise','Position',[35 150 150 180]);
blk=[mdl '/ES-EKF calibration'];
add_block('simulink/User-Defined Functions/MATLAB Function',blk,'Position',[235 50 410 175]);
chart=find(sfroot,'-isa','Stateflow.EMChart','Path',blk);
chart.Script=sprintf(['function output = estimate(packet,cfg,noise)\n' ...
    'output = calibration_replay_step(packet,cfg,noise);\nend\n']);
add_block('simulink/Sinks/To Workspace',[mdl '/Calibration history'], ...
    'VariableName','estimateTrace','SaveFormat','Timeseries','Position',[490 95 640 130]);
add_line(mdl,'Sensor packets/1','ES-EKF calibration/1');
add_line(mdl,'Configuration/1','ES-EKF calibration/2');
add_line(mdl,'Process noise/1','ES-EKF calibration/3');
add_line(mdl,'ES-EKF calibration/1','Calibration history/1');
f=calibration_fixture("nominal");
ws=get_param(mdl,'ModelWorkspace');
assignin(ws,'sensorTrace',timeseries(calibration_packets(f,"nominal",2026),f.t));
assignin(ws,'filterConfig',f.cfg);
assignin(ws,'processNoise',f.noise);
save_system(mdl,file);
end
