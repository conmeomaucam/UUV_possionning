function parity = verify_calibration_simulink(outputDir)
here=fileparts(mfilename('fullpath'));
if nargin==0, outputDir=fullfile(here,'calibration_results'); end
addpath(here,fullfile(fileparts(here),'algo'));
mdl='dvl_calibration_replay'; file=fullfile(here,[mdl '.slx']);
if ~isfile(file), build_calibration_replay(); end
wasLoaded=bdIsLoaded(mdl);
load_system(file);
if ~wasLoaded, cleanup=onCleanup(@() close_system(mdl,0)); end
cases=["nominal","reversed","zero","straight","locked","bias","depth"]';
delta=zeros(numel(cases),1); sameFlags=false(size(delta));
sameVerdict=false(size(delta));
for j=1:numel(cases)
    s=load(fullfile(outputDir,char(cases(j)+"_trace.mat")));
    input=Simulink.SimulationInput(mdl);
    input=input.setVariable('sensorTrace',timeseries(s.packet,s.time),'Workspace',mdl);
    input=input.setVariable('filterConfig',s.cfg,'Workspace',mdl);
    input=input.setVariable('processNoise',s.noise,'Workspace',mdl);
    output=sim(input);
    log=output.estimateTrace;
    trace=squeeze(log.Data);
    if size(trace,1)==10, trace=trace'; end
    assert(isequal(size(trace),size(s.y)) && max(abs(log.Time-s.time))<1e-10,'Replay time grid mismatch');
    delta(j)=max(abs(trace(:,1:4)-s.y(:,1:4)),[],'all');
    sameFlags(j)=isequal(trace(:,5:end),s.y(:,5:end));
    scoring=struct('t',s.time,'cfg',s.cfg,'truth',s.truth);
    [~,~,fromModel]=calibration_score(scoring,trace);
    [~,~,fromMatlab]=calibration_score(scoring,s.y);
    sameVerdict(j)=fromModel==fromMatlab;
end
parity=table(cases,delta,sameFlags,sameVerdict, ...
    'VariableNames',{'Scenario','MaxCalibrationDifference','SameFlags','SameVerdict'});
writetable(parity,fullfile(outputDir,'simulink_parity.csv'));
assert(all(delta<=1e-6 & sameFlags & sameVerdict),'Simulink replay differs from MATLAB');
end
