function comparison=compare_dvl_calibration(afterDir,beforeDir)
% Compare two completed batches, including the saved seed-2026 packets.
here=fileparts(mfilename('fullpath'));
addpath(here,fullfile(fileparts(here),'Sensor'),fullfile(fileparts(here),'algo'));
before=readtable(fullfile(beforeDir,'summary.csv'),'TextType','string');
after=readtable(fullfile(afterDir,'summary.csv'),'TextType','string');
beforeRuns=readtable(fullfile(beforeDir,'runs.csv'),'TextType','string');
afterRuns=readtable(fullfile(afterDir,'runs.csv'),'TextType','string');
assert(isequal(before(:,{'Scenario','Runs'}),after(:,{'Scenario','Runs'})) && ...
    isequal(beforeRuns(:,{'Scenario','Seed'}),afterRuns(:,{'Scenario','Seed'})));
names=after.Scenario;
maxDifference=zeros(numel(names),4);
for j=1:numel(names)
    filename=char(names(j)+"_trace.mat");
    a=load(fullfile(afterDir,filename),'packet','time','truth','cfg','noise','y');
    b=load(fullfile(beforeDir,filename),'packet','time','truth','cfg','noise','y');
    assert(isequaln(rmfield(a,'y'),rmfield(b,'y')),'Inputs differ in %s',names(j));
    idx=afterRuns.Scenario==names(j);
    errors=startsWith(afterRuns.Properties.VariableNames,'FinalError');
    maxDifference(j,:)=max(abs(afterRuns{idx,errors}-beforeRuns{idx,errors}),[],1);
end
comparison=table(names,after.Runs,before.Passed30,after.Passed30,maxDifference, ...
    'VariableNames',{'Scenario','Runs','BeforePassed','AfterPassed','MaxFinalErrorChange'});
writetable(comparison,fullfile(afterDir,'comparison.csv'));

% Isolate the old heading assumption on one paired trace per sign. All
% sensor samples outside the heading channel and its flag are identical.
headingCases=["nominal";"reversed"];
rawEstimate=zeros(2,4); syntheticEstimate=zeros(2,4);
for j=1:numel(headingCases)
    f=calibration_fixture(headingCases(j));
    a=load(fullfile(afterDir,char(headingCases(j)+"_trace.mat")));
    stream=RandStream('mt19937ar','Seed',2026);
    packet=a.packet;
    moving=packet(:,21)==1 & vecnorm(f.v(:,1:2),2,2)>=1;
    angle=f.yaw(moving)+f.ins.gnss.heading*randn(stream,nnz(moving),1);
    packet(moving,16)=atan2(sin(angle),cos(angle));
    packet(moving,24)=0;
    for k=1:numel(a.time)
        y=calibration_replay_step(packet(k,:)',a.cfg,a.noise);
    end
    rawEstimate(j,:)=a.y(end,1:4);
    syntheticEstimate(j,:)=y(1:4)';
end
writetable(table(headingCases,rawEstimate,syntheticEstimate, ...
    'VariableNames',{'Scenario','RawGNSS','SyntheticINSHeading'}), ...
    fullfile(afterDir,'heading_sensitivity_seed2026.csv'));
end
