function result = run_dvl_calibration(outputDir, referenceAlgo)
% Run from repository root: addpath('TEST'); run_dvl_calibration
% Optional referenceAlgo is a frozen, pre-change algo directory. It receives
% the same seeded sensor packets as the current implementation.
here=fileparts(mfilename('fullpath')); root=fileparts(here);
if nargin<1 || isempty(outputDir), outputDir=fullfile(here,'calibration_results'); end
if ~isfolder(outputDir), mkdir(outputDir); end
oldPath=path; guard=onCleanup(@() path(oldPath));
addpath(here,fullfile(root,'Sensor'),fullfile(root,'algo'));
reference=nargin>=2 && ~isempty(referenceAlgo);
if reference
    addpath(referenceAlgo,'-begin');
    assert(strcmpi(which('esekf19_step'),fullfile(referenceAlgo,'esekf19_step.m')));
else
    logic=check_calibration_logic(calibration_fixture("nominal"));
    writetable(logic,fullfile(outputDir,'logic.csv'));
end
cases=["nominal","reversed","zero","straight","locked","bias","depth"];
rows=cell(0,1); checks=cell(0,1); groups=cell(0,1);
for c=1:numel(cases)
    name=cases(c); f=calibration_fixture(name);
    count=10; if c<=2, count=100; end
    caseTimes=inf(count,5); casePass=false(count,1);
    absoluteErrors=zeros(count,5,4);
    for j=1:count
        seed=2025+j;
        packet=calibration_packets(f,name,seed);
        y=zeros(numel(f.t),10);
        for k=1:numel(f.t)
            y(k,:)=calibration_replay_step(packet(k,:)',f.cfg,f.noise)';
        end
        [err,ts,pass]=calibration_score(f,y);
        caseTimes(j,:)=ts; casePass(j)=pass;
        sampleTimes=[5 10 15 20 30];
        absoluteErrors(j,:,:)=reshape(abs(err(round((5+sampleTimes)/f.cfg(1))+1,:)),1,5,4);
        offered=packet(:,23)~=0 & f.t>=5;
        accepted=sum(y(offered,7));
        lockIdx=find(y(:,10)==1,1);
        lockTime=NaN; if ~isempty(lockIdx), lockTime=f.t(lockIdx)-5; end
        if name=="locked"
            assert(all(y(:,1:4)==0,'all'),'Calibration moved while locked');
        end
        rows{end+1,1}=table(name,seed,pass,ts,err(end,:),accepted,sum(offered),lockTime, ...
            'VariableNames',{'Scenario','Seed','Pass30','StableFrom_s','FinalError','DVLaccepted','DVLoffered','FirstLock_s'}); %#ok<AGROW>
        if j==1
            time=f.t; cfg=f.cfg; noise=f.noise; truth=f.truth; pointVelocity=f.pointVelocity;
            save(fullfile(outputDir,char(name+"_trace.mat")),'packet','y','time','cfg','noise','truth','pointVelocity','err');
        end
        if mod(j,25)==0, fprintf('%s %d/%d\n',name,j,count); end
    end
    for h=1:numel(sampleTimes)
        vals=reshape(absoluteErrors(:,h,:),count,4);
        sorted=sort(vals,1);
        checks{end+1,1}=table(name,sampleTimes(h),sqrt(mean(vals.^2,1)),median(vals,1), ...
            sorted(ceil(.95*count),:),'VariableNames',{'Scenario','Time_s','RMSE','MedianAbs','P95Abs'}); %#ok<AGROW>
    end
    ordered=sort(caseTimes,1);
    groups{end+1,1}=table(name,count,sum(casePass),median(caseTimes,1),ordered(ceil(.95*count),:), ...
        'VariableNames',{'Scenario','Runs','Passed30','MedianStableFrom_s','P95StableFrom_s'}); %#ok<AGROW>
    fprintf('%s: %d/%d reached all four limits.\n',name,sum(casePass),count);
end
summary=vertcat(groups{:});
primary=ismember(summary.Scenario,["nominal","reversed"]);
summary.Verdict=repmat("CONTROL",height(summary),1);
summary.Verdict(primary)="FAIL";
summary.Verdict(primary & summary.Passed30>=0.95*summary.Runs)="PASS";
writetable(summary,fullfile(outputDir,'summary.csv'));
writetable(vertcat(rows{:}),fullfile(outputDir,'runs.csv'));
writetable(vertcat(checks{:}),fullfile(outputDir,'checkpoints.csv'));
if ~reference
    show_dvl_calibration_results(outputDir,true);
    if ~isempty(ver('simulink')) && license('test','Simulink')
        verify_calibration_simulink(outputDir);
    else
        fprintf('MATLAB batch complete. Simulink replay requires a Simulink license.\n');
    end
end
if nargout>0
    result=summary;
elseif reference
    disp(summary);
end
end
