function window = show_dvl_calibration_results(outputDir,exportPlots)
% Open the saved traces in MATLAB. Set exportPlots true to also save PNGs.
here=fileparts(mfilename('fullpath'));
if nargin<1 || isempty(outputDir)
    outputDir=fullfile(here,'calibration_results');
end
if nargin<2
    exportPlots=false;
end
summary=readtable(fullfile(outputDir,'summary.csv'),'TextType','string');
runs=readtable(fullfile(outputDir,'runs.csv'),'TextType','string');
checkpoints=readtable(fullfile(outputDir,'checkpoints.csv'),'TextType','string');
printSummary(summary,checkpoints);
scenarioKeys=["nominal";"reversed";"zero";"straight";"locked";"bias";"depth"];
scenarioNames=["Danh định";"Đảo dấu";"Sai lệch bằng 0";"Chạy thẳng"; ...
    "Khóa hiệu chuẩn";"DVL lệch cố định";"Thay đổi độ sâu"];
[known,index]=ismember(summary.Scenario,scenarioKeys);
scenarioTitles=summary.Scenario;
scenarioTitles(known)=scenarioNames(index(known));
titleText='Kết quả hiệu chuẩn DVL';
fig=figure('Name',titleText,'NumberTitle','off','Visible','off','Color','w', ...
    'Position',[80 80 930 640]);
tabs=uitabgroup(fig);
try
    for c=1:height(summary)
        name=summary.Scenario(c);
        scenarioTitle=scenarioTitles(c);
        saved=load(fullfile(outputDir,char(name+"_trace.mat")),'time','y','err','truth');
        seed=runs.Seed(find(runs.Scenario==name,1));
        tab=uitab(tabs,'Title',char(scenarioTitle));
        if c==1
            firstTab=tab;
        end
        views=uitabgroup(tab);
        estimates=uitab(views,'Title','Ước lượng và giá trị thật');
        errors=uitab(views,'Title','Sai số');
        alignIdx=find(saved.y(:,9)~=0,1);
        firstDvlIdx=find(saved.y(:,7)~=0,1);
        estimateLayout=plotTrace(estimates,saved,alignIdx,false);
        errorLayout=plotTrace(errors,saved,alignIdx,true);
        title(estimateLayout,sprintf('%s | Hiệu chuẩn DVL từ 0 | Số khởi tạo ngẫu nhiên %d',scenarioTitle,seed));
        subtitle(estimateLayout,sprintf('%s | Bắt đầu cơ động ở giây 5', ...
            describeFirstDvl(saved.time,firstDvlIdx)));
        title(errorLayout,sprintf('%s | Sai số hiệu chuẩn | Số khởi tạo ngẫu nhiên %d',scenarioTitle,seed));
        subtitle(errorLayout,sprintf('%d/%d lượt đạt cả bốn ngưỡng | Đánh giá từ giây 5 đến 35', ...
            summary.Passed30(c),summary.Runs(c)));
        if exportPlots
            tabs.SelectedTab=tab;
            views.SelectedTab=errors;
            drawnow;
            exportgraphics(errorLayout,fullfile(outputDir,char(name+"_errors.png")));
        end
        views.SelectedTab=estimates;
    end
    tabs.SelectedTab=firstTab;
    fig.Visible='on';
    figure(fig);
    drawnow;
catch problem
    close(fig);
    rethrow(problem);
end
if nargout>0
    window=fig;
end
end

function layout = plotTrace(tab,saved,alignIdx,isError)
layout=tiledlayout(tab,2,2,'TileSpacing','compact');
labels=["Góc nghiêng (°)","Góc chúi (°)","Góc hướng (°)","Hệ số tỷ lệ (%)"];
values=saved.y(:,1:4);
if isError
    values=saved.err;
    labels(4)="Hệ số tỷ lệ (điểm %)";
    labels="Sai số "+lower(labels);
end
limits=[0.6 0.6 0.6 1];
axesList=gobjects(1,4);
for j=1:4
    ax=nexttile(layout);
    axesList(j)=ax;
    plot(ax,saved.time,values(:,j));
    if isError
        yline(ax,limits(j),'--');
        yline(ax,-limits(j),'--');
        yline(ax,0,':');
    else
        yline(ax,saved.truth(j),'--',sprintf('Giá trị thật %g',saved.truth(j)));
        yline(ax,0,':');
    end
    if ~isempty(alignIdx)
        xline(ax,saved.time(alignIdx),':','Căn chỉnh xong');
    end
    xline(ax,5,'-.','Bắt đầu cơ động');
    xlim(ax,[0 saved.time(end)]);
    grid(ax,'on');
    xlabel(ax,'Thời gian từ lúc khởi tạo (giây)');
    ylabel(ax,labels(j));
end
linkaxes(axesList,'x');
end

function label = describeFirstDvl(time,index)
label='Chưa chấp nhận mẫu DVL nào';
if ~isempty(index)
    label=sprintf('Chấp nhận mẫu DVL đầu tiên ở giây %.2f',time(index));
end
end

function printSummary(summary,checkpoints)
passed=compose("%d/%d",summary.Passed30,summary.Runs);
medianTime=compose("%.2f",summary.MedianStableFrom_s_5);
p95Time=compose("%.2f",summary.P95StableFrom_s_5);
medianTime(isinf(summary.MedianStableFrom_s_5))="Chua dat";
p95Time(isinf(summary.P95StableFrom_s_5))="Chua dat";
fprintf('\nHoi tu dong thoi ca bon tham so trong 30 giay\n');
disp(table(summary.Scenario,passed,medianTime,p95Time,summary.Verdict, ...
    'VariableNames',{'Scenario','PassedRuns','Median_s','P95_s','Verdict'}));

final=checkpoints(checkpoints.Time_s==30,:);
errorP95=round(final{:,{'P95Abs_1','P95Abs_2','P95Abs_3','P95Abs_4'}},3);
fprintf('Sai so tuyet doi P95 tai giay 30\n');
disp(table(final.Scenario,errorP95(:,1),errorP95(:,2),errorP95(:,3),errorP95(:,4), ...
    'VariableNames',{'Scenario','Roll_deg','Pitch_deg','Yaw_deg','Scale_pp'}));
end
