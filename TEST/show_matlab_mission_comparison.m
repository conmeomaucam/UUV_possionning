function window = show_matlab_mission_comparison(outputDir,exportPlots)
% Mở đồ thị so sánh hai hành trình từ kết quả đã lưu.
testDir = fileparts(mfilename('fullpath'));
root = fileparts(testDir);
if nargin < 1 || isempty(outputDir)
    outputDir = fullfile(testDir,'mission_comparison_results');
end
if nargin < 2, exportPlots = false; end
baselines = ["ket_qua_hil_c2000_vong_kin.mat","ket_qua_kich_ban_2.mat"];
results = ["matlab_12_waypoints","matlab_kich_ban_2"];
fig = figure('Name','So sánh mô phỏng vòng kín MATLAB và C2000', ...
    'NumberTitle','off','Visible','off','Color','w','Position',[70 70 1150 730]);
tabs = uitabgroup(fig);
try
    for k = 1:numel(results)
        s = load(fullfile(outputDir,results(k)+".mat"));
        archive = fullfile(root,baselines(k));
        fields = intersect(who('-file',archive), {'t','t_dive','pos_true_hist','pos_est_hist', ...
            'vel_true_hist','vel_est_hist','sigma3_pos_hist','sigma3_vel_hist', ...
            'boresight_est_hist','scale_est_hist','true_boresight','true_scale'});
        base = load(archive,fields{:});
        r = s.result;
        selectP = plotIndices(r.t);
        selectC = plotIndices(base.t);
        t = r.t(selectP);
        position = r.pos_true_hist(selectP,:);
        estimated = r.pos_est_hist(selectP,:);
        old = base.pos_true_hist(selectC,:);
        tab = uitab(tabs,'Title',char(s.matlabMetrics.Case));
        if k==1, first = tab; end
        layout = tiledlayout(tab,2,2,'TileSpacing','compact','Padding','compact');
        title(layout,s.matlabMetrics.Case);
        subtitle(layout,sprintf('Vị trí thật cuối cách đích %.2f m | Sai số định vị cuối %.2f m', ...
            s.matlabMetrics.DistanceToGoal_m,s.matlabMetrics.FinalEstimateError_m));

        ax = nexttile(layout);
        plot(ax,r.wpt.pos.y,r.wpt.pos.x,'k:o','MarkerSize',4);
        hold(ax,'on');
        plot(ax,old(:,2),old(:,1),'Color',[0.6 0.6 0.6]);
        plot(ax,position(:,2),position(:,1),'b','LineWidth',1.4);
        plot(ax,estimated(:,2),estimated(:,1),'r--','LineWidth',1.1);
        title(ax,'Quỹ đạo trên mặt phẳng ngang');
        xlabel(ax,'Đông (m)'); ylabel(ax,'Bắc (m)'); grid(ax,'on');
        legend(ax,'Tuyến đặt','Quỹ đạo lượt C2000','Quỹ đạo thật lượt MATLAB', ...
            'Quỹ đạo ES-EKF ước lượng','Location','best','FontSize',8);

        ax = nexttile(layout);
        plot(ax,t,position(:,3),'b',t,estimated(:,3),'r--','LineWidth',1.1);
        ax.YDir = 'reverse';
        title(ax,'Độ sâu theo hành trình');
        xlabel(ax,'Thời gian mô phỏng (giây)'); ylabel(ax,'Độ sâu (m)'); grid(ax,'on');
        legend(ax,'Độ sâu thật','Độ sâu ước lượng','Location','best','FontSize',8);
        if isfinite(r.gnss_loss_s)
            xline(ax,r.gnss_loss_s,':','Ngừng cấp GNSS','HandleVisibility','off');
        end

        ax = nexttile(layout);
        plot(ax,base.t(selectC),s.baselineTrack.tracking_distance_m(selectC),'Color',[0.6 0.6 0.6]);
        hold(ax,'on');
        plot(ax,t,s.matlabTrack.tracking_distance_m(selectP),'b','LineWidth',1.1);
        title(ax,'Khoảng cách từ vị trí thật tới tuyến đặt');
        xlabel(ax,'Thời gian mô phỏng (giây)'); ylabel(ax,'Khoảng cách 3D (m)'); grid(ax,'on');
        legend(ax,'Lượt C2000','Lượt MATLAB','Location','best','FontSize',8);

        ax = nexttile(layout);
        plot(ax,base.t(selectC),s.baselineTrack.estimation_error_m(selectC),'Color',[0.6 0.6 0.6]);
        hold(ax,'on');
        plot(ax,t,s.matlabTrack.estimation_error_m(selectP),'b','LineWidth',1.1);
        title(ax,'Sai số vị trí của ES-EKF');
        xlabel(ax,'Thời gian mô phỏng (giây)'); ylabel(ax,'Sai số 3D (m)'); grid(ax,'on');
        legend(ax,'Lượt C2000','Lượt MATLAB','Location','best','FontSize',8);
        if isfinite(r.gnss_loss_s)
            xline(ax,r.gnss_loss_s,':','Ngừng cấp GNSS','HandleVisibility','off');
        end
        if exportPlots
            tabs.SelectedTab = tab;
            drawnow;
            exportgraphics(layout,fullfile(outputDir,results(k)+".png"));
        end
        for quantity = ["pos","vel","calib"]
            page = legacyTab(tabs,s.matlabMetrics.Case,base,r,quantity);
            if k==1 && quantity=="pos", first=page.Parent; end
            if exportPlots
                tabs.SelectedTab = page.Parent;
                drawnow;
                exportgraphics(page,fullfile(outputDir,results(k)+"_"+quantity+".png"));
            end
        end
    end
    tabs.SelectedTab = first;
    fig.Visible = 'on';
    figure(fig);
    drawnow;
catch problem
    close(fig);
    rethrow(problem);
end
if nargout>0, window=fig; end
end

function indices = plotIndices(t)
stride = max(1,ceil(numel(t)/5000));
indices = unique([1:stride:numel(t),numel(t)]);
end

function layout = legacyTab(tabs,mission,archive,pc,quantity)
sources = {archive,pc};
names = ["C2000 đã lưu","MATLAB sau căn chỉnh"];
axisNames = ["Bắc","Đông","Độ sâu"];
colors = 'bgm';
switch quantity
    case "pos"
        caption = "Sai số vị trí"; unit = "m"; rows = 3;
    case "vel"
        caption = "Sai số vận tốc"; unit = "m/s"; rows = 3;
    otherwise
        caption = "Hiệu chuẩn DVL"; rows = 2;
end
tab = uitab(tabs,'Title',mission+" · "+caption);
layout = tiledlayout(tab,rows,2,'TileSpacing','compact','Padding','compact');
title(layout,mission+" · "+caption);
for row = 1:rows
    axesPair = gobjects(1,2);
    for col = 1:2
        d = sources{col};
        ax = nexttile(layout); axesPair(col) = ax;
        hold(ax,'on'); grid(ax,'on'); box(ax,'on');
        if quantity=="calib"
            if row==1
                styles = 'rgb'; labels = ["Lắc ngang","Chúi","Hướng"];
                for j=1:3
                    v = d.boresight_est_hist(:,j);
                    ix = extremaIndices(v);
                    plot(ax,d.t(ix),v(ix),styles(j),'DisplayName',labels(j));
                    yline(ax,rad2deg(d.true_boresight(j)),[styles(j) '--'],'HandleVisibility','off');
                end
                ylabel(ax,'Góc lệch lắp DVL (°)');
            else
                v = d.scale_est_hist(:); ix = extremaIndices(v);
                plot(ax,d.t(ix),v(ix),'b','DisplayName','Ước lượng');
                yline(ax,100*d.true_scale,'r--','DisplayName','Giá trị thật');
                ylabel(ax,'Hệ số tỷ lệ DVL (%)');
            end
        elseif isfield(d,quantity+"_true_hist")
            e = d.(quantity+"_true_hist")(:,row) - d.(quantity+"_est_hist")(:,row);
            ix = extremaIndices(e);
            plot(ax,d.t(ix),e(ix),colors(row),'LineWidth',1.2,'DisplayName','Sai số');
            if isfield(d,"sigma3_"+quantity+"_hist")
                v = d.("sigma3_"+quantity+"_hist")(:,row); ix = extremaIndices(v);
                plot(ax,d.t(ix),v(ix),'r--','DisplayName','Biên ±3σ');
                plot(ax,d.t(ix),-v(ix),'r--','HandleVisibility','off');
            end
            ylabel(ax,axisNames(row)+" ("+unit+")");
        else
            text(ax,0.5,0.5,'Tệp C2000 thiếu số liệu vận tốc','Units','normalized', ...
                'HorizontalAlignment','center');
        end
        if ~isempty(findobj(ax,'Type','Line')), legend(ax,'Location','best'); end
        event = d.t_dive;
        if col==2, event = d.main_dive_trigger_s; end
        if isfinite(event), xline(ax,event,'k:','HandleVisibility','off'); end
        if row==1, title(ax,names(col)); end
        if row==rows, xlabel(ax,'Thời gian (s)'); end
    end
    linkaxes(axesPair,'xy');
    xlim(axesPair(1),[0 max(archive.t(end),pc.t(end))]);
end
if quantity=="calib"
    subtitle(layout,'Nét liền là ước lượng, nét đứt là giá trị thật. Vạch đứng đánh dấu mốc lặn chính của từng lượt.');
else
    subtitle(layout,'Sai số = giá trị thật trừ ước lượng. Biên ±3σ lấy từ từng tệp. Vạch đứng đánh dấu mốc lặn chính.');
end
end

function ix = extremaIndices(v)
% Giữ cả đỉnh và đáy của mỗi nhóm mẫu để các xung ngắn còn hiện trên hình.
width = max(1,ceil(numel(v)/2500));
n = floor(numel(v)/width)*width;
blocks = reshape(v(1:n),width,[]);
[~,lo] = min(blocks,[],1);
[~,hi] = max(blocks,[],1);
offset = 0:width:n-1;
ix = unique([1,offset+lo,offset+hi,n:numel(v)]);
end
