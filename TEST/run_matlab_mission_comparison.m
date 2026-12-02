function comparison = run_matlab_mission_comparison(outputDir,seed)
% Chạy hai hành trình vòng kín đã có log C2000 bằng ES-EKF trên MATLAB.
testDir = fileparts(mfilename('fullpath'));
root = fileparts(testDir);
if nargin < 1 || isempty(outputDir)
    outputDir = fullfile(testDir, 'mission_comparison_results');
end
if nargin < 2, seed = 2026; end
if ~isfolder(outputDir), mkdir(outputDir); end
oldPath = path;
restorePath = onCleanup(@() path(oldPath));
addpath(root, fullfile(root,'MISSION_PLANNER'), '-begin');
assert(strcmpi(which('run_matlab_c2000_hil_closed_loop'), ...
    fullfile(root,'run_matlab_c2000_hil_closed_loop.m')), ...
    'Hãy chạy lệnh từ thư mục gốc của dự án để dùng đúng trình chạy MATLAB.');

baselineNames = ["ket_qua_hil_c2000_vong_kin.mat","ket_qua_kich_ban_2.mat"];
caseNames = ["Hành trình 12 điểm","Kịch bản 2"];
outputNames = ["matlab_12_waypoints.mat","matlab_kich_ban_2.mat"];
[~, scenario2] = tao_quy_dao_5_pha_popup();
rows = cell(2,1);
for k = 1:2
    baseline = load(fullfile(root,baselineNames(k)), 'wpt','t','t_dive', ...
        'dist_dive','pos_true_hist','pos_est_hist','boresight_est_hist', ...
        'scale_est_hist','true_boresight','true_scale','injected_yaw_deg','init_yaw_err_deg');
    settings = struct('backend','MATLAB','use_legacy_wpt',k==1,'sim_time',3500, ...
        'seed',seed,'wpt',baseline.wpt,'true_boresight',baseline.true_boresight, ...
        'true_scale',baseline.true_scale,'injected_yaw_deg',baseline.injected_yaw_deg, ...
        'init_yaw_err_deg',baseline.init_yaw_err_deg,'Vc_init',0.5,'betaVc_deg',150);
    if k == 2
        settings.mission_info = scenario2;
        settings.Vc_init = 0.60;
    end
    fprintf('\n=== %s | %d điểm hành trình ===\n',caseNames(k),numel(settings.wpt.pos.x));
    result = run_matlab_c2000_hil_closed_loop(settings);
    assert(isequaln(result.wpt,baseline.wpt), 'Tuyến MATLAB phải khớp file C2000.');
    assert(isfinite(result.align_time_s) && all(isfinite(result.pos_est_hist),'all'), ...
        'Lượt MATLAB không hoàn thành căn chỉnh hoặc có trạng thái vị trí không hữu hạn.');
    lastFix = find(result.gnss_offered,1,'last');
    result.gnss_loss_s = NaN;
    if ~isempty(lastFix) && lastFix+20 <= numel(result.t)
        result.gnss_loss_s = result.t(lastFix+20);
    end
    baseline.dist_dive_m = baseline.dist_dive;
    [c2000Metrics, baselineTrack] = measureMission(baseline,caseNames(k),"C2000");
    [matlabMetrics, matlabTrack] = measureMission(result,caseNames(k),"MATLAB");
    save(fullfile(outputDir,outputNames(k)), 'result','settings','baselineTrack','matlabTrack', ...
        'matlabMetrics','c2000Metrics','-v7');
    rows{k} = [c2000Metrics; matlabMetrics];
    fprintf('Dừng ở %.2f giây | Điểm đang bám %d/%d | Vị trí thật cách đích %.2f m\n', ...
        result.t(end),max(result.waypoint_index),numel(result.wpt.pos.x), ...
        result.final_waypoint_distance_m);
end
comparison = vertcat(rows{:});
writetable(comparison,fullfile(outputDir,'so_sanh_vong_kin.csv'));
printComparison(comparison);
show_matlab_mission_comparison(outputDir,true);
end

function [metrics,track] = measureMission(data,name,backend)
wp = [data.wpt.pos.x(:),data.wpt.pos.y(:),data.wpt.pos.z(:)];
position = data.pos_true_hist;
trackingDistance = inf(size(data.t));
for j = 1:size(wp,1)-1
    leg = wp(j+1,:)-wp(j,:);
    fromStart = position-wp(j,:);
    fraction = min(max((fromStart*leg.')/dot(leg,leg),0),1);
    trackingDistance = min(trackingDistance,vecnorm(fromStart-fraction.*leg,2,2));
end
estimationError = vecnorm(position-data.pos_est_hist,2,2);
afterDive = data.t>=data.t_dive & data.dist_dive_m>0;
finalDistance = norm(position(end,:)-wp(end,:));
sorted = sort(trackingDistance);
drift = NaN;
if data.dist_dive_m > 0
    drift = 100*estimationError(end)/data.dist_dive_m;
end
angleError = abs(data.boresight_est_hist(end,:)-rad2deg(data.true_boresight(:)).');
scaleError = abs(data.scale_est_hist(end)-100*data.true_scale);
% Thời gian từ đầu hành trình khi cả bốn sai số vào ngưỡng tới hết lượt (ít nhất 5 s).
inLimits = all(abs(data.boresight_est_hist-rad2deg(data.true_boresight(:)).') < 0.6,2) ...
    & abs(data.scale_est_hist(:)-100*data.true_scale) < 1;
if isfield(data,'align_time_s'), inLimits(data.t < data.align_time_s) = false; end
lastOutside = find(~inLimits,1,'last');
if isempty(lastOutside), lastOutside = 0; end
stableFrom = NaN;
if lastOutside < numel(data.t) && data.t(end)-data.t(lastOutside+1) >= 5
    stableFrom = data.t(lastOutside+1);
end
stopReason = "Không có trong log";
waypoint = NaN;
arrivalRadius = NaN;
gnssLoss = NaN;
beforeGnssLoss = NaN;
afterGnssLoss = NaN;
if backend=="MATLAB"
    waypoint = double(max(data.waypoint_index));
    arrivalRadius = data.arrival_radius_m;
    stopReason = "Hết thời gian";
    if strcmp(data.stop_reason,'arrival_signal')
        stopReason = "Bộ điều khiển báo tới đích";
    end
    gnssLoss = data.gnss_loss_s;
    if isfinite(gnssLoss)
        beforeGnssLoss = sqrt(mean(estimationError(data.t<gnssLoss).^2));
        afterGnssLoss = sqrt(mean(estimationError(data.t>=gnssLoss).^2));
    end
end
passNavigation = drift<1 && all(angleError<0.6) && scaleError<1;
metrics = table(name,backend,data.t(end),waypoint,finalDistance,arrivalRadius,stopReason, ...
    sqrt(mean(trackingDistance.^2)),sorted(ceil(0.95*numel(sorted))), ...
    estimationError(end),sqrt(mean(estimationError(~afterDive).^2)), ...
    sqrt(mean(estimationError(afterDive).^2)),drift, ...
    angleError(1),angleError(2),angleError(3),scaleError,passNavigation,gnssLoss,beforeGnssLoss,afterGnssLoss, ...
    'VariableNames',{'Case','Backend','End_s','FarthestTarget','DistanceToGoal_m','ArrivalRadius_m', ...
    'StopReason','TrackRMSE_m','TrackP95_m','FinalEstimateError_m','BeforeMainDiveRMSE_m', ...
    'AfterMainDiveRMSE_m','DiveDrift_pct','RollError_deg','PitchError_deg','YawError_deg', ...
    'ScaleError_pp','NavigationLimitsMet','GnssLoss_s','BeforeGnssLossRMSE_m','AfterGnssLossRMSE_m'});
track = struct('tracking_distance_m',trackingDistance,'estimation_error_m',estimationError);
metrics.CalibrationStableFrom_s = stableFrom;
end

function printComparison(t)
fprintf('\nBÁM QUỸ ĐẠO VÀ ĐỊNH VỊ\n');
fprintf('%-22s %-8s %9s %9s %9s %9s %9s\n', ...
    'Kịch bản','Nguồn','Đích (m)','Bám P95','Định vị','Lặn (%)','Đạt lọc');
for i = 1:height(t)
    verdict = 'Chưa đạt';
    if t.NavigationLimitsMet(i), verdict = 'Đạt'; end
    fprintf('%-22s %-8s %9.2f %9.2f %9.2f %9.3f %9s\n',t.Case(i),t.Backend(i), ...
        t.DistanceToGoal_m(i),t.TrackP95_m(i),t.FinalEstimateError_m(i),t.DiveDrift_pct(i),verdict);
end
fprintf('Đích, bám quỹ đạo P95 và sai số định vị cuối đều tính bằng mét.\n');
fprintf('\nThời điểm cả ba góc và hệ số tỷ lệ cùng đạt ngưỡng đến cuối lượt (giây từ lúc xuất phát)\n');
for i = 1:height(t)
    if isfinite(t.CalibrationStableFrom_s(i))
        fprintf('%s | %s | %.2f s\n', t.Case(i), t.Backend(i), t.CalibrationStableFrom_s(i));
    else
        fprintf('%s | %s | Chưa đạt\n', t.Case(i), t.Backend(i));
    end
end
end
