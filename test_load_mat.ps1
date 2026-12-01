$env:USERPROFILE = "C:\Users\Thinkpad"
$env:APPDATA = "C:\Users\Thinkpad\AppData\Roaming"
$env:LOCALAPPDATA = "C:\Users\Thinkpad\AppData\Local"
$env:HOMEDRIVE = "C:"
$env:HOMEPATH = "\Users\Thinkpad"
& "C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "load('ket_qua_kich_ban_2.mat'); disp(whos); if exist('wpt','var'), disp(wpt.pos.x); end; if exist('final_ekf_err_m','var'), fprintf('final_err=%.3f, dist_dive=%.1f\n', final_ekf_err_m, dist_dive); end; if exist('res','var'), disp(res); end"

