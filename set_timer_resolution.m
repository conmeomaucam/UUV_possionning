function actual_res_us = set_timer_resolution(period_ms)
%SET_TIMER_RESOLUTION Khoa do phan giai bo dinh thoi Windows Kernel 1ms / 0.5ms.
%   set_timer_resolution(1)  -> Bat High-Resolution Timer (1ms WinMM / 0.5ms NtSetTimerResolution)
%                               va tat Windows 11 Power Throttling (IGNORE_TIMER_RESOLUTION).
%   set_timer_resolution(0)  -> Khoi phuc mac dinh khi ket thuc mo phong.
%
%   Luu y: Neu da bien dich file MEX (set_timer_resolution.mexw64), MATLAB se tu dong
%   uu tien goi bản C-MEX. Neu may chua cai C Compiler cho MEX, file .m nay se
%   goi truc tiep Win32 API (kernel32.dll / winmm.dll / ntdll.dll) qua C2000HilPort.dll.

    persistent portObj
    if isempty(portObj)
        this_dir = fileparts(mfilename('fullpath'));
        dll_path = fullfile(this_dir, 'C2000HilPort.dll');
        cs_path  = fullfile(this_dir, 'C2000HilPort.cs');
        if ~exist(dll_path, 'file') && exist(cs_path, 'file')
            csc_exe = 'C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe';
            if exist(csc_exe, 'file')
                system(sprintf('"%s" /target:library /optimize+ /out:"%s" "%s"', csc_exe, dll_path, cs_path));
            end
        end
        NET.addAssembly(dll_path);
        portObj = C2000Hil.Win32Port();
    end

    if nargin < 1 || isempty(period_ms)
        period_ms = 1;
    end

    res_us = double(portObj.SetTimerResolution(int32(period_ms)));
    if nargout > 0
        actual_res_us = res_us;
    end
end

