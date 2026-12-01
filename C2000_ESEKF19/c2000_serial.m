function varargout = c2000_serial(cmd, varargin)
%C2000_SERIAL Giao tiep UART Win32 Kernel truc tiep (CreateFileW / WriteFile / ReadFile)
%   c2000_serial('open', PORT, BAUD)
%   c2000_serial('open', PORT, BAUD, READ_TIMEOUT_MS)
%   c2000_serial('write', uint8(txFrame))
%   rxFrame = c2000_serial('read', FRAME_BYTES, )
%   rxFrame = c2000_serial('transceive', uint8(txFrame), FRAME_BYTES, READ_TIMEOUT_MS)
%   c2000_serial('flush')
%   c2000_serial('close')
%
%   Bo qua hoan toan lop serialport /Java / asyncio cua MATLAB, goi truc tiep
%   Win32 Kernel I/O (kernel32.dll) de dat do tre vong lap < 4.5 ms (1:1 1.00x @ 100Hz).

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
        mlock;
    end

    if nargin < 1
        error('c2000_serial: Thieu tham so lenh (''open'', ''write'', ''read'', ''transceive'', ''flush'', ''close'').');
    end

    switch lower(char(cmd))
        case 'open'
            if numel(varargin) < 2
                error('c2000_serial(''open'', PORT, BAUD): Can truyen ten cong COM va Baudrate.');
            end
            port_name  = char(varargin{1});
            baud_rate  = int32(varargin{2});
            timeout_ms = int32(100);
            if numel(varargin) >= 3 && ~isempty(varargin{3})
                timeout_ms = int32(varargin{3});
            end

            % Giai phong doi tuong serialport cu cua MATLAB neu dang giu cong COM
            try
                old_sp = serialportfind('Port', port_name);
                if ~isempty(old_sp)
                    delete(old_sp);
                end
            catch
            end

            ok = logical(portObj.Open(port_name, baud_rate, timeout_ms));
            if ~ok
                error('c2000_serial: Khong the mo cong %s (@ %d bps) qua Win32 CreateFileW. Kiem tra cap USB hoac cong COM.', port_name, baud_rate);
            end
            if nargout > 0
                varargout{1} = ok;
            end

        case 'write'
            if numel(varargin) < 1
                error('c2000_serial(''write'', txFrame): Can truyen mang uint8.');
            end
            tx_bytes = uint8(varargin{1}(:)');
            ok = logical(portObj.Write(tx_bytes));
            if nargout > 0
                varargout{1} = ok;
            end

        case 'read'
            if numel(varargin) < 1
                error('c2000_serial(''read'', nBytes, timeoutMs): Can truyen so byte can doc.');
            end
            n_bytes    = int32(varargin{1});
            timeout_ms = int32(100);
            if numel(varargin) >= 2 && ~isempty(varargin{2})
                timeout_ms = int32(varargin{2});
            end
            rx_net = portObj.Read(n_bytes, timeout_ms);
            varargout{1} = uint8(rx_net);

        case 'transceive'
            if numel(varargin) < 2
                error('c2000_serial(''transceive'', txFrame, nBytes, timeoutMs): Thieu tham so.');
            end
            tx_bytes   = uint8(varargin{1}(:)');
            n_bytes    = int32(varargin{2});
            timeout_ms = int32(100);
            if numel(varargin) >= 3 && ~isempty(varargin{3})
                timeout_ms = int32(varargin{3});
            end
            rx_net = portObj.Transceive(tx_bytes, n_bytes, timeout_ms);
            varargout{1} = uint8(rx_net);

        case 'flush'
            portObj.Flush();

        case 'close'
            portObj.Close();
            if mislocked
                munlock;
            end

        otherwise
            error('c2000_serial: Lenh khong hop le ''%s''.', char(cmd));
    end
end

