using System;
using System.Runtime.InteropServices;

namespace C2000Hil
{
    public class Win32Port
    {
        private const uint GENERIC_READ = 0x80000000;
        private const uint GENERIC_WRITE = 0x40000000;
        private const uint OPEN_EXISTING = 3;
        private const uint PURGE_TXABORT = 0x0001;
        private const uint PURGE_RXABORT = 0x0002;
        private const uint PURGE_TXCLEAR = 0x0004;
        private const uint PURGE_RXCLEAR = 0x0008;
        private const uint HIGH_PRIORITY_CLASS = 0x00000080;
        private const uint NORMAL_PRIORITY_CLASS = 0x00000020;
        private static readonly IntPtr INVALID_HANDLE_VALUE = new IntPtr(-1);

        [StructLayout(LayoutKind.Sequential)]
        private struct DCB
        {
            public uint DCBlength;
            public uint BaudRate;
            public uint Flags;
            public ushort wReserved;
            public ushort XonLim;
            public ushort XoffLim;
            public byte ByteSize;
            public byte Parity;
            public byte StopBits;
            public sbyte XonChar;
            public sbyte XoffChar;
            public sbyte ErrorChar;
            public sbyte EofChar;
            public sbyte EvtChar;
            public ushort wReserved1;
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct COMMTIMEOUTS
        {
            public uint ReadIntervalTimeout;
            public uint ReadTotalTimeoutMultiplier;
            public uint ReadTotalTimeoutConstant;
            public uint WriteTotalTimeoutMultiplier;
            public uint WriteTotalTimeoutConstant;
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct PROCESS_POWER_THROTTLING_STATE
        {
            public uint Version;
            public uint ControlMask;
            public uint StateMask;
        }

        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern IntPtr CreateFileW(
            string lpFileName,
            uint dwDesiredAccess,
            uint dwShareMode,
            IntPtr lpSecurityAttributes,
            uint dwCreationDisposition,
            uint dwFlagsAndAttributes,
            IntPtr hTemplateFile);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool CloseHandle(IntPtr hObject);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool SetupComm(IntPtr hFile, uint dwInQueue, uint dwOutQueue);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool GetCommState(IntPtr hFile, ref DCB lpDCB);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool SetCommState(IntPtr hFile, ref DCB lpDCB);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool SetCommTimeouts(IntPtr hFile, ref COMMTIMEOUTS lpCommTimeouts);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool PurgeComm(IntPtr hFile, uint dwFlags);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool WriteFile(
            IntPtr hFile,
            byte[] lpBuffer,
            uint nNumberOfBytesToWrite,
            out uint lpNumberOfBytesWritten,
            IntPtr lpOverlapped);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool ReadFile(
            IntPtr hFile,
            byte[] lpBuffer,
            uint nNumberOfBytesToRead,
            out uint lpNumberOfBytesRead,
            IntPtr lpOverlapped);

        [DllImport("kernel32.dll")]
        private static extern IntPtr GetCurrentProcess();

        [DllImport("kernel32.dll")]
        private static extern IntPtr GetCurrentThread();

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool SetPriorityClass(IntPtr hProcess, uint dwPriorityClass);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool SetThreadPriority(IntPtr hThread, int nPriority);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool SetProcessInformation(
            IntPtr hProcess,
            int ProcessInformationClass,
            ref PROCESS_POWER_THROTTLING_STATE ProcessInformation,
            uint ProcessInformationSize);

        [DllImport("winmm.dll", EntryPoint = "timeBeginPeriod")]
        private static extern uint TimeBeginPeriod(uint uPeriod);

        [DllImport("winmm.dll", EntryPoint = "timeEndPeriod")]
        private static extern uint TimeEndPeriod(uint uPeriod);

        [DllImport("ntdll.dll", EntryPoint = "NtSetTimerResolution")]
        private static extern int NtSetTimerResolution(uint desiredResolution, bool setResolution, out uint currentResolution);

        private static IntPtr _hComm = INVALID_HANDLE_VALUE;
        private static uint _currentTimeoutMs = 8;
        private static readonly byte[] _rxChunk = new byte[512];

        public Win32Port()
        {
        }

        public double SetTimerResolution(int periodMs)
        {
            uint curRes100ns = 156250;
            try
            {
                if (periodMs > 0)
                {
                    // 1. Tắt cờ PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION (0x4) và EXECUTION_SPEED (0x1) trên Windows 11
                    PROCESS_POWER_THROTTLING_STATE state = new PROCESS_POWER_THROTTLING_STATE();
                    state.Version = 1;
                    state.ControlMask = 0x1U | 0x4U;
                    state.StateMask = 0U;
                    SetProcessInformation(GetCurrentProcess(), 4, ref state, (uint)Marshal.SizeOf(typeof(PROCESS_POWER_THROTTLING_STATE)));

                    // 2. Nâng độ ưu tiên tiến trình và luồng chính MATLAB lên mức cao nhất (chống OS Preemption)
                    SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
                    SetThreadPriority(GetCurrentThread(), 2); // THREAD_PRIORITY_HIGHEST

                    // 3. Yêu cầu độ phân giải 1 ms qua winmm.dll và 0.5 ms (5000 x 100ns) qua ntdll.dll
                    TimeBeginPeriod((uint)periodMs);
                    NtSetTimerResolution(5000U, true, out curRes100ns);
                }
                else
                {
                    TimeEndPeriod(1U);
                    NtSetTimerResolution(5000U, false, out curRes100ns);
                    SetThreadPriority(GetCurrentThread(), 0); // THREAD_PRIORITY_NORMAL
                    SetPriorityClass(GetCurrentProcess(), NORMAL_PRIORITY_CLASS);
                }
            }
            catch { }
            return (double)curRes100ns * 0.1; // Trả về độ phân giải thực tế theo microsecond (us)
        }

        private void ApplyTimeouts(uint timeoutMs)
        {
            if (_hComm == INVALID_HANDLE_VALUE || _hComm == IntPtr.Zero) return;
            _currentTimeoutMs = (timeoutMs > 0) ? timeoutMs : 8U;
            COMMTIMEOUTS timeouts = new COMMTIMEOUTS();
            timeouts.ReadIntervalTimeout = 0;
            timeouts.ReadTotalTimeoutMultiplier = 0;
            timeouts.ReadTotalTimeoutConstant = _currentTimeoutMs;
            timeouts.WriteTotalTimeoutMultiplier = 0;
            timeouts.WriteTotalTimeoutConstant = 50;
            SetCommTimeouts(_hComm, ref timeouts);
        }

        public bool Open(string portName, int baudRate, int readTimeoutMs)
        {
            SetTimerResolution(1);
            Close();

            string devPath = portName.StartsWith("\\\\.\\") ? portName : ("\\\\.\\" + portName);
            _hComm = CreateFileW(devPath, GENERIC_READ | GENERIC_WRITE, 0, IntPtr.Zero, OPEN_EXISTING, 0, IntPtr.Zero);
            if (_hComm == INVALID_HANDLE_VALUE || _hComm == IntPtr.Zero)
            {
                _hComm = INVALID_HANDLE_VALUE;
                return false;
            }

            SetupComm(_hComm, 4096, 4096);

            DCB dcb = new DCB();
            dcb.DCBlength = (uint)Marshal.SizeOf(typeof(DCB));
            if (!GetCommState(_hComm, ref dcb))
            {
                Close();
                return false;
            }

            dcb.BaudRate = (uint)baudRate;
            dcb.ByteSize = 8;
            dcb.Parity = 0;
            dcb.StopBits = 0;
            dcb.Flags = 0x00000001U; // fBinary = 1, no flow control

            if (!SetCommState(_hComm, ref dcb))
            {
                Close();
                return false;
            }

            ApplyTimeouts((uint)(readTimeoutMs > 0 ? readTimeoutMs : 8));
            PurgeComm(_hComm, PURGE_TXABORT | PURGE_RXABORT | PURGE_TXCLEAR | PURGE_RXCLEAR);
            return true;
        }

        public bool Write(byte[] txData)
        {
            if (_hComm == INVALID_HANDLE_VALUE || _hComm == IntPtr.Zero || txData == null)
            {
                return false;
            }
            uint written = 0;
            return WriteFile(_hComm, txData, (uint)txData.Length, out written, IntPtr.Zero) && (written == (uint)txData.Length);
        }

        public byte[] Read(int rxCount, int timeoutMs)
        {
            if (_hComm == INVALID_HANDLE_VALUE || _hComm == IntPtr.Zero || rxCount <= 0)
            {
                return new byte[0];
            }
            if (timeoutMs > 0 && (uint)timeoutMs != _currentTimeoutMs)
            {
                ApplyTimeouts((uint)timeoutMs);
            }

            byte[] result = new byte[rxCount];
            int totalRead = 0;
            while (totalRead < rxCount)
            {
                uint nRead = 0;
                uint needed = (uint)(rxCount - totalRead);
                if (needed > (uint)_rxChunk.Length) needed = (uint)_rxChunk.Length;
                if (!ReadFile(_hComm, _rxChunk, needed, out nRead, IntPtr.Zero))
                {
                    break;
                }
                if (nRead == 0)
                {
                    break;
                }
                Buffer.BlockCopy(_rxChunk, 0, result, totalRead, (int)nRead);
                totalRead += (int)nRead;
            }

            if (totalRead < rxCount)
            {
                byte[] partial = new byte[totalRead];
                if (totalRead > 0)
                {
                    Buffer.BlockCopy(result, 0, partial, 0, totalRead);
                }
                return partial;
            }
            return result;
        }

        public byte[] Transceive(byte[] txData, int rxCount, int timeoutMs)
        {
            if (!Write(txData))
            {
                return new byte[0];
            }
            return Read(rxCount, timeoutMs);
        }

        public void Flush()
        {
            if (_hComm != INVALID_HANDLE_VALUE && _hComm != IntPtr.Zero)
            {
                PurgeComm(_hComm, PURGE_TXABORT | PURGE_RXABORT | PURGE_TXCLEAR | PURGE_RXCLEAR);
            }
        }

        public void Close()
        {
            if (_hComm != INVALID_HANDLE_VALUE && _hComm != IntPtr.Zero)
            {
                try { CloseHandle(_hComm); } catch { }
                _hComm = INVALID_HANDLE_VALUE;
            }
        }
    }
}

