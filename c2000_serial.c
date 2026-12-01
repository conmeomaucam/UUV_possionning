/*
 * c2000_serial.c
 *
 * Direct Win32 C-MEX Serial Driver for TI C2000 100 Hz Closed-Loop HIL.
 * Bypasses MATLAB's serialport / asyncio / OutputStream.drain() / drawnow('limitrate').
 *
 * Supported commands:
 *   c2000_serial('open', 'COM17', 921600)
 *   c2000_serial('write', uint8(txFrame))
 *   rxFrame = c2000_serial('read', 104, 8)
 *   rxFrame = c2000_serial('transceive', uint8(txFrame), 104, 8)
 *   c2000_serial('flush')
 *   c2000_serial('close')
 */

#include "mex.h"
#include <windows.h>
#include <string.h>
#include <stdio.h>

static HANDLE s_hComm = INVALID_HANDLE_VALUE;
static DWORD  s_currentTimeoutMs = 20;

static void close_serial_port(void)
{
    if (s_hComm != INVALID_HANDLE_VALUE && s_hComm != NULL) {
        CloseHandle(s_hComm);
        s_hComm = INVALID_HANDLE_VALUE;
    }
}

static void apply_timeout(DWORD timeoutMs)
{
    COMMTIMEOUTS timeouts;
    if (s_hComm == INVALID_HANDLE_VALUE || timeoutMs == s_currentTimeoutMs) {
        return;
    }
    s_currentTimeoutMs = timeoutMs;
    memset(&timeouts, 0, sizeof(timeouts));
    timeouts.ReadIntervalTimeout         = 0;
    timeouts.ReadTotalTimeoutMultiplier  = 0;
    timeouts.ReadTotalTimeoutConstant    = (timeoutMs > 0) ? timeoutMs : 20;
    timeouts.WriteTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant   = 50;
    SetCommTimeouts(s_hComm, &timeouts);
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
    char cmd[32];

    if (nrhs < 1 || !mxIsChar(prhs[0])) {
        mexErrMsgIdAndTxt("c2000_serial:InvalidArgs", "First argument must be a command string ('open', 'write', 'read', 'transceive', 'flush', 'close').");
    }

    mxGetString(prhs[0], cmd, sizeof(cmd));

    /* ---------------------------------------------------------------------
     * 1. WRITE: c2000_serial('write', uint8(txFrame))
     * --------------------------------------------------------------------- */
    if (cmd[0] == 'w' || cmd[0] == 'W') {
        const unsigned char *txBuf;
        DWORD nToWrite, nWritten = 0;

        if (s_hComm == INVALID_HANDLE_VALUE) {
            mexErrMsgIdAndTxt("c2000_serial:NotOpen", "Serial port is not open.");
        }
        if (nrhs < 2 || !mxIsUint8(prhs[1])) {
            mexErrMsgIdAndTxt("c2000_serial:InvalidWriteData", "Second argument to 'write' must be a uint8 array.");
        }

        txBuf    = (const unsigned char *)mxGetData(prhs[1]);
        nToWrite = (DWORD)mxGetNumberOfElements(prhs[1]);

        if (!WriteFile(s_hComm, txBuf, nToWrite, &nWritten, NULL) || nWritten != nToWrite) {
            mexErrMsgIdAndTxt("c2000_serial:WriteFailed", "Win32 WriteFile failed on serial port.");
        }
        return;
    }

    /* ---------------------------------------------------------------------
     * 2. READ: rxFrame = c2000_serial('read', FRAME_BYTES, READ_TIMEOUT_MS)
     * --------------------------------------------------------------------- */
    if (cmd[0] == 'r' || cmd[0] == 'R') {
        DWORD nRequested = 104;
        DWORD timeoutMs  = s_currentTimeoutMs;
        DWORD totalRead  = 0;
        unsigned char tempBuf[512];
        unsigned char *outPtr;

        if (s_hComm == INVALID_HANDLE_VALUE) {
            mexErrMsgIdAndTxt("c2000_serial:NotOpen", "Serial port is not open.");
        }
        if (nrhs >= 2 && mxIsNumeric(prhs[1])) {
            nRequested = (DWORD)mxGetScalar(prhs[1]);
        }
        if (nrhs >= 3 && mxIsNumeric(prhs[2])) {
            timeoutMs = (DWORD)mxGetScalar(prhs[2]);
            apply_timeout(timeoutMs);
        }

        while (totalRead < nRequested) {
            DWORD nRead = 0;
            DWORD needed = nRequested - totalRead;
            if (needed > sizeof(tempBuf)) {
                needed = sizeof(tempBuf);
            }
            if (!ReadFile(s_hComm, tempBuf + totalRead, needed, &nRead, NULL)) {
                break;
            }
            if (nRead == 0) {
                break; /* Timeout */
            }
            totalRead += nRead;
        }

        plhs[0] = mxCreateNumericMatrix(1, (mwSize)totalRead, mxUINT8_CLASS, mxREAL);
        if (totalRead > 0) {
            outPtr = (unsigned char *)mxGetData(plhs[0]);
            memcpy(outPtr, tempBuf, (size_t)totalRead);
        }
        return;
    }

    /* ---------------------------------------------------------------------
     * 3. TRANSCEIVE: rxFrame = c2000_serial('transceive', uint8(txFrame), FRAME_BYTES, READ_TIMEOUT_MS)
     * --------------------------------------------------------------------- */
    if (cmd[0] == 't' || cmd[0] == 'T') {
        const unsigned char *txBuf;
        DWORD nToWrite, nWritten = 0;
        DWORD nRequested = 104;
        DWORD timeoutMs  = s_currentTimeoutMs;
        DWORD totalRead  = 0;
        unsigned char tempBuf[512];
        unsigned char *outPtr;

        if (s_hComm == INVALID_HANDLE_VALUE) {
            mexErrMsgIdAndTxt("c2000_serial:NotOpen", "Serial port is not open.");
        }
        if (nrhs < 2 || !mxIsUint8(prhs[1])) {
            mexErrMsgIdAndTxt("c2000_serial:InvalidWriteData", "Second argument to 'transceive' must be a uint8 array.");
        }
        if (nrhs >= 3 && mxIsNumeric(prhs[2])) {
            nRequested = (DWORD)mxGetScalar(prhs[2]);
        }
        if (nrhs >= 4 && mxIsNumeric(prhs[3])) {
            timeoutMs = (DWORD)mxGetScalar(prhs[3]);
            apply_timeout(timeoutMs);
        }

        txBuf    = (const unsigned char *)mxGetData(prhs[1]);
        nToWrite = (DWORD)mxGetNumberOfElements(prhs[1]);

        if (!WriteFile(s_hComm, txBuf, nToWrite, &nWritten, NULL) || nWritten != nToWrite) {
            plhs[0] = mxCreateNumericMatrix(1, 0, mxUINT8_CLASS, mxREAL);
            return;
        }

        while (totalRead < nRequested) {
            DWORD nRead = 0;
            DWORD needed = nRequested - totalRead;
            if (needed > sizeof(tempBuf)) {
                needed = sizeof(tempBuf);
            }
            if (!ReadFile(s_hComm, tempBuf + totalRead, needed, &nRead, NULL)) {
                break;
            }
            if (nRead == 0) {
                break;
            }
            totalRead += nRead;
        }

        plhs[0] = mxCreateNumericMatrix(1, (mwSize)totalRead, mxUINT8_CLASS, mxREAL);
        if (totalRead > 0) {
            outPtr = (unsigned char *)mxGetData(plhs[0]);
            memcpy(outPtr, tempBuf, (size_t)totalRead);
        }
        return;
    }

    /* ---------------------------------------------------------------------
     * 4. OPEN: c2000_serial('open', PORT, BAUD)
     * --------------------------------------------------------------------- */
    if (cmd[0] == 'o' || cmd[0] == 'O') {
        char portArg[64];
        char fullPortPath[80];
        DWORD baudRate = 921600;
        DCB dcb;
        COMMTIMEOUTS timeouts;

        if (nrhs < 2 || !mxIsChar(prhs[1])) {
            mexErrMsgIdAndTxt("c2000_serial:InvalidPort", "Port name string (e.g. 'COM17') is required.");
        }
        mxGetString(prhs[1], portArg, sizeof(portArg));
        if (nrhs >= 3 && mxIsNumeric(prhs[2])) {
            baudRate = (DWORD)mxGetScalar(prhs[2]);
        }

        close_serial_port();
        mexAtExit(close_serial_port);

        if (strncmp(portArg, "\\\\.\\", 4) == 0) {
            strncpy(fullPortPath, portArg, sizeof(fullPortPath) - 1);
            fullPortPath[sizeof(fullPortPath) - 1] = '\0';
        } else {
            sprintf(fullPortPath, "\\\\.\\%s", portArg);
        }

        s_hComm = CreateFileA(
            fullPortPath,
            GENERIC_READ | GENERIC_WRITE,
            0,
            NULL,
            OPEN_EXISTING,
            0, /* Synchronous I/O (no FILE_FLAG_OVERLAPPED overhead) */
            NULL
        );

        if (s_hComm == INVALID_HANDLE_VALUE) {
            DWORD err = GetLastError();
            mexErrMsgIdAndTxt("c2000_serial:OpenFailed",
                              "Cannot open serial port %s (Win32 Error %lu). Close any other terminal/serialport holding the port.",
                              portArg, (unsigned long)err);
        }

        SetupComm(s_hComm, 4096, 4096);

        memset(&dcb, 0, sizeof(dcb));
        dcb.DCBlength = sizeof(dcb);
        if (!GetCommState(s_hComm, &dcb)) {
            close_serial_port();
            mexErrMsgIdAndTxt("c2000_serial:GetCommStateFailed", "GetCommState failed on %s.", portArg);
        }

        dcb.BaudRate        = baudRate;
        dcb.ByteSize        = 8;
        dcb.Parity          = NOPARITY;
        dcb.StopBits        = ONESTOPBIT;
        dcb.fBinary         = TRUE;
        dcb.fParity         = FALSE;
        dcb.fOutxCtsFlow    = FALSE;
        dcb.fOutxDsrFlow    = FALSE;
        dcb.fDtrControl     = DTR_CONTROL_DISABLE;
        dcb.fRtsControl     = RTS_CONTROL_DISABLE;
        dcb.fOutX           = FALSE;
        dcb.fInX            = FALSE;
        dcb.fErrorChar      = FALSE;
        dcb.fNull           = FALSE;
        dcb.fAbortOnError   = FALSE;

        if (!SetCommState(s_hComm, &dcb)) {
            close_serial_port();
            mexErrMsgIdAndTxt("c2000_serial:SetCommStateFailed", "SetCommState (%lu bps) failed on %s.", (unsigned long)baudRate, portArg);
        }

        s_currentTimeoutMs = 20;
        memset(&timeouts, 0, sizeof(timeouts));
        timeouts.ReadIntervalTimeout         = 0;
        timeouts.ReadTotalTimeoutMultiplier  = 0;
        timeouts.ReadTotalTimeoutConstant    = s_currentTimeoutMs;
        timeouts.WriteTotalTimeoutMultiplier = 0;
        timeouts.WriteTotalTimeoutConstant   = 50;

        if (!SetCommTimeouts(s_hComm, &timeouts)) {
            close_serial_port();
            mexErrMsgIdAndTxt("c2000_serial:SetCommTimeoutsFailed", "SetCommTimeouts failed on %s.", portArg);
        }

        PurgeComm(s_hComm, PURGE_TXABORT | PURGE_RXABORT | PURGE_TXCLEAR | PURGE_RXCLEAR);
        return;
    }

    /* ---------------------------------------------------------------------
     * 5. FLUSH: c2000_serial('flush')
     * --------------------------------------------------------------------- */
    if (cmd[0] == 'f' || cmd[0] == 'F') {
        if (s_hComm != INVALID_HANDLE_VALUE) {
            PurgeComm(s_hComm, PURGE_TXABORT | PURGE_RXABORT | PURGE_TXCLEAR | PURGE_RXCLEAR);
        }
        return;
    }

    /* ---------------------------------------------------------------------
     * 6. CLOSE: c2000_serial('close')
     * --------------------------------------------------------------------- */
    if (cmd[0] == 'c' || cmd[0] == 'C') {
        close_serial_port();
        return;
    }

    mexErrMsgIdAndTxt("c2000_serial:UnknownCmd", "Unknown command '%s'.", cmd);
}

