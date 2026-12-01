/*
 * set_timer_resolution.c
 *
 * C-MEX function to configure Windows High-Resolution Kernel Timer (0.5 - 1.0 ms)
 * and disable Windows 11 Power Throttling timer-resolution suppression for MATLAB.
 *
 * Usage in MATLAB:
 *   set_timer_resolution(1);   % Enable 1 ms (and 0.5 ms NT kernel) timer resolution
 *   set_timer_resolution(0);   % Restore default timer resolution
 */

#include "mex.h"
#include <windows.h>

typedef UINT (WINAPI *PFN_timeBeginPeriod)(UINT uPeriod);
typedef UINT (WINAPI *PFN_timeEndPeriod)(UINT uPeriod);
typedef LONG (WINAPI *PFN_NtSetTimerResolution)(ULONG DesiredResolution, BOOLEAN SetResolution, PULONG CurrentResolution);

/* Windows 10/11 ProcessPowerThrottling structures */
#ifndef PROCESS_POWER_THROTTLING_CURRENT_VERSION
#define PROCESS_POWER_THROTTLING_CURRENT_VERSION 1
#endif
#ifndef PROCESS_POWER_THROTTLING_EXECUTION_SPEED
#define PROCESS_POWER_THROTTLING_EXECUTION_SPEED 0x1
#endif
#ifndef PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION
#define PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION 0x4
#endif

typedef struct _MY_PROCESS_POWER_THROTTLING_STATE {
    ULONG Version;
    ULONG ControlMask;
    ULONG StateMask;
} MY_PROCESS_POWER_THROTTLING_STATE;

typedef BOOL (WINAPI *PFN_SetProcessInformation)(
    HANDLE hProcess,
    int ProcessInformationClass,
    LPVOID ProcessInformation,
    DWORD ProcessInformationSize
);

static UINT s_active_period = 0;
static HMODULE s_hWinMM = NULL;
static PFN_timeBeginPeriod s_pTimeBeginPeriod = NULL;
static PFN_timeEndPeriod   s_pTimeEndPeriod   = NULL;

static void cleanup_timer(void)
{
    if (s_active_period > 0 && s_pTimeEndPeriod != NULL) {
        s_pTimeEndPeriod(s_active_period);
        s_active_period = 0;
    }
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
    int req_period = 1;
    HMODULE hKernel32, hNtdll;
    PFN_SetProcessInformation pSetProcessInfo;
    PFN_NtSetTimerResolution  pNtSetTimerRes;
    ULONG cur_res = 0;

    (void)nlhs;
    (void)plhs;

    if (nrhs >= 1 && mxIsNumeric(prhs[0]) && !mxIsEmpty(prhs[0])) {
        req_period = (int)mxGetScalar(prhs[0]);
    }

    if (s_hWinMM == NULL) {
        s_hWinMM = LoadLibraryA("winmm.dll");
        if (s_hWinMM != NULL) {
            s_pTimeBeginPeriod = (PFN_timeBeginPeriod)GetProcAddress(s_hWinMM, "timeBeginPeriod");
            s_pTimeEndPeriod   = (PFN_timeEndPeriod)GetProcAddress(s_hWinMM, "timeEndPeriod");
        }
        mexAtExit(cleanup_timer);
    }

    if (req_period > 0) {
        /* 1. Disable Windows 11 PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION (ProcessPowerThrottling = 4) */
        hKernel32 = GetModuleHandleA("kernel32.dll");
        if (hKernel32 != NULL) {
            pSetProcessInfo = (PFN_SetProcessInformation)GetProcAddress(hKernel32, "SetProcessInformation");
            if (pSetProcessInfo != NULL) {
                MY_PROCESS_POWER_THROTTLING_STATE state;
                state.Version     = PROCESS_POWER_THROTTLING_CURRENT_VERSION;
                state.ControlMask = PROCESS_POWER_THROTTLING_EXECUTION_SPEED |
                                    PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION;
                state.StateMask   = 0; /* 0 = Disable both execution throttling and timer resolution suppression */
                pSetProcessInfo(GetCurrentProcess(), 4 /* ProcessPowerThrottling */, &state, sizeof(state));
            }
        }

        /* 2. Boost process & thread priority to prevent Windows scheduler preemption spikes */
        SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);

        /* 3. Request 1 ms timer via winmm.dll */
        if (s_active_period > 0 && s_pTimeEndPeriod != NULL) {
            s_pTimeEndPeriod(s_active_period);
        }
        s_active_period = (UINT)req_period;
        if (s_pTimeBeginPeriod != NULL) {
            s_pTimeBeginPeriod(s_active_period);
        }

        /* 4. Request 0.5 ms (5000 x 100ns) kernel clock interrupt via ntdll.dll */
        hNtdll = GetModuleHandleA("ntdll.dll");
        if (hNtdll != NULL) {
            pNtSetTimerRes = (PFN_NtSetTimerResolution)GetProcAddress(hNtdll, "NtSetTimerResolution");
            if (pNtSetTimerRes != NULL) {
                pNtSetTimerRes(5000UL, TRUE, &cur_res);
            }
        }
    } else {
        cleanup_timer();
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_NORMAL);
        SetPriorityClass(GetCurrentProcess(), NORMAL_PRIORITY_CLASS);
        hNtdll = GetModuleHandleA("ntdll.dll");
        if (hNtdll != NULL) {
            pNtSetTimerRes = (PFN_NtSetTimerResolution)GetProcAddress(hNtdll, "NtSetTimerResolution");
            if (pNtSetTimerRes != NULL) {
                pNtSetTimerRes(5000UL, FALSE, &cur_res);
            }
        }
    }
}
