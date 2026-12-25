"""CAN FD 周期收发使用的 Windows 高分辨率定时器。"""

import ctypes as C
from ctypes.wintypes import BOOL, DWORD, HANDLE, LONG, LPCWSTR
from math import ceil
from time import perf_counter


kernel = C.WinDLL("kernel32", use_last_error=True)


def bind(name, result, *arguments):
    function = getattr(kernel, name)
    function.restype = result
    function.argtypes = arguments
    return function


create_timer = bind("CreateWaitableTimerExW", HANDLE, C.c_void_p, LPCWSTR, DWORD, DWORD)
set_timer = bind("SetWaitableTimer", BOOL, HANDLE, C.POINTER(C.c_longlong), LONG,
                 C.c_void_p, C.c_void_p, BOOL)
wait_single = bind("WaitForSingleObject", DWORD, HANDLE, DWORD)
close_handle = bind("CloseHandle", BOOL, HANDLE)

CREATE_WAITABLE_TIMER_HIGH_RESOLUTION = 2
TIMER_MODIFY_STATE = 2
SYNCHRONIZE = 0x100000
INFINITE = 0xFFFFFFFF


class WinCycleTimer:
    def __init__(self):
        self.timer = create_timer(None, None, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                  TIMER_MODIFY_STATE | SYNCHRONIZE)
        if not self.timer:
            raise C.WinError(C.get_last_error())

    def arm_until(self, deadline):
        """按单调时钟设置到期时间，已到期则无需等待。"""
        remaining = deadline - perf_counter()
        if remaining <= 0:
            return False
        # 负值为相对到期时间，单位 100 ns；每次按本轮剩余时间设置一次。
        due = C.c_longlong(-ceil(remaining * 10_000_000))
        if not set_timer(self.timer, C.byref(due), 0, None, None, False):
            raise C.WinError(C.get_last_error())
        return True

    def wait_until(self, deadline):
        if self.arm_until(deadline) and wait_single(self.timer, INFINITE) == 0xFFFFFFFF:
            raise C.WinError(C.get_last_error())

    def close(self):
        close_handle(self.timer)
