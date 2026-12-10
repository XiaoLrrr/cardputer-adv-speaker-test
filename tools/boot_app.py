#!/usr/bin/env python3
"""用 Win32 DCB 直接控制 DTR/RTS，把芯片从 ROM download 模式复位进正常启动

背景
----
ESP32-S3 的 USB-Serial/JTAG 内置桥: RTS -> EN, DTR -> GPIO0。
esptool 刷完固件后常把 DTR(GPIO0) 留在低电平，芯片一复位就进 ROM download
模式（串口只打印 "waiting for download"），应用固件根本不跑。

pyserial 在这里不可靠: 打开端口时会先把 DTR/RTS 都拉高，且 Windows 的
usbser.sys 只在 RTS 变化时才把 DTR 的新值一起下发。所以这里用 DCB 的
fDtrControl / fRtsControl 一次性写清两条线。

用法:
    python tools/boot_app.py COM52
"""
import ctypes
import sys
import time
from ctypes import wintypes

from serial_read import DCB, COMMTIMEOUTS, kernel32, open_port

GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = wintypes.HANDLE(-1).value

DTR_CONTROL_DISABLE = 0
DTR_CONTROL_ENABLE = 1
RTS_CONTROL_DISABLE = 0
RTS_CONTROL_ENABLE = 1


def open_raw(port: str, dtr: bool, rts: bool):
    path = f"\\\\.\\{port}"
    h = kernel32.CreateFileW(path, GENERIC_READ | GENERIC_WRITE, 0, None,
                             OPEN_EXISTING, 0, None)
    if h == INVALID_HANDLE_VALUE:
        raise OSError(ctypes.get_last_error(), f"CreateFile({path}) failed")
    dcb = DCB()
    dcb.DCBlength = ctypes.sizeof(DCB)
    kernel32.GetCommState(h, ctypes.byref(dcb))
    dcb.BaudRate = 115200
    dcb.ByteSize = 8
    dcb.Parity = 0
    dcb.StopBits = 0
    dcb.fBinary = 1
    dcb.fDtrControl = DTR_CONTROL_ENABLE if dtr else DTR_CONTROL_DISABLE
    dcb.fRtsControl = RTS_CONTROL_ENABLE if rts else RTS_CONTROL_DISABLE
    kernel32.SetCommState(h, ctypes.byref(dcb))   # 一次写入两条线的状态
    to = COMMTIMEOUTS()
    to.ReadIntervalTimeout = 0xFFFFFFFF
    to.ReadTotalTimeoutConstant = 100
    to.WriteTotalTimeoutConstant = 1000
    kernel32.SetCommTimeouts(h, ctypes.byref(to))
    return h


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else "COM100"
    # GPIO0=高(DTR 不置位), EN=低(RTS 置位) -> 复位
    h = open_raw(port, dtr=False, rts=True)
    time.sleep(0.25)
    # EN 释放, GPIO0 仍为高 -> 正常启动
    dcb = DCB()
    dcb.DCBlength = ctypes.sizeof(DCB)
    kernel32.GetCommState(h, ctypes.byref(dcb))
    dcb.fRtsControl = RTS_CONTROL_DISABLE
    dcb.fDtrControl = DTR_CONTROL_DISABLE
    kernel32.SetCommState(h, ctypes.byref(dcb))
    time.sleep(0.3)
    kernel32.CloseHandle(h)
    print(f"{port}: EN pulse with GPIO0 high -> app boot")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
