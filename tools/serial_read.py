#!/usr/bin/env python3
"""spk-verify 串口读取（Windows 专用，避免 pyserial 打开时拉 DTR/RTS 把板子复位）

Cardputer-Adv 只有 USB-Serial/JTAG 一条调试通道，pyserial 打开端口时默认
DTR=RTS=True，等于把 ESP32-S3 的 EN 拉低 -> 芯片被按在复位里，一松开又
重新枚举，句柄立刻失效。这里直接用 Win32 API，把 DTR/RTS 都设成 DISABLE，
芯片保持运行，可以正常看到开机日志和测试结果。

用法:
    python tools/serial_read.py COM100 -t 40
    python tools/serial_read.py COM100 -t 40 -s r          # 先发命令
    python tools/serial_read.py COM100 -t 60 -w VERDICT    # 收到 VERDICT 就退出
    python tools/serial_read.py COM100 -t 60 --log out.txt
"""
import argparse
import ctypes
import sys
import time
from ctypes import wintypes

GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = wintypes.HANDLE(-1).value
DTR_CONTROL_DISABLE = 0
RTS_CONTROL_DISABLE = 0
NOPARITY = 0
ONESTOPBIT = 0

kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD), ("BaudRate", wintypes.DWORD),
        ("fBinary", wintypes.DWORD, 1), ("fParity", wintypes.DWORD, 1),
        ("fOutxCtsFlow", wintypes.DWORD, 1), ("fOutxDsrFlow", wintypes.DWORD, 1),
        ("fDtrControl", wintypes.DWORD, 2), ("fDsrSensitivity", wintypes.DWORD, 1),
        ("fTXContinueOnXoff", wintypes.DWORD, 1), ("fOutX", wintypes.DWORD, 1),
        ("fInX", wintypes.DWORD, 1), ("fErrorChar", wintypes.DWORD, 1),
        ("fNull", wintypes.DWORD, 1), ("fRtsControl", wintypes.DWORD, 2),
        ("fAbortOnError", wintypes.DWORD, 1), ("fDummy2", wintypes.DWORD, 17),
        ("wReserved", wintypes.WORD), ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD), ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE), ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char), ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char), ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char), ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


def open_port(port: str, baud: int):
    path = f"\\\\.\\{port}"
    h = kernel32.CreateFileW(path, GENERIC_READ | GENERIC_WRITE, 0, None,
                             OPEN_EXISTING, 0, None)
    if h == INVALID_HANDLE_VALUE:
        raise OSError(ctypes.get_last_error(), f"CreateFile({path}) failed")
    dcb = DCB()
    dcb.DCBlength = ctypes.sizeof(DCB)
    if not kernel32.GetCommState(h, ctypes.byref(dcb)):
        raise OSError(ctypes.get_last_error(), "GetCommState failed")
    dcb.BaudRate = baud
    dcb.ByteSize = 8
    dcb.Parity = NOPARITY
    dcb.StopBits = ONESTOPBIT
    dcb.fBinary = 1
    dcb.fParity = 0
    dcb.fOutxCtsFlow = 0
    dcb.fOutxDsrFlow = 0
    dcb.fDsrSensitivity = 0
    dcb.fOutX = 0
    dcb.fInX = 0
    dcb.fDtrControl = DTR_CONTROL_DISABLE   # 关键：不动 DTR
    dcb.fRtsControl = RTS_CONTROL_DISABLE   # 关键：不动 RTS
    if not kernel32.SetCommState(h, ctypes.byref(dcb)):
        raise OSError(ctypes.get_last_error(), "SetCommState failed")
    kernel32.SetupComm(h, 64 * 1024, 64 * 1024)
    kernel32.PurgeComm(h, 0x000C)  # PURGE_TXCLEAR | PURGE_RXCLEAR
    to = COMMTIMEOUTS()
    to.ReadIntervalTimeout = 0xFFFFFFFF     # 有数据立刻返回
    to.ReadTotalTimeoutMultiplier = 0
    to.ReadTotalTimeoutConstant = 100       # 没数据最多等 100 ms
    to.WriteTotalTimeoutConstant = 1000
    kernel32.SetCommTimeouts(h, ctypes.byref(to))
    return h


def read_chunk(h, n=4096):
    buf = ctypes.create_string_buffer(n)
    got = wintypes.DWORD(0)
    ok = kernel32.ReadFile(h, buf, n, ctypes.byref(got), None)
    if not ok:
        raise OSError(ctypes.get_last_error(), "ReadFile failed")
    return buf.raw[: got.value]


def write_bytes(h, data: bytes):
    n = wintypes.DWORD(0)
    kernel32.WriteFile(h, data, len(data), ctypes.byref(n), None)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM100")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-t", "--timeout", type=float, default=40.0)
    ap.add_argument("-s", "--send", default="")
    ap.add_argument("-w", "--wait", default="")
    ap.add_argument("--log", default="")
    ap.add_argument("--csv", default="", help="把 ITEM/VERDICT 行导出成 CSV")
    args = ap.parse_args()

    h = open_port(args.port, args.baud)
    t0 = time.time()
    log = open(args.log, "w", encoding="utf-8") if args.log else None
    csv = open(args.csv, "w", encoding="utf-8") if args.csv else None
    if csv:
        csv.write("kind,unit,run,item,freq_hz,rel_db,f0_dbfs,rms_dbfs,thd_pct,"
                  "resid_dbfs,peak,clip,result\n")
    if args.send:
        write_bytes(h, args.send.encode())
        print(f"[{0:6.2f}] >> {args.send!r}", flush=True)

    buf = b""
    hit = False
    try:
        while time.time() - t0 < args.timeout:
            try:
                data = read_chunk(h)
            except OSError as exc:
                print(f"[{time.time()-t0:6.2f}] READ-FAIL {exc}", file=sys.stderr)
                return 1
            if not data:
                time.sleep(0.05)
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").rstrip("\r")
                print(f"[{time.time()-t0:6.2f}] {line}", flush=True)
                if log:
                    log.write(line + "\n")
                if csv:
                    if line.startswith("ITEM,"):
                        csv.write("ITEM," + line[5:] + "\n")
                    elif line.startswith("VERDICT,"):
                        csv.write("VERDICT," + line[8:] + "\n")
                        csv.flush()
                if args.wait and args.wait in line:
                    hit = True
            if hit:
                break
    finally:
        if log:
            log.close()
        if csv:
            csv.close()
        kernel32.CloseHandle(h)
    if args.wait and not hit:
        print(f"!! timeout waiting for {args.wait!r}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
