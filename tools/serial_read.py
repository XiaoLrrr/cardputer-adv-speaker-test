#!/usr/bin/env python3
"""spk-qual 串口控制与日志抓取工具（Windows Win32 API，不拉动 DTR/RTS 避免 ESP32-S3 复位）

适配 v2.0 扬声器替代料验证固件串口输出:
  BOOT / REF / TEST / SWEEP / COMPARE / VOL / BURN / SELFTEST / NOISE / SUMMARY

用法示例:
    python tools/serial_read.py COM52 -t 20 -s G -w TEST
    python tools/serial_read.py COM52 -t 25 --label ALT_A_01 -s T -w TEST --csv alt_a.csv
    python tools/serial_read.py COM52 -t 40 -s R -w SUMMARY --log ladder.log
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
    dcb.fDtrControl = DTR_CONTROL_DISABLE
    dcb.fRtsControl = RTS_CONTROL_DISABLE
    if not kernel32.SetCommState(h, ctypes.byref(dcb)):
        raise OSError(ctypes.get_last_error(), "SetCommState failed")
    kernel32.SetupComm(h, 64 * 1024, 64 * 1024)
    kernel32.PurgeComm(h, 0x000C)
    to = COMMTIMEOUTS()
    to.ReadIntervalTimeout = 0xFFFFFFFF
    to.ReadTotalTimeoutMultiplier = 0
    to.ReadTotalTimeoutConstant = 100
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


STRUCTURED_PREFIXES = (
    "TEST,", "SWEEP,", "COMPARE,", "VOL,", "BURN,", "REF,", "SUMMARY,",
    "NOISE,", "AUDITION,", "MIC_CAL,", "UNIT,",
)


def main() -> int:
    ap = argparse.ArgumentParser(description="Cardputer-Adv 扬声器验证固件串口工具")
    ap.add_argument("port", nargs="?", default="COM52")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-t", "--timeout", type=float, default=30.0)
    ap.add_argument("--label", default="", help="测试前发送 @LABEL=<name> 指定样品目录名")
    ap.add_argument("-s", "--send", default="", help="触发命令，如 G / T / R / B / D / 1..8")
    ap.add_argument("-w", "--wait", default="", help="收到包含该子串的行后退出，如 TEST / SUMMARY")
    ap.add_argument("--log", default="", help="保存完整原始串口日志")
    ap.add_argument("--csv", default="", help="导出结构化数据行 (TEST/SWEEP/VOL/BURN/COMPARE)")
    args = ap.parse_args()

    h = open_port(args.port, args.baud)
    t0 = time.time()
    log = open(args.log, "w", encoding="utf-8") if args.log else None
    csv_fp = open(args.csv, "w", encoding="utf-8") if args.csv else None

    if args.label:
        cmd = f"@LABEL={args.label}\n".encode()
        write_bytes(h, cmd)
        print(f"[{0:6.2f}] >> @LABEL={args.label}", flush=True)
        time.sleep(0.1)

    if args.send:
        write_bytes(h, args.send.encode())
        print(f"[{time.time()-t0:6.2f}] >> {args.send!r}", flush=True)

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
                if csv_fp and line.startswith(STRUCTURED_PREFIXES):
                    csv_fp.write(line + "\n")
                    csv_fp.flush()
                if args.wait and args.wait in line:
                    hit = True
            if hit:
                break
    finally:
        if log:
            log.close()
        if csv_fp:
            csv_fp.close()
        kernel32.CloseHandle(h)

    if args.wait and not hit:
        print(f"!! timeout waiting for {args.wait!r}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
