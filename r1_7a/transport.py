# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Cross-platform raw IM6014 transport (Windows FT232H D2XX, Linux SDK, macOS pyserial).
Opening, reading and closing never send motor commands."""

import ctypes as ct
import os
import platform
import sys
import threading
import time
from contextvars import copy_context
from functools import cache
from pathlib import Path

from . import protocol
from .arm import tr


class _Feedback(ct.Structure):
    _fields_ = [
        ("seq", ct.c_uint64),
        ("age_s", ct.c_double),
        ("q", ct.c_float),
        ("dq", ct.c_float),
        ("tau_est", ct.c_float),
        ("voltage", ct.c_float),
        ("error_code", ct.c_uint32),
        ("mode", ct.c_int32),
        ("timeout", ct.c_int32),
        ("temp_winding", ct.c_int32),
        ("temp_driver", ct.c_int32),
        ("warning_code", ct.c_int32),
    ]


class _Command(ct.Structure):
    _fields_ = [
        ("q", ct.c_float),
        ("dq", ct.c_float),
        ("tau", ct.c_float),
        ("kp", ct.c_float),
        ("kd", ct.c_float),
        ("mode", ct.c_int32),
    ]


def _check(error, function, arguments):
    if error is not None:
        raise OSError(error.decode("utf-8", errors="replace"))


@cache
def _library():
    arch = platform.machine()
    if arch not in ("x86_64", "aarch64"):
        raise OSError(tr("architecture", arch))
    folder = Path(__file__).resolve().parent / "native" / arch
    # Load the supplied SONAME from this package before resolving the bridge.
    ct.CDLL(str(folder / "libmotor_controller.so.0"))
    library = ct.CDLL(str(folder / "libr1_7a.so"))
    ptr = ct.c_void_p
    for func, args in (
        (
            library.r1_open,
            [ct.c_char_p, ct.c_int, ct.POINTER(ct.c_uint8), ct.POINTER(ptr)],
        ),
        (library.r1_read, [ptr, ct.POINTER(_Feedback)]),
        (library.r1_send, [ptr, ct.POINTER(_Command), ct.c_int]),
        (library.r1_close, [ptr]),
    ):
        func.argtypes = args
        func.restype = ct.c_char_p
        func.errcheck = _check
    return library


class _FtdiStream:
    """Direct FT232H D2XX handle on Windows with per-handle 2 ms RX latency."""

    def __init__(self, port: str, baud: int):
        dll = ct.WinDLL("ftd2xx.dll", winmode=0x800)
        self._dll = dll
        self._handle = None
        self._io_lock = threading.Lock()

        count = ct.c_ulong(0)
        status = dll.FT_CreateDeviceInfoList(ct.byref(count))
        if status != 0:
            raise OSError(tr("ftdiList", status))
        for idx in range(count.value):
            handle = ct.c_void_p()
            if dll.FT_Open(idx, ct.byref(handle)) != 0:
                continue
            com_num = ct.c_long(-1)
            ok_num = dll.FT_GetComPortNumber(handle, ct.byref(com_num)) == 0
            if ok_num and f"COM{com_num.value}" == port:
                self._handle = handle
                break
            dll.FT_Close(handle)
        if not self._handle:
            raise OSError(tr("ftdiPort", port))
        try:
            self._call("SetBaudRate", ct.c_ulong(baud))
            self._call("SetDataCharacteristics", ct.c_ubyte(8), ct.c_ubyte(0), ct.c_ubyte(0))
            self._call("SetFlowControl", ct.c_ushort(0), ct.c_ubyte(0), ct.c_ubyte(0))
            self._call("SetTimeouts", ct.c_ulong(10), ct.c_ulong(50))
            self._call("SetLatencyTimer", ct.c_ubyte(2))
            self._call("Purge", ct.c_ulong(3))
        except BaseException:
            self.close()
            raise

    def _call(self, name, *args):
        status = getattr(self._dll, "FT_" + name)(self._handle, *args)
        if status != 0:
            raise OSError(tr("ftdiError", name, status))

    def queued(self) -> int:
        with self._io_lock:
            if not self._handle:
                return 0
            amount = ct.c_ulong(0)
            self._call("GetQueueStatus", ct.byref(amount))
            return int(amount.value)

    def read(self, size: int) -> bytes:
        with self._io_lock:
            if not self._handle or size <= 0:
                return b""
            buf = ct.create_string_buffer(size)
            got = ct.c_ulong(0)
            self._call("Read", buf, ct.c_ulong(size), ct.byref(got))
            return buf.raw[: got.value]

    def write(self, data: bytes) -> int:
        with self._io_lock:
            if not self._handle:
                raise OSError(tr("serialClosed"))
            written = ct.c_ulong(0)
            self._call("Write", data, ct.c_ulong(len(data)), ct.byref(written))
            if written.value != len(data):
                raise OSError(tr("partialWrite", written.value, len(data)))
            return int(written.value)

    def close(self):
        with self._io_lock:
            if self._handle:
                handle, self._handle = self._handle, None
                self._dll.FT_Close(handle)


class _PySerialStream:
    def __init__(self, port: str, baud: int):
        import serial

        self._serial = serial.Serial(port, baud, timeout=0.01, write_timeout=0.05)
        self._io_lock = threading.Lock()
        try:
            self._serial.reset_input_buffer()
            self._serial.reset_output_buffer()
        except BaseException:
            self._serial.close()
            raise

    def queued(self) -> int:
        with self._io_lock:
            if not self._serial or not self._serial.is_open:
                return 0
            return int(self._serial.in_waiting)

    def read(self, size: int) -> bytes:
        with self._io_lock:
            if not self._serial or not self._serial.is_open or size <= 0:
                return b""
            return self._serial.read(size)

    def write(self, data: bytes) -> int:
        with self._io_lock:
            if not self._serial or not self._serial.is_open:
                raise OSError(tr("serialClosed"))
            written = self._serial.write(data)
            if written != len(data):
                raise OSError(tr("partialWrite", written, len(data)))
            return int(written)

    def close(self):
        with self._io_lock:
            if self._serial:
                dev, self._serial = self._serial, None
                dev.close()


def _open_stream(port: str, baud: int):
    if sys.platform == "win32":
        return _FtdiStream(port, baud)
    if sys.platform == "darwin":
        return _PySerialStream(port, baud)
    raise OSError(tr("serialPlatform", sys.platform))


class _NativeBus:
    def __init__(self, lib, port: str, baud: int, motor_ids: list[int]):
        self._lock = threading.Lock()
        self._lib = lib
        self._handle = ct.c_void_p()
        ids = (ct.c_uint8 * 7)(*motor_ids)
        self._lib.r1_open(os.fsencode(port), baud, ids, ct.byref(self._handle))

    def _call(self, fn, *args):
        with self._lock:
            if not self._handle:
                raise OSError(tr("serialClosed"))
            fn(self._handle, *args)

    def read(self):
        rows = (_Feedback * 7)()
        self._call(self._lib.r1_read, rows)
        return [
            {key: getattr(row, key) for key, _ in _Feedback._fields_}
            if row.seq
            else None
            for row in rows
        ]

    def step(self, commands):
        packet = (_Command * 7)(
            *(_Command(*(c[name] for name, _ in _Command._fields_)) for c in commands)
        )
        self._call(self._lib.r1_send, packet, 0)

    def clear(self):
        self._call(self._lib.r1_send, None, 1)

    def reset(self):
        self._call(self._lib.r1_send, None, 2)

    def close(self):
        with self._lock:
            if self._handle:
                handle, self._handle = self._handle, None
                self._lib.r1_close(handle)


class _PythonBus:
    """Async framed IM6014 reader/writer matching the C++ bridge semantics."""

    def __init__(self, port: str, baud: int, motor_ids: list[int]):
        self._ids = list(motor_ids)
        self._index_of = {mid: i for i, mid in enumerate(self._ids)}
        self._stream = _open_stream(port, baud)
        self._lock = threading.Lock()
        self._states: list[dict | None] = [None] * 7
        self._received = [0.0] * 7
        self._rx_error: Exception | None = None
        self._closed = False
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=copy_context().run, args=(self._reader_loop,), name=f"R1-7A {port}", daemon=True
        )
        try:
            self._thread.start()
        except BaseException:
            self._stream.close()
            raise

    def _reader_loop(self):
        buf = bytearray()
        size = protocol.FEEDBACK_SIZE
        while not self._stop.is_set():
            try:
                waiting = self._stream.queued()
                if waiting <= 0:
                    time.sleep(0.0003)
                    continue
                chunk = self._stream.read(min(waiting, 4096))
                if not chunk:
                    time.sleep(0.0003)
                    continue
                buf.extend(chunk)
                while len(buf) >= size:
                    idx = buf.find(protocol.FEEDBACK_HEADER)
                    if idx < 0:
                        if buf[-1:] == protocol.FEEDBACK_HEADER[:1]:
                            del buf[:-1]
                        else:
                            buf.clear()
                        break
                    if idx > 0:
                        del buf[:idx]
                    if len(buf) < size:
                        break
                    fb = protocol.parse_feedback(bytes(buf[:size]))
                    if fb is None:
                        del buf[0]
                        continue
                    del buf[:size]
                    slot = self._index_of.get(fb.motor_id)
                    if slot is None:
                        continue
                    now = time.monotonic()
                    with self._lock:
                        prev = self._states[slot]
                        seq = (prev["seq"] + 1) if prev else 1
                        self._received[slot] = now
                        self._states[slot] = {
                            "seq": seq,
                            "age_s": 0.0,
                            "q": fb.position,
                            "dq": fb.speed,
                            "tau_est": fb.torque,
                            "voltage": fb.voltage,
                            "error_code": fb.error_code,
                            "mode": fb.mode,
                            "timeout": fb.timeout,
                            "temp_winding": fb.temp_winding,
                            "temp_driver": fb.temp_driver,
                            "warning_code": fb.warning_code,
                        }
            except Exception as exc:  # noqa: BLE001 — propagate async RX failure to next read
                if self._stop.is_set():
                    return
                with self._lock:
                    self._rx_error = exc
                return

    def read(self):
        with self._lock:
            if self._closed:
                raise OSError(tr("serialClosed"))
            if self._rx_error is not None:
                raise OSError(tr("receive", self._rx_error)) from self._rx_error
            now = time.monotonic()
            out = []
            for state, stamp in zip(self._states, self._received, strict=True):
                if state is None:
                    out.append(None)
                else:
                    row = state.copy()
                    row["age_s"] = max(0.0, now - stamp)
                    out.append(row)
            return out

    def _send(self, packets: list[bytes], allow_partial_stop: bool = False):
        if self._closed:
            raise OSError(tr("serialClosed"))
        failure: Exception | None = None
        for idx, pkt in enumerate(packets):
            try:
                self._stream.write(pkt)
            except Exception as exc:
                if not allow_partial_stop:
                    raise
                failure = exc
            if idx < len(packets) - 1:
                time.sleep(0.0002)
        if failure is not None:
            raise failure

    def step(self, commands):
        all_stop = all(c["mode"] == 0 for c in commands)
        packets = [
            protocol.control_packet(
                motor_id,
                c["mode"],
                c["mode"] == 1,
                c["tau"],
                c["dq"],
                c["q"],
                c["kp"],
                c["kd"],
            )
            for motor_id, c in zip(self._ids, commands, strict=True)
        ]
        self._send(packets, allow_partial_stop=all_stop)

    def clear(self):
        self._send([protocol.clear_packet(mid) for mid in self._ids])

    def reset(self):
        self._send([protocol.reset_packet(mid) for mid in self._ids])

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self._stop.set()
        self._thread.join(timeout=0.5)
        self._stream.close()


class Bus:
    def __init__(self, port: str, baud: int, motor_ids: list[int]):
        if (
            len(motor_ids) != 7
            or len(set(motor_ids)) != 7
            or any(type(i) is not int or not 0 <= i <= 14 for i in motor_ids)
        ):
            raise ValueError(tr("motorIds"))
        if (
            not port
            or "\x00" in port
            or type(baud) is not int
            or not 0 < baud <= 2**31 - 1
        ):
            raise ValueError(tr("serialOptions"))
        if sys.platform == "linux":
            self._impl = _NativeBus(_library(), port, baud, motor_ids)
        else:
            self._impl = _PythonBus(port, baud, motor_ids)

    def read(self):
        return self._impl.read()

    def step(self, commands):
        if len(commands) != 7 or any(c["mode"] not in (0, 1) for c in commands):
            raise ValueError(tr("commands"))
        self._impl.step(commands)

    def clear(self):
        self._impl.clear()

    def reset(self):
        self._impl.reset()

    def close(self):
        self._impl.close()
