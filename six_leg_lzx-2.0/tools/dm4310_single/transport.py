"""Linux transports using only the Python standard library and vendor SDK 1.1.0."""
import ctypes as C
from dataclasses import dataclass
from pathlib import Path
import queue
import select
import socket
import struct
import time


@dataclass(frozen=True)
class Frame:
    can_id: int
    data: bytes
    received: float
    device_timestamp_raw: int | None = None
    is_fd: bool = False
    brs: bool = False


class SocketCAN:
    def __init__(self, interface, feedback_id):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            # Match standard DATA frames, exclude EFF/RTR/ERR frames.
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                 struct.pack("=II", feedback_id, 0xE00007FF))
            self.sock.bind((interface,))
            self.sock.setblocking(False)
        except BaseException:
            self.sock.close()
            raise

    def send(self, can_id, data):
        if not 0 <= can_id <= 0x7FF or len(data) != 8:
            raise ValueError("expected standard 8-byte CAN data frame")
        if self.sock.send(struct.pack("=IB3x8s", can_id, 8, data)) != 16:
            raise OSError("short CAN write")

    def receive(self, timeout=0):
        if not select.select([self.sock], [], [], max(0, timeout))[0]:
            return None
        raw = self.sock.recv(16)
        if len(raw) != 16:
            raise OSError("short CAN frame")
        can_id, dlc, data = struct.unpack("=IB3x8s", raw)
        if can_id & 0xE0000000 or dlc != 8:
            return None
        return Frame(can_id, data, time.monotonic())

    def close(self):
        self.sock.close()


class _Rx(C.LittleEndianStructure):
    _pack_ = 1
    # SDK packed bitfields decoded explicitly, avoiding compiler-specific
    # ctypes bitfield layouts: ID/ESI/EXT/RTR, timestamp, channel, flags, reserved.
    _fields_ = [("id_flags", C.c_uint32), ("timestamp", C.c_uint64),
                ("channel", C.c_uint8), ("flags", C.c_uint8),
                ("reserved", C.c_uint16), ("payload", C.c_uint8 * 64)]


class _Baud(C.Structure):
    _pack_ = 1
    _fields_ = [("channel", C.c_uint8), ("canfd", C.c_bool),
                ("can_baudrate", C.c_uint32), ("canfd_baudrate", C.c_uint32),
                ("can_sp", C.c_float), ("canfd_sp", C.c_float)]


_Callback = C.CFUNCTYPE(None, C.c_void_p, C.POINTER(_Rx))
DEFAULT_SDK = Path(__file__).resolve().parent / "sdk/linux_x86_64/libdm_device.so"


def load_sdk(path):
    lib = C.CDLL(str(Path(path).resolve()))
    signatures = {
        "context_create": (None, [C.POINTER(C.c_void_p)]),
        "context_destroy": (None, [C.c_void_p]),
        "get_sdk_version": (None, [C.c_void_p, C.POINTER(C.c_uint32)]),
        "find_devices_with_type": (C.c_int, [C.c_void_p, C.c_int]),
        "device_get": (C.c_bool, [C.c_void_p, C.POINTER(C.c_void_p), C.c_int]),
        "device_open": (C.c_bool, [C.c_void_p]),
        "device_close": (None, [C.c_void_p]),
        "device_enable_channel": (C.c_bool, [C.c_void_p, C.c_uint8]),
        "device_disable_channel": (C.c_bool, [C.c_void_p, C.c_uint8]),
        "device_get_channel_baudrate": (C.c_bool, [C.c_void_p, C.c_uint8, C.POINTER(_Baud)]),
        "device_get_version": (None, [C.c_void_p, C.c_char_p, C.c_size_t]),
        "device_hook_recv_callback": (None, [C.c_void_p, _Callback]),
        "device_send_can": (C.c_bool, [C.c_void_p, C.c_uint8, C.c_uint32,
                                      C.c_bool, C.c_bool, C.c_bool, C.c_bool,
                                      C.c_uint8, C.POINTER(C.c_uint8)]),
    }
    for name, (result, arguments) in signatures.items():
        fn = getattr(lib, "dmcan_" + name)
        fn.restype, fn.argtypes = result, arguments
    return lib


class USB2CANFD:
    def __init__(self, path=DEFAULT_SDK, device_index=None, feedback_id=6, *, canfd=False):
        self.canfd = bool(canfd)
        self.lib = load_sdk(path)
        self.context, self.device = C.c_void_p(), C.c_void_p()
        self.opened = self.channel_enabled = False
        self._closing = False
        self.frames = queue.Queue(maxsize=4096)
        self.overflow = False
        self.callback = _Callback(self._receive_callback)
        self.feedback_id = feedback_id
        self.received_fd_count = self.received_classic_count = 0
        try:
            self.lib.dmcan_context_create(C.byref(self.context))
            if not self.context:
                raise OSError("SDK context initialization failed")
            count = self.lib.dmcan_find_devices_with_type(self.context, 0)  # Single-channel PID 6877.
            if count <= 0:
                raise OSError("未找到达妙 USB2CANFD (34b7:6877)，检查连接、USB 模式和 udev 权限")
            if device_index is None:
                if count != 1:
                    raise OSError("多个适配器，请通过 --device-index 明确选择")
                device_index = 0
            if not 0 <= device_index < count:
                raise ValueError("device index outside enumerated devices")
            if not self.lib.dmcan_device_get(self.context, C.byref(self.device), device_index):
                raise OSError("SDK device_get failed")
            if not self.lib.dmcan_device_open(self.device):
                raise OSError("SDK device_open failed (permissions/device busy)")
            self.opened = True
            version = C.create_string_buffer(256)
            self.lib.dmcan_device_get_version(self.device, version, len(version))
            self.version = version.value.decode(errors="replace")
            # Historical 1.x API: enable adapter channel, then query its settings.
            # This enables CAN communication only, not the motor.
            if not self.lib.dmcan_device_enable_channel(self.device, 0):
                raise OSError("SDK channel 0 enable failed")
            self.channel_enabled = True
            baud = _Baud()
            if not self.lib.dmcan_device_get_channel_baudrate(self.device, 0, C.byref(baud)):
                raise OSError("cannot read adapter baudrate")
            if baud.can_baudrate != 1_000_000:
                raise OSError(f"adapter CAN bitrate={baud.can_baudrate}; configure 1000000 with vendor tool first")
            self.baud_info = {name: getattr(baud, name) for name, _ in _Baud._fields_}
            if bool(baud.canfd) != self.canfd or (self.canfd and baud.canfd_baudrate != 5_000_000):
                raise OSError(f'适配器配置为 {self.baud_info}；需要显式配置为 '
                              f'{"CAN FD 1M/5M" if self.canfd else "经典 CAN 1M"}，未自动改写')
            # No packed-struct-by-value calls: that ABI is unreliable with ctypes
            # on x86_64. Keep adapter bitrate as configured and require readback.
            self.lib.dmcan_device_hook_recv_callback(self.device, self.callback)
        except BaseException:
            self.close()
            raise

    def _receive_callback(self, device, pointer):
        if getattr(self, "_closing", False):
            return
        f = pointer.contents
        if (f.channel != 0 or f.id_flags & 0xE0000000 or f.flags & 2
                or (f.flags & 1 and not getattr(self, 'canfd', False))
                or f.flags >> 4 != 8 or f.id_flags & 0x1FFFFFFF != self.feedback_id):
            return
        frame = Frame(f.id_flags & 0x1FFFFFFF, bytes(f.payload[:8]), time.monotonic(),
                      int(f.timestamp), bool(f.flags & 1), bool(f.flags & 4))
        counter = 'received_fd_count' if frame.is_fd else 'received_classic_count'
        setattr(self, counter, getattr(self, counter, 0)+1)
        try:
            self.frames.put_nowait(frame)
        except queue.Full:
            self.overflow = True

    def send(self, can_id, data):
        if self._closing:
            raise OSError("USB transport is closed")
        if not 0 <= can_id <= 0x7FF or len(data) != 8:
            raise ValueError("expected standard 8-byte CAN data frame")
        payload = (C.c_uint8 * 8).from_buffer_copy(data)
        # Damiao configuration/status-query requests on 0x7FF remain Classic
        # CAN even in FD mode; the motor answers them with FD+BRS frames.
        fd = getattr(self, 'canfd', False) and can_id != 0x7FF
        if not self.lib.dmcan_device_send_can(self.device, 0, can_id, fd, False,
                                              False, fd, 8, payload):
            raise OSError("SDK CAN send failed")

    def receive(self, timeout=0):
        if self.overflow:
            raise OSError("SDK receive queue overflow; feedback freshness cannot be guaranteed")
        try:
            return self.frames.get(timeout=max(0, timeout))
        except queue.Empty:
            return None

    def close(self):
        if not self.context:
            return
        self._closing = True
        # SDK 1.1.0's context owns the enumerated devices. On this Linux build,
        # device_close followed by context_destroy releases the USB interfaces
        # twice and aborts in libusb_release_interface. Let the context perform
        # the device teardown exactly once, including partially opened devices.
        # Keep self.callback alive until context_destroy has joined SDK workers.
        try:
            if self.opened:
                self.lib.dmcan_device_hook_recv_callback(self.device, _Callback())
                if self.channel_enabled:
                    self.lib.dmcan_device_disable_channel(self.device, 0)
        finally:
            self.lib.dmcan_context_destroy(self.context)
            self.context, self.device = C.c_void_p(), C.c_void_p()
            self.opened = self.channel_enabled = False
