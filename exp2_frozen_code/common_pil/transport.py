"""Transport adapters for the common plant session.

One `Transport` interface, four implementations:

- `SerialTransport`  -- pyserial device (the STM32 CDC-ACM path). The caller
  must pass an explicit, already-identified device path (lab rule: never
  assume /dev/ttyACM0; verify VID:PID first). Constructing the object does
  not touch the device; only `open()` does.
- `UdpTransport`     -- one UDP socket toward a fixed remote endpoint.
- `TcpServerTransport` -- listening socket; a PX4 `simulator_mavlink -t`
  client connects to it (PX4's TCP path is always a client -- see
  docs/TASK-028_COMMON_WORKLOAD_PROTOCOL.md).
- `make_memory_pair()` -- in-memory pair for host-only protocol tests.

Every transport declares a `path_class`, and the constructor refuses
combinations that would mislabel the path: a loopback address can never be
`direct_lan`, and `ssh_tunnel` is always `bring_up_only` (ADR-011).
"""
import ipaddress
import socket
import select
import time
import threading
from collections import deque

PATH_CLASSES = ("direct_serial", "direct_lan", "ssh_tunnel", "loopback")


class TransportError(Exception):
    pass


class TransportWriteTimeout(TransportError):
    pass


def _is_loopback(host):
    if host in ("localhost", ""):
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def _is_wildcard(host):
    return host in ("", "0.0.0.0", "::")


def _check_path_class(kind, path_class, hosts):
    if path_class not in PATH_CLASSES:
        raise ValueError(f"path_class must be one of {PATH_CLASSES}, got {path_class!r}")
    if kind == "serial" and path_class != "direct_serial":
        raise ValueError("serial transports are always direct_serial")
    if kind in ("udp", "tcp_server"):
        if path_class == "direct_serial":
            raise ValueError("a network transport cannot be direct_serial")
        if path_class == "direct_lan" and any(_is_wildcard(h) for h in hosts):
            raise ValueError(
                "path_class=direct_lan with a wildcard address: PIL traffic must bind to the specific "
                "address of the PIL interface (docs/TASK-020_RASPBERRYPI_NETWORK_PROPOSAL.md, binding rule), "
                "never a wildcard that could answer on another interface")
        if path_class == "direct_lan" and any(_is_loopback(h) for h in hosts):
            raise ValueError(
                "path_class=direct_lan with a loopback address: a loopback endpoint is "
                "either a local test (loopback) or one end of an SSH tunnel (ssh_tunnel)")


class Transport:
    kind = "abstract"
    path_class = "loopback"

    def open(self):
        raise NotImplementedError

    def close(self):
        raise NotImplementedError

    def read_available(self):
        """Non-blocking; returns bytes (possibly empty). Raises TransportError."""
        raise NotImplementedError

    def write(self, data):
        """Raises TransportWriteTimeout when the peer cannot accept data in
        bounded time, TransportError on a hard I/O failure."""
        raise NotImplementedError

    def describe(self):
        return {
            "kind": self.kind,
            "path_class": self.path_class,
            "bring_up_only": self.path_class == "ssh_tunnel",
        }


class _MemoryEndpoint(Transport):
    kind = "memory"
    path_class = "loopback"

    def __init__(self, name):
        self.name = name
        self._inbox = deque()
        self._peer = None
        self._lock = threading.Lock()
        self.is_open = False
        self.fail_writes_with = None  # tests: set to an exception to inject

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    def read_available(self):
        with self._lock:
            data = b"".join(self._inbox)
            self._inbox.clear()
        return data

    def write(self, data):
        if self.fail_writes_with is not None:
            raise self.fail_writes_with
        if self._peer is None or not self._peer.is_open:
            raise TransportError("memory peer not open")
        with self._peer._lock:
            self._peer._inbox.append(bytes(data))


def make_memory_pair():
    a, b = _MemoryEndpoint("a"), _MemoryEndpoint("b")
    a._peer, b._peer = b, a
    return a, b


class SerialTransport(Transport):
    kind = "serial"
    path_class = "direct_serial"

    def __init__(self, device_path, baud, write_timeout_s=0.05):
        if not device_path or not str(device_path).startswith("/dev/"):
            raise ValueError("SerialTransport needs an explicit, VID:PID-verified /dev path")
        self.device_path = device_path
        self.baud = baud
        self.write_timeout_s = write_timeout_s
        self._ser = None

    def open(self):
        import serial  # imported lazily: host-only tests must not need a device
        self._ser = serial.Serial(self.device_path, self.baud, bytesize=8, parity="N",
                                  stopbits=1, timeout=0, write_timeout=self.write_timeout_s)

    def close(self):
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    def read_available(self):
        import serial
        try:
            n = self._ser.in_waiting
            return self._ser.read(n) if n else b""
        except (OSError, serial.SerialException) as e:
            raise TransportError(str(e)) from e

    def write(self, data):
        import serial
        try:
            if self._ser.write(data) != len(data):
                raise TransportWriteTimeout("serial write incomplete")
        except serial.SerialTimeoutException as e:
            raise TransportWriteTimeout(str(e)) from e
        except (OSError, serial.SerialException) as e:
            raise TransportError(str(e)) from e

    def describe(self):
        d = super().describe()
        d["baud"] = self.baud
        return d


class UdpTransport(Transport):
    kind = "udp"

    def __init__(self, remote_host, remote_port, path_class, local_host, local_port=0):
        _check_path_class(self.kind, path_class, [remote_host, local_host])
        self.path_class = path_class
        self.remote = (remote_host, remote_port)
        self.local = (local_host, local_port)
        self._sock = None

    def open(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(self.local)
        self._remote_ip = socket.gethostbyname(self.remote[0])
        s.setblocking(False)
        self._sock = s

    @property
    def local_port(self):
        return self._sock.getsockname()[1]

    def close(self):
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def read_available(self):
        chunks = []
        while True:
            try:
                data, addr = self._sock.recvfrom(65535)
            except BlockingIOError:
                break
            except OSError as e:
                raise TransportError(str(e)) from e
            if addr == (self._remote_ip, self.remote[1]):
                chunks.append(data)
        return b"".join(chunks)

    def write(self, data):
        try:
            self._sock.sendto(data, self.remote)
        except BlockingIOError as e:
            raise TransportWriteTimeout(str(e)) from e
        except OSError as e:
            raise TransportError(str(e)) from e

    def describe(self):
        d = super().describe()
        d["remote_is_loopback"] = _is_loopback(self.remote[0])
        return d


class TcpServerTransport(Transport):
    kind = "tcp_server"
    def __init__(self, bind_host, port, path_class, write_timeout_s=0.05):
        _check_path_class(self.kind, path_class, [bind_host])
        self.path_class = path_class
        self.bind = (bind_host, port)
        self._srv = None
        self._conn = None
        if not 0 < write_timeout_s < float("inf"):
            raise ValueError("write timeout must be finite and positive")
        self.write_timeout_s = write_timeout_s
        self._write_failed = False

    def open(self):
        self._write_failed = False
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(self.bind)
        s.listen(1)
        s.setblocking(False)
        self._srv = s

    @property
    def port(self):
        return self._srv.getsockname()[1]

    def close(self):
        for s in (self._conn, self._srv):
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass
        self._conn = self._srv = None

    def _accept_if_pending(self):
        if self._write_failed:
            raise TransportError("TCP stream invalid after incomplete write; reopen required")
        if self._conn is None:
            try:
                conn, _ = self._srv.accept()
            except BlockingIOError:
                return False
            conn.setblocking(False)
            self._conn = conn
        return True

    @property
    def connected(self):
        return self._accept_if_pending()

    def read_available(self):
        if not self._accept_if_pending():
            return b""
        chunks = []
        while True:
            try:
                data = self._conn.recv(65535)
            except BlockingIOError:
                break
            except OSError as e:
                raise TransportError(str(e)) from e
            if not data:
                raise TransportError("tcp peer closed the connection")
            chunks.append(data)
        return b"".join(chunks)

    def write(self, data):
        if not self._accept_if_pending():
            raise TransportWriteTimeout("no tcp client connected yet")
        # A successful return means the complete frame was accepted by the
        # local socket, NOT acknowledged/processed by the remote target.
        # Never timestamp an application-side queue as a completed send.
        remaining = memoryview(data)
        deadline = time.monotonic() + self.write_timeout_s
        try:
            while remaining:
                timeout = deadline - time.monotonic()
                if timeout <= 0:
                    raise TransportWriteTimeout("TCP frame write deadline exceeded")
                try:
                    sent = self._conn.send(remaining)
                except BlockingIOError:
                    select.select([], [self._conn], [], timeout)
                    continue
                if sent == 0:
                    raise TransportError("TCP socket accepted zero bytes")
                remaining = remaining[sent:]
        except (TransportError, OSError) as e:
            # A partial MAVLink frame must not be followed by a new frame on
            # this stream. Fail closed, with no queued bytes replayed later.
            self._write_failed = True
            self.close()
            if isinstance(e, TransportError):
                raise
            raise TransportError(str(e)) from e
