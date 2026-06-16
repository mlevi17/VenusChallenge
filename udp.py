import socket
import json
from typing import Optional, Tuple, Union

class UDPClient:

    def __init__(
        self,
        local_host: str,
        local_port: int,
        timeout: float = 0.1,
        receive_buffer_size: int = 65535,
        remote_host: Optional[str] = None,
        remote_port: Optional[int] = None,
    ):
        self.local_host = local_host
        self.local_port = local_port
        self.timeout = timeout
        self.receive_buffer_size = receive_buffer_size
        self.remote_host = remote_host
        self.remote_port = remote_port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.local_host, self.local_port))
        self.sock.settimeout(self.timeout)

    def send_json(self, obj, encoding: str = "utf-8", addr: Optional[Tuple[str, int]] = None) -> int:
        payload = json.dumps(obj)
        return self.send_text(payload, encoding=encoding, addr=addr)

    def send_text(self, text: str, encoding: str = "utf-8", addr: Optional[Tuple[str, int]] = None) -> int:
        host, port = addr if addr is not None else (self.remote_host, self.remote_port)
        if host is None or port is None:
            raise ValueError("Remote host and port must be specified for sending")
        data = text.encode(encoding)
        return self.sock.sendto(data, (host, port))
    
    def recv_json(self, bufsize: Optional[int] = None, encoding: str = "utf-8") -> Optional[Tuple[object, Tuple[str, int]]]:
        res = self.recv_text(bufsize, encoding=encoding)
        if res is None:
            return None
        text, addr = res
        try:
            return json.loads(text), addr
        except json.JSONDecodeError:
            return None
        
    def recv_text(self, bufsize: Optional[int] = None, encoding: str = "utf-8") -> Optional[Tuple[str, Tuple[str, int]]]:
        if bufsize is None:
            bufsize = self.receive_buffer_size
        try:
            data, addr = self.sock.recvfrom(bufsize)
            self.remote_host, self.remote_port = addr
            return data.decode(encoding), addr
        except socket.timeout:
            return None
        except ConnectionResetError:
            # On Windows a previous sendto may elicit an ICMP "port unreachable"
            # which surfaces as ConnectionResetError when recvfrom is called. Treat
            # this as a transient condition and return None to continue the loop.
            return None
        except OSError as e:
            # On Windows the same error may surface as OSError with winerror 10054.
            winerr = getattr(e, "winerror", None)
            if winerr == 10054 or getattr(e, "errno", None) == 10054:
                return None
            # Windows may also raise 10040 when a received datagram exceeds
            # the internal buffer size. Treat this as transient and continue
            # rather than crashing the server.
            if winerr == 10040 or getattr(e, "errno", None) == 10040:
                return None
            raise

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()