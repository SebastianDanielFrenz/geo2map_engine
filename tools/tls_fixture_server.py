#!/usr/bin/env python3
"""A throw-away HTTPS server for tests/http/test_http_tls.cpp (never shipped, never run by the game or the server).

    tls_fixture_server.py CERT KEY PORT_FILE MAX_CONNECTIONS

Binds 127.0.0.1 on an ephemeral port, writes the port to PORT_FILE, answers "GET" with a fixed body, an ETag and
Content-Length, and exits after MAX_CONNECTIONS accepted TCP connections (a failed TLS handshake counts). The
certificate in testdata/tls is self-signed and test-only: it must be refused unless a client names it as its CA.
"""
import socket
import ssl
import sys

BODY = b"hello over tls\n"


def main() -> int:
    cert, key, port_file, max_conn = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(cert, key)
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", 0))
    srv.listen(8)
    srv.settimeout(20)
    with open(port_file, "w") as f:
        f.write(str(srv.getsockname()[1]))
    served = 0
    while served < max_conn:
        try:
            raw, _ = srv.accept()
        except socket.timeout:
            return 2
        served += 1
        raw.settimeout(5)
        try:
            with ctx.wrap_socket(raw, server_side=True) as tls:
                data = b""
                while b"\r\n\r\n" not in data:
                    chunk = tls.recv(4096)
                    if not chunk:
                        break
                    data += chunk
                head = (
                    "HTTP/1.1 200 OK\r\nContent-Length: %d\r\nETag: \"tls-1\"\r\nConnection: close\r\n\r\n" % len(BODY)
                ).encode()
                tls.sendall(head + BODY)
        except (ssl.SSLError, OSError):
            pass   # a client that refuses the certificate aborts the handshake
        finally:
            try:
                raw.close()
            except OSError:
                pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
