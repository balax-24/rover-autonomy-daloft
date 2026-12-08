#!/usr/bin/env python3
"""WSL-side reverse-TCP X11 display bridge (DISPLAY=127.0.0.1:1 -> Windows VcXsrv).

Accepts an outbound control connection from x11_win_bridge.py on 0.0.0.0:16001 and data
connections on 0.0.0.0:16002, bypassing Windows Defender Firewall inbound WSL2 blocks.
"""
import argparse
import socket
import threading


def _pipe(src: socket.socket, dst: socket.socket) -> None:
    try:
        while True:
            data = src.recv(65536)
            if not data:
                break
            dst.sendall(data)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                s.close()
            except OSError:
                pass


def _listen(host: str, port: int) -> socket.socket:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(32)
    return srv


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--display-port", type=int, default=6001)
    ap.add_argument("--ctrl-port", type=int, default=16001)
    ap.add_argument("--data-port", type=int, default=16002)
    args = ap.parse_args()

    ctrl_srv = _listen("0.0.0.0", args.ctrl_port)
    data_srv = _listen("0.0.0.0", args.data_port)
    x11_srv = _listen("127.0.0.1", args.display_port)

    ctrl_lock = threading.Lock()
    ctrl_holder = {"sock": None}
    ctrl_ready = threading.Event()

    def _accept_ctrl() -> None:
        while True:
            conn, _ = ctrl_srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with ctrl_lock:
                old = ctrl_holder["sock"]
                ctrl_holder["sock"] = conn
                ctrl_ready.set()
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass

    threading.Thread(target=_accept_ctrl, daemon=True).start()
    print(f"[x11_wsl_bridge] Listening X11 on 127.0.0.1:{args.display_port}, ctrl:{args.ctrl_port}, data:{args.data_port}", flush=True)

    while True:
        x_sock, _ = x11_srv.accept()
        x_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        if not ctrl_ready.wait(timeout=10.0):
            x_sock.close()
            continue
        with ctrl_lock:
            cs = ctrl_holder["sock"]
            if cs is None:
                x_sock.close()
                continue
            try:
                cs.sendall(b"N")
            except OSError:
                ctrl_holder["sock"] = None
                ctrl_ready.clear()
                x_sock.close()
                continue
        data_srv.settimeout(10.0)
        try:
            d_sock, _ = data_srv.accept()
            d_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            x_sock.close()
            continue
        threading.Thread(target=_pipe, args=(x_sock, d_sock), daemon=True).start()
        threading.Thread(target=_pipe, args=(d_sock, x_sock), daemon=True).start()


if __name__ == "__main__":
    main()
