#!/usr/bin/env python3
"""Windows-side reverse-TCP X11 relay connecting local VcXsrv (127.0.0.1:6001) to WSL2."""
import argparse
import socket
import threading
import time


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


def _open_channel(wsl_host: str, data_port: int, x11_port: int) -> None:
    try:
        x_sock = socket.create_connection(("127.0.0.1", x11_port), timeout=5.0)
        x_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
        return
    try:
        d_sock = socket.create_connection((wsl_host, data_port), timeout=5.0)
        d_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
        x_sock.close()
        return
    threading.Thread(target=_pipe, args=(x_sock, d_sock), daemon=True).start()
    threading.Thread(target=_pipe, args=(d_sock, x_sock), daemon=True).start()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--wsl-host", default="127.0.0.1")
    ap.add_argument("--ctrl-port", type=int, default=16001)
    ap.add_argument("--data-port", type=int, default=16002)
    ap.add_argument("--x11-port", type=int, default=6001)
    ap.add_argument("--lock-port", type=int, default=16009)
    args = ap.parse_args()

    # Single-instance guard so repeated launches of start_px4_gazebo_sim.bat do not fight over ctrl_port.
    lock_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        lock_sock.bind(("127.0.0.1", args.lock_port))
        lock_sock.listen(1)
    except OSError:
        print(f"[x11_win_bridge] Already running (lock port {args.lock_port} busy); exiting.", flush=True)
        return

    while True:
        try:
            ctrl = socket.create_connection((args.wsl_host, args.ctrl_port), timeout=3.0)
            ctrl.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print(f"[x11_win_bridge] Connected to WSL {args.wsl_host}:{args.ctrl_port} -> VcXsrv :{args.x11_port - 6000}", flush=True)
            while True:
                b = ctrl.recv(1)
                if not b:
                    break
                if b == b"N":
                    threading.Thread(
                        target=_open_channel,
                        args=(args.wsl_host, args.data_port, args.x11_port),
                        daemon=True,
                    ).start()
        except OSError:
            time.sleep(0.5)
        finally:
            try:
                ctrl.close()
            except Exception:
                pass


if __name__ == "__main__":
    main()
