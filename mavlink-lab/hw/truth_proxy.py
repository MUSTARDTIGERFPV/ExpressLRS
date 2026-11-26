#!/usr/bin/env python3
"""Hold SITL SERIAL0 open and relay it to short-lived clients.

Newer ArduPilot SITL exits ("Closed connection on SERIAL0 / Exitting") as soon as the SERIAL0 TCP client
disconnects. harness_v2.py opens and closes its truth link every run, so point it here instead:
    truth_proxy.py --sitl 127.0.0.1:5800 --listen 5850
    harness_v2.py --truth tcp:127.0.0.1:5850 ...
SITL output is copied to every connected client; client bytes are forwarded to SITL.
"""
import argparse, select, socket, time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sitl", default="127.0.0.1:5800")
    ap.add_argument("--listen", type=int, default=5850)
    a = ap.parse_args()
    host, port = a.sitl.split(":")
    while True:
        try:
            up = socket.create_connection((host, int(port)))
            break
        except OSError:
            time.sleep(1)
    print(f"connected to SITL {a.sitl}", flush=True)
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", a.listen))
    srv.listen(4)
    clients = []
    while True:
        r, _, _ = select.select([up, srv] + clients, [], [], 1.0)
        for s in r:
            if s is srv:
                c, addr = srv.accept()
                clients.append(c)
                print(f"client {addr}", flush=True)
            elif s is up:
                d = up.recv(65536)
                if not d:
                    print("SITL closed SERIAL0", flush=True)
                    return
                for c in list(clients):
                    try:
                        c.sendall(d)
                    except OSError:
                        clients.remove(c)
                        c.close()
            else:
                try:
                    d = s.recv(65536)
                except OSError:
                    d = b""
                if not d:
                    if s in clients:
                        clients.remove(s)
                    s.close()
                else:
                    up.sendall(d)


if __name__ == "__main__":
    main()
