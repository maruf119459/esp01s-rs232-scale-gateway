#!/usr/bin/env python3
"""Host emulation of the stalled-client scenario (standard library only).

An emulated UART delivers 17-byte lines at baud/10 bytes/s into a 256-byte ring
buffer. The loop drains it and forwards every line to two real TCP clients on
the loopback interface: one reads, one never reads.
  gated   : write only if the socket is writable (else skip the client)
  ungated : blocking write with the 5 s timeout of the ESP8266 Arduino core
This runs on a PC, not on an ESP8266.

  python emulate_stall.py [--seconds 60] [--out results.json]
"""
import argparse, json, multiprocessing as mp, platform, select, socket, threading, time

LINE = b"ST,GS,+  12.50kg\n"          # 17 bytes
RING, SNDBUF, TIMEOUT = 256, 2920, 5.0


def run(a):
    baud, gated, T, rep = a
    srv = socket.socket(); srv.bind(("127.0.0.1", 0)); srv.listen(2)
    def client(rcv=None):
        c = socket.socket()
        if rcv: c.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, rcv)
        c.connect(srv.getsockname()); s, _ = srv.accept()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SNDBUF)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(TIMEOUT); return c, s
    hc, hs = client(); sc, ss = client(256)
    got = [0]
    def reader():
        while True:
            b = hc.recv(4096)
            if not b: return
            got[0] += b.count(b"\n")
    th = threading.Thread(target=reader, daemon=True); th.start()
    rate = baud / 10.0
    produced = lost = lines = skips = 0; ring = bytearray(); frame = bytearray(); worst = 0.0
    t0 = time.perf_counter()
    while True:
        tl = time.perf_counter()
        if tl - t0 >= T: break
        due = int((tl - t0) * rate)                # bytes that arrived since the last pass
        while produced < due:
            if len(ring) < RING: ring.append(LINE[produced % len(LINE)])
            else: lost += 1
            produced += 1
        data, ring = ring, bytearray()
        for ch in data:
            frame.append(ch)
            if ch != 10: continue
            out, frame = bytes(frame), bytearray(); lines += 1
            for s in (hs, ss):
                if gated and not select.select([], [s], [], 0)[1]: skips += 1; continue
                try: s.sendall(out)
                except socket.timeout: pass
        worst = max(worst, time.perf_counter() - tl)
        time.sleep(0.001)
    el = time.perf_counter() - t0
    missed = max(0, int(el * rate) - produced)     # arrived during a last blocked pass
    lost += max(0, missed - RING); produced += missed
    time.sleep(0.3); hs.close(); th.join(2)
    return dict(baud=baud, gated=gated, repetition=rep, seconds=T, produced_B=produced, lost_B=lost,
                loss_pct=round(100 * lost / produced, 2), lines_parsed=lines,
                lines_expected=produced // len(LINE), healthy_lines=got[0], gate_skips=skips, max_loop_s=round(worst, 4))


if __name__ == "__main__":
    p = argparse.ArgumentParser(); p.add_argument("--seconds", type=int, default=60); p.add_argument("--out", default="results.json")
    a = p.parse_args()
    jobs = [(b, g, a.seconds, r) for b in (2400, 4800, 9600) for g in (True, False) for r in (1, 2)]
    with mp.Pool(len(jobs)) as pool: res = pool.map(run, jobs, chunksize=1)
    json.dump(dict(platform=platform.platform(), results=res), open(a.out, "w"), indent=1)
    for r in res: print(r)
