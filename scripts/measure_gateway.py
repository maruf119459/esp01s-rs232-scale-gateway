#!/usr/bin/env python3
"""
Measurement helper for the RS232 scale gateway paper (Section IV).
Standard library only - runs on Windows 11 with Python 3.8+.

Usage (replace 192.168.68.150 with your gateway IP or scale-bridge.local):

  python measure_gateway.py info     192.168.68.150
  python measure_gateway.py latency  192.168.68.150
  python measure_gateway.py recovery 192.168.68.150
  python measure_gateway.py stall    192.168.68.150 --port 2323 --seconds 60

Every command also writes its raw data to a CSV file next to the script.
"""
import argparse, csv, http.client, json, socket, statistics, sys, threading, time


def get(host, path="/weight", timeout=2.0):
    """One HTTP GET on a fresh connection (like a browser poll). Returns (ms, body) or (None, error)."""
    t0 = time.perf_counter()
    try:
        c = http.client.HTTPConnection(host, 80, timeout=timeout)
        c.request("GET", path, headers={"Cache-Control": "no-store"})
        r = c.getresponse()
        body = r.read()
        c.close()
        if r.status != 200:
            return None, f"HTTP {r.status}"
        return (time.perf_counter() - t0) * 1000.0, body
    except Exception as e:
        return None, str(e)


def get_json(host, timeout=2.0):
    ms, body = get(host, "/weight", timeout)
    if ms is None:
        return None
    try:
        return json.loads(body)
    except Exception:
        return None


def pct(values, p):
    v = sorted(values)
    k = (len(v) - 1) * p / 100.0
    lo, hi = int(k), min(int(k) + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


# ------------------------------------------------------------------ info
def cmd_info(a):
    j = get_json(a.host)
    if not j:
        sys.exit("Gateway not reachable at http://%s/weight" % a.host)
    print(json.dumps(j, indent=2))
    if "free_heap" in j:
        print(f"\nFree heap: {j['free_heap']} bytes = {j['free_heap']/1024:.1f} kB  -> Memory paragraph")


# ------------------------------------------------------------------ latency
def series(host, path, n, period):
    out, fails = [], 0
    for i in range(n):
        t_next = time.perf_counter() + period
        ms, _ = get(host, path)
        if ms is None:
            fails += 1
        else:
            out.append(ms)
        print(f"\r  {path:8s} {i+1}/{n}  last={ms if ms is None else round(ms,1)} ms   ", end="")
        time.sleep(max(0.0, t_next - time.perf_counter()))
    print()
    return out, fails


def cmd_latency(a):
    print(f"Paced requests: {a.n} x GET /weight and {a.n_dash} x GET / every {a.period*1000:.0f} ms")
    w, wf = series(a.host, "/weight", a.n, a.period)
    d, df = series(a.host, "/", a.n_dash, a.period)
    with open("latency.csv", "w", newline="") as f:
        wr = csv.writer(f); wr.writerow(["path", "ms"])
        wr.writerows([["/weight", x] for x in w] + [["/", x] for x in d])
    print("\n================ RESULTS (Table V, Latency paragraph) ================")
    if w:
        print(f"GET /weight : n={len(w)} failed={wf}  median={statistics.median(w):.0f} ms  "
              f"95th={pct(w,95):.0f} ms  min={min(w):.0f}  max={max(w):.0f}")
    if d:
        print(f"GET /       : n={len(d)} failed={df}  median={statistics.median(d):.0f} ms  "
              f"95th={pct(d,95):.0f} ms   -> 'Dashboard delivery' = median")
    print("Raw data: latency.csv")


# ------------------------------------------------------------------ recovery
def cmd_recovery(a):
    print("Polling the gateway every %.0f ms." % (a.period * 1000))
    print("1) Wait for 'UP'.  2) Turn the access point's Wi-Fi OFF (gateway goes DOWN).")
    print("3) Wait about 15 s (less than 40 s, so the failover portal does not open).")
    print("4) Turn the Wi-Fi back ON and press ENTER at that same moment.")
    print("5) The script prints the recovery time when the gateway answers again. Ctrl+C to stop.\n")
    t_on = {"t": None}

    def wait_enter():
        while True:
            if sys.stdin.readline() == "":
                return                      # stdin closed
            t_on["t"] = time.perf_counter()
            print(f"  [{time.strftime('%H:%M:%S')}] ENTER: access point back ON")
    threading.Thread(target=wait_enter, daemon=True).start()

    state, rows, results = None, [], []
    t_start = time.perf_counter()
    try:
        while True:
            ms, _ = get(a.host, "/weight", timeout=0.8)
            now = time.perf_counter()
            up = ms is not None
            rows.append([round(now - t_start, 3), int(up)])
            if up != state:
                print(f"  [{time.strftime('%H:%M:%S')}] gateway {'UP' if up else 'DOWN'}")
                if up and t_on["t"] is not None:
                    rec = now - t_on["t"]
                    results.append(rec)
                    j = get_json(a.host) or {}
                    print(f"  >>> Recovery time after AP back ON: {rec:.1f} s"
                          f"   (gateway-side last_outage_ms = {j.get('last_outage_ms')})")
                    t_on["t"] = None
                state = up
            time.sleep(max(0.0, a.period - (time.perf_counter() - now)))
    except KeyboardInterrupt:
        pass
    with open("recovery.csv", "w", newline="") as f:
        csv.writer(f).writerows([["t_s", "up"]] + rows)
    if results:
        print("\n================ RESULTS (Recovery paragraph, Table V) ================")
        print("Recovery times [s]: " + ", ".join(f"{r:.1f}" for r in results))
        print(f"Median over {len(results)} trials: {statistics.median(results):.1f} s")
    print("Raw data: recovery.csv")


# ------------------------------------------------------------------ stall
def cmd_stall(a):
    port, T = a.port, a.seconds
    j0 = get_json(a.host)
    if not j0:
        sys.exit("Gateway not reachable.")
    print(f"Mode reported by gateway: {j0.get('mode')}  (use 'raw' + a continuously streaming scale)")

    # healthy client: reads everything, counts bytes per second
    healthy = {"bytes": 0, "gaps": 0, "last": time.perf_counter(), "max_gap": 0.0}

    def healthy_reader():
        s = socket.create_connection((a.host, port), timeout=10)
        s.settimeout(1.0)
        while not stop.is_set():
            try:
                b = s.recv(4096)
                if not b:
                    break
                now = time.perf_counter()
                gap = now - healthy["last"]
                healthy["max_gap"] = max(healthy["max_gap"], gap)
                healthy["last"] = now
                healthy["bytes"] += len(b)
            except socket.timeout:
                continue
        s.close()

    stop = threading.Event()
    th = threading.Thread(target=healthy_reader, daemon=True); th.start()
    time.sleep(2)

    # stalled client: tiny receive buffer, never reads -> TCP receive window closes
    st = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    st.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256)
    st.connect((a.host, port))
    print(f"Stalled client connected (never reads). Running {T} s ...\n")
    healthy["max_gap"] = 0.0
    j_start = get_json(a.host, timeout=6) or j0
    rows = []
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < T:
        time.sleep(1)
        j = get_json(a.host, timeout=6)
        t = time.perf_counter() - t0
        if j:
            rows.append([round(t, 1), j.get("uart_overflows"), j.get("gate_skips"), j.get("lines_ok"), healthy["bytes"]])
            print(f"\r  t={t:5.1f}s  uart_overflows={j.get('uart_overflows')}  gate_skips={j.get('gate_skips')}  "
                  f"lines_ok={j.get('lines_ok')}  healthy_bytes={healthy['bytes']}   ", end="")
        else:
            rows.append([round(t, 1), None, None, None, healthy["bytes"]])
            print(f"\r  t={t:5.1f}s  HTTP did not answer (loop blocked?)                    ", end="")
    j_end = get_json(a.host, timeout=6) or {}
    stop.set(); st.close()
    with open("stall.csv", "w", newline="") as f:
        csv.writer(f).writerows([["t_s", "uart_overflows", "gate_skips", "lines_ok", "healthy_bytes"]] + rows)

    def d(k):
        try:
            return j_end[k] - j_start[k]
        except Exception:
            return "n/a"
    print("\n\n================ RESULTS (Client-failure isolation paragraph) ================")
    print(f"Duration                     : {T} s")
    print(f"uart_overflows increase      : {d('uart_overflows')}   <- value for the paper")
    print(f"gate_skips increase          : {d('gate_skips')}")
    print(f"valid lines parsed           : {d('lines_ok')}")
    print(f"healthy client received      : {healthy['bytes']} bytes, longest gap {healthy['max_gap']:.2f} s")
    print("Raw data: stall.csv")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("info"); p.add_argument("host")
    p = sp.add_parser("latency"); p.add_argument("host")
    p.add_argument("--n", type=int, default=200); p.add_argument("--n-dash", type=int, default=50)
    p.add_argument("--period", type=float, default=0.25)
    p = sp.add_parser("recovery"); p.add_argument("host"); p.add_argument("--period", type=float, default=0.2)
    p = sp.add_parser("stall"); p.add_argument("host"); p.add_argument("--port", type=int, default=2323)
    p.add_argument("--seconds", type=int, default=60)
    a = ap.parse_args()
    {"info": cmd_info, "latency": cmd_latency, "recovery": cmd_recovery, "stall": cmd_stall}[a.cmd](a)


if __name__ == "__main__":
    main()
