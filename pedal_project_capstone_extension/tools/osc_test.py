#!/usr/bin/env python3

import argparse, math, socket, statistics, struct, threading, time

PEDAL = ("192.168.4.1", 8000)
REPLY_PORT = 9000


def pad(b: bytes) -> bytes:
    return b + b"\0" * (4 - len(b) % 4)


def osc(address: str, *args) -> bytes:
    tags, data = ",", b""
    for a in args:
        if isinstance(a, int):
            tags += "i"; data += struct.pack(">i", a)
        else:
            tags += "f"; data += struct.pack(">f", float(a))
    return pad(address.encode()) + pad(tags.encode()) + data


def parse(pkt: bytes):
    addr = pkt[: pkt.index(b"\0")].decode()
    i = (len(addr) + 4) & ~3
    tags = pkt[i : pkt.index(b"\0", i)].decode()[1:]
    i = (i + len(tags) + 2 + 3) & ~3
    vals = []
    for t in tags:
        if t == "i": vals.append(struct.unpack(">i", pkt[i : i + 4])[0]); i += 4
        elif t == "f": vals.append(round(struct.unpack(">f", pkt[i : i + 4])[0], 3)); i += 4
    return addr, vals


def make_socket():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", REPLY_PORT))
    s.settimeout(0.5)
    return s


def drain(s, seconds, skip_meters=True):
    end = time.time() + seconds
    while time.time() < end:
        try:
            pkt, _ = s.recvfrom(512)
        except socket.timeout:
            continue
        addr, vals = parse(pkt)
        if skip_meters and addr in ("/pedal/meter", "/pedal/env", "/pedal/gate"):
            continue
        print(f"  {addr:20s} {vals[0] if vals else ''}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["hello", "set", "listen", "bad", "flood", "latency"])
    ap.add_argument("address", nargs="?")
    ap.add_argument("value", nargs="?", type=float)
    ap.add_argument("--int", action="store_true", help="send value as OSC int")
    ap.add_argument("--rate", type=float, default=200, help="flood: messages/sec")
    ap.add_argument("--seconds", type=float, default=10)
    ap.add_argument("--count", type=int, default=100, help="latency: number of pings")
    ap.add_argument("--load", action="store_true",
                    help="latency: move a knob (25 msgs/s, throttled) during the test")
    ap.add_argument("--throttle", type=float, default=0,
                    help="flood: max messages/sec actually sent (0 = no limit)")
    a = ap.parse_args()
    s = make_socket()

    if a.cmd == "hello":
        s.sendto(osc("/pedal/hello"), PEDAL)
        print("pedal settings:")
        drain(s, 1.5)

    elif a.cmd == "set":
        if not a.address or a.value is None:
            ap.error("usage: set /pedal/<param> <value>")
        v = int(a.value) if a.int else a.value
        s.sendto(osc(a.address, v), PEDAL)
        print(f"sent {a.address} {v}; replies (only if clamped/adjusted):")
        drain(s, 0.7)

    elif a.cmd == "listen":
        s.sendto(osc("/pedal/hello"), PEDAL)
        drain(s, 0.5)
        print("meters (Ctrl-C to stop):")
        try:
            while True:
                try:
                    pkt, _ = s.recvfrom(512)
                except socket.timeout:
                    continue
                addr, vals = parse(pkt)
                if addr == "/pedal/meter" and len(vals) == 2:
                    env, gate = vals
                    bar = "#" * int(min(env, 400) / 10)

                    print(f"\r  env {env:6.1f} {'OPEN' if gate else 'shut'} {bar}\033[K", end="", flush=True)
                elif addr not in ("/pedal/env", "/pedal/gate"):
                    print(f"\n  {addr} {vals}")
        except KeyboardInterrupt:
            print()

    elif a.cmd == "bad":
        cases = {
            "too short":       b"/ab",
            "misaligned":      osc("/pedal/mode", 1) + b"\0",
            "bundle":          pad(b"#bundle") + b"\0" * 8,
            "no slash":        pad(b"pedal/mode") + pad(b",i") + struct.pack(">i", 1),
            "truncated":       pad(b"/pedal/mode") + pad(b",i"),
            "string arg":      pad(b"/pedal/mode") + pad(b",s") + pad(b"hi"),
            "trailing bytes":  osc("/pedal/mode", 1) + b"\0" * 4,
            "unknown address": osc("/pedal/volume", 1.0),
            "NaN value":       pad(b"/pedal/level") + pad(b",f") + struct.pack(">f", math.nan),
            "out of range":    osc("/pedal/fuzz/drive", 99999.0),
        }
        for name, pkt in cases.items():
            print(f"sending {name}")
            s.sendto(pkt, PEDAL)
            time.sleep(0.2)
        print("out-of-range value (should be clamped to 200):")
        drain(s, 0.8)

    elif a.cmd == "flood":
        def ask(address, reply_addr):
            s.sendto(osc(address), PEDAL)
            end = time.time() + 1.5
            found = None
            while time.time() < end:
                try:
                    pkt, _ = s.recvfrom(512)
                except socket.timeout:
                    continue
                addr, vals = parse(pkt)
                if addr == reply_addr and vals:
                    found = vals[0]
            return found

        before = ask("/pedal/stats", "/pedal/rxtotal")
        if before is None:
            print("no reply to /pedal/stats")
            return
        n = int(a.rate * a.seconds)
        mode = f"throttled to {a.throttle:.0f}/s" if a.throttle > 0 else "unthrottled"
        print(f"knob makes {n} drive changes at {a.rate:.0f}/s, {mode}; watch late= on Serial")
        interval = 1.0 / a.throttle if a.throttle > 0 else 0.0
        t0 = time.time()
        next_send = t0
        last = None
        pending = False
        sent = 0
        for k in range(n):
            last = 25 + 24 * math.sin(k * 0.05)
            pending = True
            now = time.time()
            if interval == 0 or now >= next_send:
                s.sendto(osc("/pedal/fuzz/drive", last), PEDAL)
                sent += 1
                pending = False
                next_send = max(next_send + interval, now) if interval else now
            time.sleep(max(0, t0 + (k + 1) / a.rate - time.time()))
        if pending:          # always send the last value
            time.sleep(max(0, next_send - time.time()))
            s.sendto(osc("/pedal/fuzz/drive", last), PEDAL)
            sent += 1
        elapsed = time.time() - t0
        time.sleep(0.5)
        after = ask("/pedal/stats", "/pedal/rxtotal")
        final = ask("/pedal/get", "/pedal/fuzz/drive")
        got = (after - before - 1) if after is not None else None   # minus the 2nd stats request
        print(f"knob changes: {n}   packets sent: {sent} ({sent / elapsed:.0f}/s)")
        if got is not None:
            print(f"pedal received {got} of {sent} packets sent ({100 * got / sent:.1f}%)")
        ok = final is not None and abs(final - last) < 0.01
        print(f"final drive on pedal: {final}  (last sent {last:.3f})  -> {'MATCH' if ok else 'MISMATCH'}")
    elif a.cmd == "latency":
        s.sendto(osc("/pedal/hello"), PEDAL)
        drain(s, 0.5)
        stop = threading.Event()
        if a.load:
            def knob():
                k = 0
                while not stop.is_set():
                    s.sendto(osc("/pedal/fuzz/drive", 25 + 24 * math.sin(k * 0.2)), PEDAL)
                    k += 1
                    time.sleep(0.04)
            threading.Thread(target=knob, daemon=True).start()
        print(f"sending {a.count} pings, 4 per second{' while moving a knob' if a.load else ''}...")
        rtt, internal, tx, upper, lost = [], [], [], [], 0
        for seq in range(a.count):
            t_send = time.perf_counter()
            s.sendto(osc("/pedal/ping", seq), PEDAL)
            got_pong = got_tx = None
            deadline = t_send + 1.5
            while time.perf_counter() < deadline and (got_pong is None or got_tx is None):
                try:
                    pkt, _ = s.recvfrom(512)
                except socket.timeout:
                    continue
                addr, vals = parse(pkt)
                if addr == "/pedal/pong" and len(vals) == 2 and vals[0] == seq:
                    got_pong = (time.perf_counter(), vals[1])
                elif addr == "/pedal/pongtx" and len(vals) == 2 and vals[0] == seq:
                    got_tx = vals[1]
            if got_pong is None or got_tx is None:
                lost += 1
                print(f"  ping {seq}: no reply")
            else:
                r_ms = (got_pong[0] - t_send) * 1000
                i_ms = got_pong[1] / 1000
                tx_ms = got_tx / 1000
                rtt.append(r_ms); internal.append(i_ms); tx.append(tx_ms)
                upper.append(max(i_ms, r_ms - tx_ms))
            time.sleep(max(0, t_send + 0.25 - time.perf_counter()))
        stop.set()
        if not rtt:
            print("no replies: is the latency firmware uploaded and are you on PedalNet?")
            return
        def row(name, xs):
            xs = sorted(xs)
            p95 = xs[min(len(xs) - 1, int(0.95 * len(xs)))]
            print(f"  {name:38s} min {xs[0]:6.1f}  median {statistics.median(xs):6.1f}"
                  f"  p95 {p95:6.1f}  max {xs[-1]:6.1f} ms")
        print(f"\nreplies: {len(rtt)} of {a.count} ({lost} lost)")
        row("round trip (laptop measured)", rtt)
        row("on pedal: packet read -> in audio", internal)
        row("on pedal: sending the reply", tx)
        row("knob -> sound, estimate", upper)
        print("\nknob -> sound is somewhere between 'packet read -> in audio' and the round trip")

if __name__ == "__main__":
    main()
