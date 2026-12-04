#!/usr/bin/env python3
"""Ende-zu-Ende-Test fuer fleet_server.py + fleet_client.py mit Aufnahmen (kein Lidar noetig).

Ablauf:
  1. Server auf einem freien lokalen Port starten (eigener Prozess)
  2. A spielt die Laufaufnahme ab 0 s ab, B dieselbe Aufnahme ab 11,5 s (wie in fleet_sim.py),
     B startet, sobald A die ersten Scans geliefert hat; beide in Echtzeit, je eigener Prozess
  3. waehrenddessen /api/state mit 20 Hz abfragen (Pose je Umdrehungsnummer mitschreiben),
     /api/stream (SSE) kurz mitlesen, Fehlerfaelle der Schnittstelle pruefen (400, 409)
  4. danach C: Live-Weg des Senders mit der Tisch-Aufnahme ueber ReplaySource (--fake)
  5. Referenz: dieselbe Aufnahme offline mit fleetmap.map_capture kartieren und die Posen von
     A und B je Umdrehung damit vergleichen; Waende, Raster-PNG, Latenz und Verwerfungen pruefen

    py -3.13 fleet_test.py                               # Windows
    py -3.13 fleet_test.py --port 8800 --max-queue 3 --keep-log
    python3 fleet_test.py                                # Linux/WSL
"""
import argparse
import http.client
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WALK = os.path.join(HERE, "captures", "scan_20261204_211110.csv")
TABLE = os.path.join(HERE, "captures", "scan_20261204_210651.csv")
B_START = 11.5


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def get_json(base, path, timeout=5.0):
    with urllib.request.urlopen(base + path, timeout=timeout) as r:
        return json.loads(r.read())


def post(base, path, body, timeout=5.0):
    req = urllib.request.Request(base + path, data=body, headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


def wait_until(fn, timeout, step=0.1):
    t0 = time.time()
    while time.time() - t0 < timeout:
        v = fn()
        if v:
            return v
        time.sleep(step)
    return None


class Poller(threading.Thread):
    """Fragt /api/state ab und merkt sich je Einsatzkraft {seq: (state, x, y, theta, t_abfrage)}."""

    def __init__(self, base, hz=20.0):
        super().__init__(daemon=True)
        self.base, self.dt = base, 1.0 / hz
        self.track = {}
        self.max_queue_seen = 0
        self.poll_ms = []
        self.stop = False
        self.last = None

    def run(self):
        while not self.stop:
            t0 = time.perf_counter()
            try:
                s = get_json(self.base, "/api/state")
            except OSError:
                time.sleep(self.dt)
                continue
            self.poll_ms.append((time.perf_counter() - t0) * 1000)
            self.last = s
            self.max_queue_seen = max(self.max_queue_seen, s["stats"]["queue_depth"])
            for a in s["agents"]:
                if a["seq"] is not None and a["pose"] is not None:
                    p = a["pose"]
                    self.track.setdefault(a["name"], {}).setdefault(a["seq"], (a["state"], p["x"], p["y"], p["theta"], time.time()))
                elif a["seq"] is not None:
                    self.track.setdefault(a["name"], {}).setdefault(a["seq"], (a["state"], np.nan, np.nan, np.nan, time.time()))
            time.sleep(max(0.0, self.dt - (time.perf_counter() - t0)))


def read_sse(host, port, seconds=3.0):
    """Liest /api/stream und zaehlt die Ereignisarten."""
    conn = http.client.HTTPConnection(host, port, timeout=seconds + 2)
    conn.request("GET", "/api/stream?hz=10")
    r = conn.getresponse()
    counts, t0, first_state = {}, time.time(), None
    ctype = r.getheader("Content-Type")
    buf = b""
    while time.time() - t0 < seconds:
        line = r.fp.readline()
        if not line:
            break
        if line.startswith(b"event: "):
            ev = line[7:].strip().decode()
            counts[ev] = counts.get(ev, 0) + 1
        elif line.startswith(b"data: ") and first_state is None:
            buf = line[6:]
            try:
                first_state = json.loads(buf)
            except ValueError:
                pass
    conn.close()
    return ctype, counts, first_state


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compare(track, ref):
    """Posen (nur VERFOLGT) gegen Referenz je Umdrehung -> (n, median_m, p95_m, max_m, median_grad)."""
    e_p, e_a = [], []
    for seq, (state, x, y, th, _) in track.items():
        if state == "VERFOLGT" and np.isfinite(x) and seq in ref:
            r = ref[seq]
            e_p.append(np.hypot(x - r[0], y - r[1]))
            e_a.append(abs(np.degrees(wrap(th - r[2]))))
    if not e_p:
        return 0, np.nan, np.nan, np.nan, np.nan
    e_p, e_a = np.array(e_p), np.array(e_a)
    return len(e_p), np.median(e_p), np.percentile(e_p, 95), e_p.max(), np.median(e_a)


def check_revclock():
    """RevClock gegen die echten (sprunghaften) WSL-Ankunftszeiten der Aufnahmen pruefen."""
    from fleet_client import RevClock
    from rplidar_capture import load_capture

    out = []
    for path in (WALK, TABLE):
        d = load_capture(path)
        rev, tr, tt = d["rev"], d["t_raw"], d["t"]
        b = np.flatnonzero(np.diff(rev)) + 1
        seqs, arr, truth = rev[b - 1], tr[b], tt[b - 1]
        k0 = np.searchsorted(arr - arr[0], 2.0)  # wie --warmup 2
        seqs, arr, truth = seqs[k0:], arr[k0:], truth[k0:]
        c = RevClock()
        est = np.array([c(s, a) for s, a in zip(seqs, arr)])
        de = np.abs(np.diff(est) - np.diff(truth)) * 1000
        dr = np.abs(np.diff(arr) - np.diff(truth)) * 1000
        out.append((os.path.basename(path), np.percentile(dr, [50, 95, 100]), np.percentile(de, [50, 95, 100])))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=0, help="0 = freien Port suchen")
    ap.add_argument("--max-queue", type=int, default=10)
    ap.add_argument("--keep-log", action="store_true", help="Server-Ausgabe am Ende zeigen")
    ap.add_argument("--no-fake-live", action="store_true", help="Schritt 4 (Live-Weg mit --fake) auslassen")
    args = ap.parse_args()
    port = args.port or free_port()
    base = f"http://127.0.0.1:{port}"
    py = sys.executable
    results = []

    def check(name, ok, detail=""):
        results.append((name, bool(ok)))
        print(f"  [{'OK' if ok else 'FEHLER'}] {name}" + (f": {detail}" if detail else ""), flush=True)

    print(f"Server auf {base} ...", flush=True)
    log_path = os.path.join(tempfile.gettempdir(), f"fleet_test_server_{port}.log")
    srv_log = open(log_path if args.keep_log else os.devnull, "w")
    srv = subprocess.Popen([py, os.path.join(HERE, "fleet_server.py"), "--host", "127.0.0.1", "--port", str(port),
                            "--max-queue", str(args.max_queue), "--status", "5"], cwd=HERE,
                           stdout=srv_log, stderr=subprocess.STDOUT)
    procs = [srv]
    try:
        if not wait_until(lambda: _alive(base), 15):
            print("Server startet nicht")
            return 1

        # --- Schnittstelle: Fehlerfaelle ---
        st, r = post(base, "/api/scan", b"{kaputt")
        check("kaputtes JSON -> 400", st == 400, f"{st} {r.get('error')}")
        st, r = post(base, "/api/scan", json.dumps({"agent": "A B", "scans": [{}]}).encode())
        check("ungueltiger Name -> 400", st == 400, f"{st}")

        # --- A und B ---
        print("\nA: Laufaufnahme ab 0 s, B: ab 11,5 s (Echtzeit)", flush=True)
        poller = Poller(base)
        poller.start()
        cli = [py, os.path.join(HERE, "fleet_client.py"), "replay", WALK, "--server", base, "--quiet"]
        t_a = time.time()
        pa = subprocess.Popen(cli + ["--name", "A"], cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        procs.append(pa)
        wait_until(lambda: poller.last and any(a["name"] == "A" and a["processed"] >= 3 for a in poller.last["agents"]), 20)
        t_b = time.time()
        pb = subprocess.Popen(cli + ["--name", "B", "--start", str(B_START)], cwd=HERE,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        procs.append(pb)

        # Namenskonflikt: waehrend A sendet, mit anderer Sitzung als "A" senden
        time.sleep(3.0)
        fake = {"agent": "A", "session": "eindringling", "scans": [
            {"seq": 1, "t": 1.0, "period": 0.1, "angle": list(np.linspace(0, 359, 100)), "dist": [2000.0] * 100}]}
        st, r = post(base, "/api/scan", json.dumps(fake).encode())
        check("Name schon belegt -> 409", st == 409, f"{st} {r.get('error')}")

        ctype, sse_counts, sse_first = read_sse("127.0.0.1", port, 3.0)
        check("SSE /api/stream liefert state + map", ctype == "text/event-stream" and sse_counts.get("state", 0) >= 3
              and sse_counts.get("map", 0) >= 1 and sse_first is not None, f"{ctype}, {sse_counts}")

        out_a, _ = pa.communicate(timeout=60)
        out_b, _ = pb.communicate(timeout=10)
        time.sleep(1.5)            # Rest abarbeiten, Karte nachziehen lassen
        poller.stop = True
        poller.join()
        s = get_json(base, "/api/state")
        print("\nSender-Ausgabe (letzte Zeile):")
        print("  " + out_a.strip().splitlines()[-1])
        print("  " + out_b.strip().splitlines()[-1])

        # --- C: Live-Weg mit --fake ---
        if not args.no_fake_live:
            print("\nC: Live-Weg (RevClock, get_since) mit der Tisch-Aufnahme ueber ReplaySource, 8 s", flush=True)
            pc = subprocess.run([py, os.path.join(HERE, "fleet_client.py"), "live", "--fake", TABLE, "--name", "C",
                                 "--server", base, "--duration", "8", "--quiet"], cwd=HERE,
                                capture_output=True, text=True, timeout=60)
            print("  " + pc.stdout.strip().splitlines()[-1])
            time.sleep(1.0)
            s2 = get_json(base, "/api/state")
            c = next((a for a in s2["agents"] if a["name"] == "C"), None)
            check("C (Live-Weg) Scans angekommen + verarbeitet",
                  c is not None and c["received"] >= 40 and c["processed"] + c["dropped"] + c["empty"] >= c["received"] - 1,
                  f"empfangen {c and c['received']}, verarbeitet {c and c['processed']}, verworfen {c and c['dropped']}, "
                  f"Umlauf {c and c['period_ms']} ms, Zustand {c and c['state']}")
        else:
            s2 = s

        m = get_json(base, "/api/map")
        req = urllib.request.urlopen(base + m["raster"]["url"], timeout=5)
        png = req.read()
        final = get_json(base, "/api/state")
    finally:
        for p in procs[1:]:
            if p.poll() is None:
                p.kill()
        srv.terminate()
        try:
            srv.wait(5)
        except subprocess.TimeoutExpired:
            srv.kill()
        srv_log.close()
        if args.keep_log:
            print(f"\nServer-Ausgabe: {log_path}")

    # --- Auswertung ---
    print("\nReferenz: Aufnahme offline mit fleetmap.map_capture kartieren ...", flush=True)
    import fleetmap
    t0 = time.time()
    _, ref_poses = fleetmap.map_capture(WALK)
    ref = {int(rev): (x, y, th) for (_t, x, y, th, rev) in ref_poses}
    print(f"  {len(ref)} Referenzposen in {time.time() - t0:.1f} s")

    agents = {a["name"]: a for a in s["agents"]}
    print("\nErgebnis A/B (Zustand nach Ende der Wiedergabe):")
    for n in ("A", "B"):
        a = agents.get(n)
        if a is None:
            check(f"{n} beim Server bekannt", False)
            continue
        tr = poller.track.get(n, {})
        seqs = sorted(tr)
        n_c, med, p95, mx, ang = compare(tr, ref)
        first_trk = next((q for q in seqs if tr[q][0] == "VERFOLGT"), None)
        lat = a["latency_ms"]
        print(f"  {n}: {a['state']} Pose {a['pose']} | empfangen {a['received']}, verarbeitet {a['processed']}, "
              f"verworfen {a['dropped']}, abgelehnt {a['rejected']}, zu wenig Punkte {a['empty']}")
        print(f"     Latenz Empfang->verarbeitet median {lat['server_median']} / p95 {lat['server_p95']} / max {lat['server_max']} ms;"
              f" Absenden->verarbeitet median {lat['e2e_median']} / p95 {lat['e2e_p95']} / max {lat['e2e_max']} ms;"
              f" Ende Umdrehung->verarbeitet median {lat['lag_median']} ms")
        print(f"     {len(seqs)} Umdrehungen beobachtet, {n_c} davon VERFOLGT mit Referenz verglichen: "
              f"Abweichung median {med * 100:.1f} cm, p95 {p95 * 100:.1f} cm, max {mx * 100:.1f} cm, Richtung median {ang:.2f} Grad")
        check(f"{n} am Ende VERFOLGT", a["state"] == "VERFOLGT", a["state"])
        check(f"{n} Posen plausibel (median < 15 cm, p95 < 40 cm gegen Referenz)",
              n_c >= 30 and med < 0.15 and p95 < 0.40, f"{n_c} Vergleiche")
        if n == "B" and seqs:
            dt = (first_trk - seqs[0]) * (a["period_ms"] or 100.0) / 1000.0 if first_trk is not None else None
            check("B ordnet sich in A's Karte ein (<= 5 s nach dem ersten Scan)", dt is not None and dt <= 5.0,
                  f"erste VERFOLGT-Umdrehung {first_trk}, erste gesehene {seqs[0]} -> {dt and round(dt, 1)} s")
    ev = [e for e in s["events"] if e["src"] == "engine"]
    print("\nEngine-Ereignisse:")
    for e in ev:
        print(f"  {e['t'] - (ev[0]['t'] if ev else 0):6.2f} s  {e['text']}")

    st = final["stats"]
    mm = final["map"]
    print(f"\nServer gesamt: empfangen {st['received']}, verarbeitet {st['processed']}, verworfen {st['dropped']}, "
          f"abgelehnt {st['rejected']}, Engine-Fehler {st['errors']}, ms/Scan {st['ms_per_scan']}, "
          f"Last {st['worker_load']}, max. Schlangentiefe gesehen {poller.max_queue_seen} (Grenze {st['max_queue']} je Kraft)")
    print(f"Karte: Version {mm['version']}, {mm['walls']} Waende ({mm['wall_length_m']} m), {mm['edges']} kurze Kanten, "
          f"{mm['doors']} Durchgaenge, {mm['points']} Hindernispunkte | Waende {mm['walls_ms']} ms, Aufbau {mm['build_ms']} ms, "
          f"Kopie im Worker {mm['copy_ms']} ms | JSON {mm['json_kb']} kB, PNG {mm['png_kb']} kB")
    print(f"/api/state-Abfrage: median {np.median(poller.poll_ms):.1f} ms, max {np.max(poller.poll_ms):.1f} ms "
          f"({len(poller.poll_ms)} Abfragen)")
    check("Waende gemeldet (>= 3, >= 5 m)", mm["walls"] >= 3 and mm["wall_length_m"] >= 5.0)
    check("Karten-JSON vollstaendig", len(m["walls"]) == mm["walls"] and len(m["points"]) == 2 * mm["points"]
          and m["raster"]["width"] > 0)
    try:
        import io

        from PIL import Image
        im = Image.open(io.BytesIO(png))
        im.load()
        px = np.asarray(im)
        check("Raster-PNG lesbar, Groesse passt", im.size == (m["raster"]["width"], m["raster"]["height"])
              and (px == 1).any() and (px == 2).any(), f"{im.size}, Modus {im.mode}, {len(png) / 1024:.1f} kB")
    except ImportError:
        check("Raster-PNG beginnt mit PNG-Signatur", png[:8] == b"\x89PNG\r\n\x1a\n")
    check("keine Engine-Fehler", st["errors"] == 0, st["last_error"] or "")

    print("\nRevClock gegen echte Ankunftszeiten der Aufnahmen (WSL) (Fehler im Abstand aufeinanderfolgender Umdrehungen, ms p50/p95/max):")
    for name, raw, rc in check_revclock():
        print(f"  {name}: Ankunftszeit roh {np.round(raw, 1)} -> RevClock {np.round(rc, 1)}")
        check(f"RevClock {name} max < 15 ms", rc[2] < 15.0)

    n_fail = sum(not ok for _, ok in results)
    print(f"\n{len(results) - n_fail}/{len(results)} Pruefungen bestanden")
    return 1 if n_fail else 0


def _alive(base):
    try:
        get_json(base, "/api/state", timeout=1.0)
        return True
    except OSError:
        return False


if __name__ == "__main__":
    sys.exit(main())
