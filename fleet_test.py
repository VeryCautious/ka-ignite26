#!/usr/bin/env python3
"""Ende-zu-Ende-Test fuer fleet_server.py + fleet_client.py mit Aufnahmen (kein Lidar noetig).

Ablauf:
  1. Server auf einem freien lokalen Port starten (eigener Prozess)
  2. A spielt die Laufaufnahme ab 0 s ab, B dieselbe Aufnahme ab 11,5 s (wie in fleet_sim.py),
     B startet, sobald A die ersten Scans geliefert hat; beide in Echtzeit, je eigener Prozess
  3. waehrenddessen /api/state mit 20 Hz abfragen (Pose je Umdrehungsnummer mitschreiben),
     /api/stream (SSE) kurz mitlesen, Fehlerfaelle der Schnittstelle pruefen (400, 409)
  4. danach C: Live-Weg des Senders mit der Tisch-Aufnahme ueber ReplaySource (--fake)
  5. Schnittstellen-Erweiterungen (ARCHITECTURE.md): /api/map?engine=2d, state.engines, scan3d
     (400 ohne joints0, waagrechte Gelenke -> 2D-Engine), simulierte Kraefte (others_truth, state.sim)
  6. Referenz: dieselbe Aufnahme offline mit fleetmap.map_capture kartieren und die Posen von
     A und B je Umdrehung damit vergleichen; Waende, Raster-PNG, Latenz und Verwerfungen pruefen

    py -3.13 fleet_test.py                               # Windows
    py -3.13 fleet_test.py --port 8800 --max-queue 3 --keep-log
    py -3.13 fleet_test.py --engines 2d                  # Server nur mit der 2D-Engine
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
    from fleet.sources.live import RevClock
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


def check_alignment():
    """Unit-Test der Sim-Ausrichtung (fleet_server.align_rigid_2d) mit bekannter Transformation.
    -> Liste (name, ok, detail)."""
    from fleet_server import align_rigid_2d, apply_align

    rng = np.random.default_rng(1)
    out = []
    phi, tx, ty = np.radians(37.0), 4.2, -1.3
    T = (phi, tx, ty)
    tru = np.c_[rng.uniform(-5, 5, (300, 2)), rng.uniform(-np.pi, np.pi, 300)]
    est = np.array([apply_align(T, p) for p in tru])
    est[:, :2] += rng.normal(0, 0.03, (300, 2))
    e_phi, e_tx, e_ty, rms = align_rigid_2d(est, tru)
    ok = abs(np.degrees(wrap(e_phi - phi))) < 0.5 and np.hypot(e_tx - tx, e_ty - ty) < 0.02 and 0.02 < rms < 0.06
    out.append(("Sim-Ausrichtung: Kabsch findet bekannte Transformation", ok,
                f"Drehung {np.degrees(e_phi):.2f} (soll 37), Versatz ({e_tx:.3f}, {e_ty:.3f}) (soll (4.2, -1.3)), "
                f"Rest {rms * 100:.1f} cm"))
    # eine Kraft steht still (Ausdehnung < 0,5 m): Drehung aus der Richtungsdifferenz
    tru1 = np.c_[np.full(30, 2.0) + rng.normal(0, 0.01, 30), np.full(30, 1.0), np.full(30, 0.3)]
    est1 = np.array([apply_align(T, p) for p in tru1])
    e_phi, e_tx, e_ty, rms = align_rigid_2d(est1, tru1)
    p_est = apply_align((e_phi, e_tx, e_ty), (2.0, 1.0, 0.3))
    p_ok = apply_align(T, (2.0, 1.0, 0.3))
    ok = abs(np.degrees(wrap(e_phi - phi))) < 0.1 and np.hypot(p_est[0] - p_ok[0], p_est[1] - p_ok[1]) < 0.01
    out.append(("Sim-Ausrichtung: eine stehende Kraft -> Drehung aus theta", ok,
                f"Drehung {np.degrees(e_phi):.2f} (soll 37), Rest {rms * 100:.1f} cm"))
    return out


def real_revolutions(path, n, skip=40):
    """n echte Umdrehungen (Winkel, Distanz mm) aus einer Aufnahme."""
    from rplidar_capture import iter_revolutions, load_capture

    revs = [(a, d) for _r, t, a, d, _q in iter_revolutions(load_capture(path)) if len(t) > 100]
    return revs[skip:skip + n]


def scan_msg(agent, session, revs, t0, **head):
    scans = []
    extra = head.pop("per_scan", None) or (lambda k: {})
    for k, (a, d) in enumerate(revs):
        scans.append({"seq": k + 1, "t": t0 + 0.1 * k, "period": 0.1, "angle": [round(float(v), 2) for v in a],
                      "dist": [round(float(v), 1) for v in d], **extra(k)})
    return {"agent": agent, "session": session, **head, "scans": scans}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=0, help="0 = freien Port suchen")
    ap.add_argument("--max-queue", type=int, default=10)
    ap.add_argument("--keep-log", action="store_true", help="Server-Ausgabe am Ende zeigen")
    ap.add_argument("--no-fake-live", action="store_true", help="Schritt 4 (Live-Weg mit --fake) auslassen")
    ap.add_argument("--engines", default=None, help="an den Server weiterreichen (Standard: dessen Standard)")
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
                            "--max-queue", str(args.max_queue), "--status", "5"]
                           + (["--engines", args.engines] if args.engines else []), cwd=HERE,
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

        # --- Erweiterungen der Schnittstelle (ARCHITECTURE.md) ---
        print("\nSchnittstellen-Erweiterungen (Engines, scan3d, Simulation)", flush=True)
        st0 = get_json(base, "/api/state")
        engs = {e["name"]: e for e in st0.get("engines", [])}
        check("state.engines vorhanden, 2d = Primaer-Engine mit Karten-Meta",
              "2d" in engs and engs["2d"]["view"] == "2d" and engs["2d"]["primary"]
              and engs["2d"]["map"].get("version", 0) >= 1 and st0["map"] == engs["2d"]["map"],
              ", ".join(f"{e['name']} ({e['title']}, {e['kinds']})" for e in st0.get("engines", [])))
        for _ in range(3):   # Karte koennte sich zwischen den Abfragen aendern
            r1 = urllib.request.urlopen(base + "/api/map", timeout=5).read()
            r2 = urllib.request.urlopen(base + "/api/map?engine=2d", timeout=5).read()
            if r1 == r2:
                break
        check("/api/map?engine=2d gleich /api/map", r1 == r2, f"{len(r1)} / {len(r2)} Bytes")
        m0 = get_json(base, "/api/map?points=0")
        p1 = urllib.request.urlopen(base + "/api/map.png", timeout=5).read()
        p2 = urllib.request.urlopen(base + "/api/2d/map.png", timeout=5).read()
        check("/api/map?points=0 ohne Punkte, /api/map.png = /api/2d/map.png",
              m0["points"] is None and m0["engine"] == "2d" and "walls" in m0 and p1 == p2 and p1[:4] == b"\x89PNG")
        try:
            urllib.request.urlopen(base + "/api/map?engine=gibtsnicht", timeout=5)
            code = 200
        except urllib.error.HTTPError as e:
            code = e.code
        check("unbekannte Engine -> 404", code == 404, f"{code}")

        revs = real_revolutions(TABLE, 5)
        t0 = time.time()
        msg = scan_msg("D", "drei-d", revs[:1], t0, kind="scan3d", source="live3d")
        st, r = post(base, "/api/scan", json.dumps(msg).encode())
        check("scan3d ohne joints0 -> 400", st == 400, f"{st} {r.get('error')}")
        msg = scan_msg("D", "drei-d", revs, t0, kind="scan3d", source="live3d",
                       mount={"type": "two_axis", "axes": ["z", "x"], "height": 1.2},
                       per_scan=lambda k: {"joints0": [0.0, 0.0], "joints1": [0.0, 0.0]})
        st, r = post(base, "/api/scan", json.dumps(msg).encode())
        time.sleep(1.0)
        sd = get_json(base, "/api/state")
        d = next((a for a in sd["agents"] if a["name"] == "D"), None)
        check("scan3d mit waagrechten Gelenken (0, 0) angenommen + von der 2D-Engine verarbeitet",
              st == 200 and r.get("accepted") == 5 and d is not None and d["processed"] == 5 and d["empty"] == 0
              and d["kind"] == "scan3d" and d["joints"] == [0.0, 0.0] and d["state"] in ("WARTET", "VERFOLGT", "UNSICHER"),
              f"HTTP {st}, angenommen {r.get('accepted')}, verarbeitet {d and d['processed']}, Zustand {d and d['state']}")

        # simulierte Kraefte: others_truth (gleiche Welt, Sim-Rahmen), state.sim
        truth = lambda x, y: (lambda k: {"truth": [x, y + 0.01 * k, 0.5]})
        ms1 = scan_msg("S1", "sim-1", revs[:2], t0, source="sim", sim=True, world="testwelt", per_scan=truth(1.0, 2.0))
        ms2 = scan_msg("S2", "sim-2", revs[:2], t0, source="sim", sim=True, world="testwelt", per_scan=truth(5.0, 6.0))
        ms3 = scan_msg("S3", "sim-3", revs[:2], t0, source="sim", sim=True, world="andere", per_scan=truth(9.0, 9.0))
        post(base, "/api/scan", json.dumps(ms1).encode())
        post(base, "/api/scan", json.dumps(ms3).encode())
        st, r = post(base, "/api/scan", json.dumps(ms2).encode())
        ot = r.get("others_truth")
        check("others_truth: andere Sim-Kraefte derselben Welt", st == 200 and ot is not None
              and [o[0] for o in ot] == ["S1"] and abs(ot[0][1] - 1.0) < 1e-6 and abs(ot[0][2] - 2.01) < 1e-6, f"{ot}")
        st, r = post(base, "/api/scan", json.dumps(scan_msg("D", "drei-d", revs[:1], t0 + 5, kind="scan3d",
                     per_scan=lambda k: {"joints0": [0.0, 0.0]})).encode())
        check("keine others_truth fuer echte Sender", st == 200 and "others_truth" not in r, f"{st} {sorted(r)}")
        time.sleep(0.5)
        ss = get_json(base, "/api/state")
        s1 = next((a for a in ss["agents"] if a["name"] == "S1"), {})
        check("state.sim + Agent-Felder der Simulation", ss["sim"]["active"] and ss["sim"]["worlds"] == ["andere", "testwelt"]
              and s1.get("sim") is True and s1.get("world") == "testwelt" and s1.get("source") == "sim"
              and "truth" in s1 and "truth_error_m" in s1, f"{ss['sim']}")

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

    print("\nSim-Ausrichtung (Unit-Test):")
    for name, ok, detail in check_alignment():
        check(name, ok, detail)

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
