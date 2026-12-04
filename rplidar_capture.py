#!/usr/bin/env python3
"""Rohdaten-Aufnahme fuer den RPLIDAR C1 - jede einzelne Messung wird gespeichert.

Aufnahme (Ende mit Strg+C):
    python3 rplidar_capture.py
    python3 rplidar_capture.py --note "Flur EG, Sensor in der Hand" --duration 120

Ergebnis in ./captures/:
    scan_YYYYMMDD_HHMMSS.csv   eine Zeile pro Messung
    scan_YYYYMMDD_HHMMSS.json  Metadaten (Geraet, Start/Ende, Notiz, Zaehler)

CSV-Spalten:
    t          Unix-Zeit in s (Empfangszeit des seriellen Blocks, Aufloesung ca. 1-3 ms)
    rev        Umdrehungsnummer (0 = angebrochene Umdrehung vor dem ersten Startsignal)
    angle_deg  Winkel 0-360, 0 = Vorderseite des Lidars, im Uhrzeigersinn
    dist_mm    Distanz in mm, 0 = kein Echo (bewusst mitgespeichert)
    quality    Signalqualitaet 0-63
    start      1 = erste Messung einer neuen Umdrehung
               (der C1 setzt sie bei ca. 356-359 Grad, jede Umdrehung laeuft also einmal ueber 360 -> 0)

Spaeter laden:
    from rplidar_capture import load_capture, iter_revolutions
    data = load_capture("captures/scan_....csv")       # dict mit numpy-Arrays je Spalte
    for rev, t, angle, dist, quality in iter_revolutions(data):
        ...
"""
import argparse
import json
import os
import sys
import time
from datetime import datetime

import serial

from rplidar_c1 import CMD_SCAN, RPLidarC1

COLUMNS = ["t", "rev", "angle_deg", "dist_mm", "quality", "start"]
CAPTURE_NAME = r"scan_\d{8}_\d{6}\.csv(\.gz)?$"  # nur Rohaufnahmen, keine *_trajectory.csv o.ae.
NO_DATA_TIMEOUT = 5.0  # s ohne Daten -> Aufnahme beenden (Kabel ab o.ae.)


def capture(port, baud, out_dir, note, duration):
    os.makedirs(out_dir, exist_ok=True)
    base = os.path.join(out_dir, datetime.now().strftime("scan_%Y%m%d_%H%M%S"))
    csv_path, meta_path = base + ".csv", base + ".json"

    lidar = RPLidarC1(port, baud)
    info = lidar.get_info()
    status, err = lidar.get_health()
    meta = {
        "device": "Slamtec RPLIDAR C1",
        "info": info,
        "health": {"status": status, "error_code": err},
        "port": lidar.port,
        "baud": baud,
        "note": note,
        "columns": COLUMNS,
        "start_unix": time.time(),
        "time_source": "Ankunftszeit (Systemuhr); unter WSL sprunghaft -> load_capture rechnet aus der Messnummer neu",
        "start_local": datetime.now().isoformat(timespec="seconds"),
    }

    def write_meta():
        with open(meta_path, "w") as m:
            json.dump(meta, m, indent=2, ensure_ascii=False)

    write_meta()
    print(f"Geraet: {info}  Health: {status}")
    print(f"Schreibe nach {csv_path}")
    print("Aufnahme laeuft - Ende mit Strg+C\n")

    ser = lidar.ser
    lidar.stop()
    lidar._send(CMD_SCAN)
    lidar._read_descriptor()

    n_total = n_echo = 0
    rev = 0
    end_reason = "Strg+C"
    t_start = time.time()
    t_status = t_start
    rev_at_status = 0
    t_last_data = t_start
    buf = b""
    f = open(csv_path, "w", buffering=1 << 20)
    f.write(",".join(COLUMNS) + "\n")
    try:
        while True:
            chunk = ser.read(max(5, ser.in_waiting))
            t = time.time()
            if not chunk:  # Motor laeuft nach dem Start erst 1-2 s hoch -> etwas Geduld
                if t - t_last_data > NO_DATA_TIMEOUT:
                    end_reason = f"keine Daten vom Lidar seit {NO_DATA_TIMEOUT:g} s"
                    break
                continue
            t_last_data = t
            buf += chunk
            lines = []
            while len(buf) >= 5:
                b0, b1 = buf[0], buf[1]
                s, ns, c = b0 & 1, (b0 >> 1) & 1, b1 & 1
                if s == ns or c != 1:  # Pruefbits falsch -> neu synchronisieren
                    buf = buf[1:]
                    continue
                pkt, buf = buf[:5], buf[5:]
                if s:
                    rev += 1
                quality = pkt[0] >> 2
                angle = ((pkt[1] >> 1) | (pkt[2] << 7)) / 64.0
                dist = (pkt[3] | (pkt[4] << 8)) / 4.0
                lines.append(f"{t:.6f},{rev},{angle:.4f},{dist:.2f},{quality},{s}\n")
                n_total += 1
                n_echo += dist > 0
                if s:  # nach jeder Umdrehung auf die Platte -> bei Kabelabriss geht nichts verloren
                    f.writelines(lines)
                    lines = []
                    f.flush()
            f.writelines(lines)

            if t - t_status >= 1.0:
                hz = (rev - rev_at_status) / (t - t_status)
                size_mb = f.tell() / 1e6
                print(f"\r{t - t_start:6.0f} s | {rev:6d} Umdrehungen ({hz:4.1f} Hz) | "
                      f"{n_total:9d} Messungen, {n_echo / max(n_total, 1) * 100:3.0f} % mit Echo | {size_mb:7.1f} MB",
                      end="", flush=True)
                t_status, rev_at_status = t, rev
            if duration and t - t_start >= duration:
                end_reason = f"--duration {duration:g} s erreicht"
                break
    except KeyboardInterrupt:
        pass
    except (serial.SerialException, OSError) as e:
        end_reason = f"Verbindung verloren: {e}"
    finally:
        f.flush()
        f.close()
        try:
            lidar.close()
        except Exception:
            pass
        t_end = time.time()
        meta.update({
            "end_unix": t_end,
            "duration_s": round(t_end - t_start, 3),
            "end_reason": end_reason,
            "revolutions": rev,
            "measurements": n_total,
            "measurements_with_echo": n_echo,
        })
        write_meta()
        print(f"\n\nBeendet ({end_reason}).")
        print(f"{rev} Umdrehungen, {n_total} Messungen ({n_echo} mit Echo) in {t_end - t_start:.1f} s")
        print(f"Daten:     {csv_path}\nMetadaten: {meta_path}")


# --- Laden fuer die spaetere Auswertung ---------------------------------------
def find_captures(folder="captures"):
    """Alle Rohaufnahmen (.csv oder gepackt .csv.gz), aelteste zuerst."""
    import re

    names = [n for n in os.listdir(folder) if re.fullmatch(CAPTURE_NAME, n)] if os.path.isdir(folder) else []
    return [os.path.join(folder, n) for n in sorted(names)]


def latest_capture(folder="captures"):
    files = find_captures(folder)
    if not files:
        raise SystemExit(f"Keine Aufnahme in {folder}/ gefunden")
    return files[-1]


def capture_base(path):
    """Pfad ohne .csv bzw. .csv.gz - Grundlage fuer abgeleitete Dateien."""
    for ext in (".csv.gz", ".csv"):
        if path.endswith(ext):
            return path[: -len(ext)]
    return path


def load_capture(path, retime=True):
    """CSV (auch gepackt als .csv.gz) laden -> dict {spalte: numpy-Array}.

    retime=True: Zeitstempel aus der laufenden Messnummer neu berechnen. Die gespeicherten Zeiten
    sind Ankunftszeiten am Rechner; ueber usbipd kommen Daten teils sekundenlang verzoegert und
    gebuendelt an, und die Systemuhr kann springen. Der Lidar misst dagegen in sehr gleichmaessigem
    Takt. Die Originalzeiten bleiben als "t_raw" erhalten.
    """
    import numpy as np

    a = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2).reshape(-1, len(COLUMNS))
    data = {
        "t": a[:, 0],
        "rev": a[:, 1].astype(np.int64),
        "angle_deg": a[:, 2],
        "dist_mm": a[:, 3],
        "quality": a[:, 4].astype(np.int64),
        "start": a[:, 5].astype(bool),
    }
    data["t_raw"] = data["t"]
    if retime and len(a) > 5000:
        data["t"], data["sample_rate_hz"] = retime_from_index(data["t_raw"])
    return data


def retime_from_index(t_raw):
    """Zeit = Startzeit + Messnummer / Messrate.

    Messrate = Anzahl Messungen / Spanne der Ankunftszeiten. Unter WSL laeuft die Uhr zwischendurch
    zu langsam und wird ruckartig an Windows angeglichen; im Mittel stimmt sie, die Spruenge
    dazwischen verschwinden durch die Neuberechnung. (Es gehen dabei keine Messungen verloren:
    der Winkel laeuft ueber jede scheinbare Pause nahtlos weiter.)
    Startzeit: untere Huelle der Ankunftszeiten in den ersten Sekunden (kleinste Verzoegerung).
    """
    import numpy as np

    span = t_raw[-1] - t_raw[0]
    dt = span / max(len(t_raw) - 1, 1)
    idx = np.arange(len(t_raw), dtype=float)
    first = idx < min(len(idx), int(3.0 / dt))
    t0 = float(np.min(t_raw[first] - idx[first] * dt))
    return t0 + idx * dt, 1.0 / dt


def iter_revolutions(data, with_no_echo=False):
    """Liefert je vollstaendiger Umdrehung (rev, t, angle_deg, dist_mm, quality).

    Die angebrochene erste (rev 0) und die letzte Umdrehung werden weggelassen.
    Mit with_no_echo=True bleiben Messungen ohne Echo (dist_mm == 0) enthalten.
    """
    import numpy as np

    rev = data["rev"]
    if len(rev) == 0:
        return
    bounds = np.flatnonzero(np.diff(rev)) + 1
    starts = np.r_[0, bounds]
    ends = np.r_[bounds, len(rev)]
    for s, e in zip(starts, ends):
        r = rev[s]
        if r == 0 or r == rev[-1]:
            continue
        sl = slice(s, e)
        keep = slice(None) if with_no_echo else data["dist_mm"][sl] > 0
        yield (int(r), data["t"][sl][keep], data["angle_deg"][sl][keep],
               data["dist_mm"][sl][keep], data["quality"][sl][keep])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="serieller Port, z.B. COM5 oder /dev/ttyUSB0 (Standard: automatisch)")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--out", default="captures", help="Zielordner")
    ap.add_argument("--note", default="", help="Freitext-Notiz, landet in der JSON-Datei")
    ap.add_argument("--duration", type=float, default=0, help="automatisch nach N Sekunden beenden (0 = unbegrenzt)")
    args = ap.parse_args()
    capture(args.port, args.baud, args.out, args.note, args.duration)
    return 0


if __name__ == "__main__":
    sys.exit(main())
