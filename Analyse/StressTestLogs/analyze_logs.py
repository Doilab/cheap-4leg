#!/usr/bin/env python3
"""
Wertet die Logs von poll_url.py aus (V1.txt, V2.txt, ...).

Aufruf:
    python3 analyze_logs.py                 # alle V*.txt im aktuellen Ordner
    python3 analyze_logs.py V*.txt          # bestimmte Dateien
    python3 analyze_logs.py logs/ --outlier-ms 500

Ausgewertet wird:
  * Dauer der Experimente (wie viele voll durchgelaufen, wie viele nicht, Durchschnitt)
  * Verbindung: Durchschnitts-Latenz, Ausreisser ueber der Schwelle (Standard 1000 ms)
  * Alle Calls (wf, wb, ...) ueber alle Logs aufsummiert, mit Anteil in % und Calls pro Minute
  * Hitze-Verteilung (nur Logs, die eine haben): k=0 kalt, w=1 warm, h=2 heiss
    Mittelwert pro Zelle, Gelenk (Spalte), Bein (Zeile) und gesamt

Definition "Dauer": Zeit von der ersten bis zur letzten Anfrage plus ein Intervall
(damit ein voller 20-Min-Lauf auch 20:00 ergibt). Bei Abbruch durch den Nutzer
wird das Intervall nicht addiert.
"""
import argparse
import glob
import os
import re
import sys
from dataclasses import dataclass, field

HEAT_VALUE = {"k": 0, "w": 1, "h": 2}   # kalt / warm / heiss
JOINTS = ["B", "M", "T"]
LEGS = 4

RE_HEADER = re.compile(r"Polling\s+(\S+)\s+every\s+([\d.]+)s\s+for\s+([\d.]+)\s+min")
RE_OK = re.compile(r"^\[(\d\d):(\d\d):(\d\d)\]\s+#\d+\s+OK\s+\d+\s+\d+\s*B\s+([\d.]+)\s*ms")
RE_FAIL = re.compile(r"^\[(\d\d):(\d\d):(\d\d)\]\s+#\d+\s+FAIL")
RE_CALL = re.compile(r"^\s*([A-Za-z]+)\s*:\s*(\d+)\s*$")
RE_HEAT_HEAD = re.compile(r"^\s*B\s+M\s+T\s*$", re.I)
RE_HEAT_ROW = re.compile(r"^\s*([0-3])\s+([kwhKWH])\s+([kwhKWH])\s+([kwhKWH])\s*$")


@dataclass
class Log:
    name: str
    url: str = ""
    interval: float = 0.0
    planned_min: float = 0.0
    stamps: list = field(default_factory=list)      # Sekunden, auch ueber Mitternacht
    latencies: list = field(default_factory=list)   # ms, nur erfolgreiche Anfragen
    fails: int = 0
    stopped: bool = False
    calls: dict = field(default_factory=dict)
    heat: list = None                               # 4 x 3 Zahlen oder None

    @property
    def requests(self):
        return len(self.stamps)

    @property
    def duration_s(self):
        if not self.stamps:
            return 0.0
        span = self.stamps[-1] - self.stamps[0]
        return span if self.stopped else span + self.interval

    @property
    def complete(self):
        if self.stopped or self.interval <= 0:
            return False
        expected = round(self.planned_min * 60 / self.interval)
        return self.requests >= expected

    @property
    def reason(self):
        return "Abbruch durch Nutzer" if self.stopped else "weniger Anfragen als geplant"


def parse_log(path):
    log = Log(name=os.path.basename(path))
    with open(path, encoding="utf-8", errors="replace") as f:
        lines = f.read().splitlines()

    day_offset = 0
    last_raw = None
    in_summary = False
    heat_rows = None   # None = noch kein Raster gesehen

    def stamp(h, m, s):
        nonlocal day_offset, last_raw
        raw = int(h) * 3600 + int(m) * 60 + int(s)
        if last_raw is not None and raw < last_raw:   # Mitternacht ueberschritten
            day_offset += 86400
        last_raw = raw
        return raw + day_offset

    for line in lines:
        m = RE_HEADER.search(line)
        if m:
            log.url, log.interval, log.planned_min = m.group(1), float(m.group(2)), float(m.group(3))
            continue

        m = RE_OK.match(line)
        if m:
            log.stamps.append(stamp(*m.group(1, 2, 3)))
            log.latencies.append(float(m.group(4)))
            continue

        m = RE_FAIL.match(line)
        if m:
            log.stamps.append(stamp(*m.group(1, 2, 3)))
            log.fails += 1
            continue

        if "Stopped by user" in line:
            log.stopped = True
            continue
        if line.strip().startswith("--- Summary"):
            in_summary = True
            continue

        if RE_HEAT_HEAD.match(line):
            heat_rows = []
            continue
        if heat_rows is not None:
            m = RE_HEAT_ROW.match(line)
            if m:
                heat_rows.append([HEAT_VALUE[c.lower()] for c in m.group(2, 3, 4)])
                continue

        if in_summary:
            m = RE_CALL.match(line)
            if m:
                log.calls[m.group(1)] = int(m.group(2))

    if heat_rows and len(heat_rows) == LEGS:
        log.heat = heat_rows
    elif heat_rows:
        print(f"Warnung: {log.name}: Hitze-Raster unvollstaendig ({len(heat_rows)} Zeilen), wird ignoriert",
              file=sys.stderr)
    return log


def natural_key(path):
    return [int(t) if t.isdigit() else t.lower() for t in re.split(r"(\d+)", os.path.basename(path))]


def collect_files(args):
    files = []
    for p in args or ["V*.txt"]:
        if os.path.isdir(p):
            files += glob.glob(os.path.join(p, "*.txt"))
        else:
            files += glob.glob(p)
    return sorted(set(files), key=natural_key)


def mean(values):
    return sum(values) / len(values) if values else float("nan")


def fmt_min(seconds):
    return f"{seconds / 60:.1f} min"


def main():
    ap = argparse.ArgumentParser(description="Logs von poll_url.py auswerten.")
    ap.add_argument("files", nargs="*", help="Log-Dateien oder Ordner (Standard: V*.txt)")
    ap.add_argument("--outlier-ms", type=float, default=1000.0,
                    help="Schwelle fuer Ausreisser in ms (Standard: 1000)")
    args = ap.parse_args()

    files = collect_files(args.files)
    if not files:
        sys.exit("Keine Log-Dateien gefunden.")
    logs = [parse_log(p) for p in files]

    # ---------------- Dauer ----------------
    complete = [l for l in logs if l.complete]
    incomplete = [l for l in logs if not l.complete]
    print(f"=== Auswertung von {len(logs)} Logs ===\n")

    print("Dauer der Experimente")
    print(f"  Experimente gesamt:          {len(logs)}")
    print(f"  voll durchgelaufen:          {len(complete)}")
    print(f"  kuerzer / abgebrochen:       {len(incomplete)}")
    for l in incomplete:
        print(f"      {l.name}: {fmt_min(l.duration_s)} von {l.planned_min:g} min geplant "
              f"({l.requests} Anfragen, {l.reason})")
    print(f"  Durchschnitt (alle):         {fmt_min(mean([l.duration_s for l in logs]))}")
    if complete:
        print(f"  Durchschnitt (nur volle):    {fmt_min(mean([l.duration_s for l in complete]))}")

    # ---------------- Verbindung ----------------
    all_lat = [x for l in logs for x in l.latencies]
    total_req = sum(l.requests for l in logs)
    total_fail = sum(l.fails for l in logs)
    outliers = [x for x in all_lat if x > args.outlier_ms]

    print("\nVerbindung (Latenz)")
    print(f"  Anfragen gesamt:             {total_req}  (OK: {len(all_lat)}, Fehler: {total_fail})")
    if all_lat:
        print(f"  Durchschnitt:                {mean(all_lat):.1f} ms")
        print(f"  Minimum / Maximum:           {min(all_lat):.1f} ms / {max(all_lat):.1f} ms")
        print(f"  Ausreisser > {args.outlier_ms:g} ms:      "
              f"{len(outliers)} von {len(all_lat)} ({len(outliers) / len(all_lat) * 100:.2f} %)")

    # ---------------- Calls ----------------
    totals = {}
    for l in logs:
        for k, v in l.calls.items():
            totals[k] = totals.get(k, 0) + v
    total_calls = sum(totals.values())
    total_minutes = sum(l.duration_s for l in logs) / 60

    print("\nCalls (Summe ueber alle Logs)")
    if totals:
        print(f"  {'Befehl':<8}{'Anzahl':>8}{'Anteil':>9}{'pro Min':>10}")
        for k, v in totals.items():
            print(f"  {k:<8}{v:>8}{v / total_calls * 100:>8.1f}%{v / total_minutes:>10.2f}")
        print(f"  {'Summe':<8}{total_calls:>8}{100.0:>8.1f}%{total_calls / total_minutes:>10.2f}")
        print(f"  (Berechnungsbasis: {total_minutes:.1f} min Laufzeit ueber alle Logs)")
    else:
        print("  keine Call-Zaehler in den Logs gefunden")

    # ---------------- Hitze-Verteilung ----------------
    with_heat = [l for l in logs if l.heat]
    without = [l.name for l in logs if not l.heat]
    print(f"\nHitze-Verteilung (k=0 kalt, w=1 warm, h=2 heiss) aus {len(with_heat)} Logs")
    if without:
        print(f"  ohne Raster uebersprungen: {', '.join(without)}")
    if with_heat:
        cell = [[mean([l.heat[r][c] for l in with_heat]) for c in range(3)] for r in range(LEGS)]
        leg_avg = [mean(cell[r]) for r in range(LEGS)]
        joint_avg = [mean([cell[r][c] for r in range(LEGS)]) for c in range(3)]
        overall = mean([cell[r][c] for r in range(LEGS) for c in range(3)])

        print(f"\n  {'':8}" + "".join(f"{j:>7}" for j in JOINTS) + f"{'Bein-O':>9}")
        for r in range(LEGS):
            print(f"  Bein {r:<3}" + "".join(f"{v:>7.2f}" for v in cell[r]) + f"{leg_avg[r]:>9.2f}")
        print(f"  {'Gelenk-O':8}" + "".join(f"{v:>7.2f}" for v in joint_avg) + f"{overall:>9.2f}")
        print(f"\n  Gesamt-Durchschnitt: {overall:.2f}  (0 = kalt ... 2 = heiss)")


if __name__ == "__main__":
    main()
