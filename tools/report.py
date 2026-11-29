#!/usr/bin/env python3
"""Reads AEB scenario CSV logs and writes plots plus an HTML report."""
import csv
import html
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # draw to files, no window needed
import matplotlib.pyplot as plt

COLUMNS = ["t", "ego_speed", "lead_speed", "gap", "ttc", "state", "brake_decel"]
MIN_GAP_REQUIRED_M = 1.0


def load(path):
    data = {c: [] for c in COLUMNS}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            for c in COLUMNS:
                data[c].append(float(row[c]))
    return data


def analyze(d):
    min_gap = min(d["gap"])
    collided = min_gap <= 0.0
    impact = d["ego_speed"][-1] - d["lead_speed"][-1] if collided else 0.0
    first_brake = next((t for t, s in zip(d["t"], d["state"]) if s >= 2), None)
    return {
        "collided": collided,
        "failed": collided or min_gap < MIN_GAP_REQUIRED_M,
        "min_gap": max(min_gap, 0.0),
        "impact_kph": impact * 3.6,
        "first_brake_s": first_brake,
        "max_decel": max(d["brake_decel"]),
    }


def plot(name, d, out_path):
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    axes[0].plot(d["t"], [v * 3.6 for v in d["ego_speed"]], label="Ego")
    axes[0].plot(d["t"], [v * 3.6 for v in d["lead_speed"]], label="Lead")
    axes[0].set_ylabel("Speed (km/h)")
    axes[0].legend()
    axes[1].plot(d["t"], d["gap"], color="tab:red")
    axes[1].axhline(0, color="black", linewidth=0.8)
    axes[1].set_ylabel("Gap (m)")
    ttc = [x if math.isfinite(x) else float("nan") for x in d["ttc"]]
    axes[2].plot(d["t"], ttc, color="tab:green")
    axes[2].set_ylim(0, 6)
    axes[2].set_ylabel("TTC (s)")
    axes[2].set_xlabel("Time (s)")
    fig.suptitle(name)
    fig.tight_layout()
    fig.savefig(out_path, dpi=100)
    plt.close(fig)


CSS = (
    "body{font-family:sans-serif;max-width:900px;margin:2em auto}"
    "table{border-collapse:collapse}td,th{border:1px solid #ccc;padding:6px 10px}"
    ".pass{color:#0a7d2c;font-weight:bold}.fail{color:#c0392b;font-weight:bold}"
    "img{max-width:100%}"
)


def main():
    logs = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("logs")
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("report")
    out.mkdir(parents=True, exist_ok=True)

    rows, images = [], []
    for csv_path in sorted(logs.glob("*.csv")):
        name = csv_path.stem
        d = load(csv_path)
        r = analyze(d)
        plot(name, d, out / f"{name}.png")
        verdict = "FAIL" if r["failed"] else "PASS"
        fb = "-" if r["first_brake_s"] is None else f"{r['first_brake_s']:.2f}"
        print(f"{name:20} {verdict}  min_gap={r['min_gap']:.2f} m  "
              f"impact={r['impact_kph']:.1f} km/h  first_brake={fb} s")
        css_class = "fail" if r["failed"] else "pass"
        rows.append(
            f"<tr><td>{html.escape(name)}</td>"
            f"<td class='{css_class}'>{verdict}</td>"
            f"<td>{r['min_gap']:.2f}</td><td>{r['impact_kph']:.1f}</td>"
            f"<td>{fb}</td><td>{r['max_decel']:.1f}</td></tr>"
        )
        images.append(f"<h2>{html.escape(name)}</h2><img src='{name}.png'>")

    page = (
        f"<html><head><meta charset='utf-8'><title>AEB-Lab report</title>"
        f"<style>{CSS}</style></head><body><h1>AEB-Lab scenario report</h1>"
        "<table><tr><th>Scenario</th><th>Result</th><th>Min gap (m)</th>"
        "<th>Impact (km/h)</th><th>First brake (s)</th><th>Max decel (m/s2)</th></tr>"
        + "".join(rows) + "</table>" + "".join(images) + "</body></html>"
    )
    (out / "index.html").write_text(page, encoding="utf-8")
    print(f"Wrote {out / 'index.html'}")


if __name__ == "__main__":
    main()
