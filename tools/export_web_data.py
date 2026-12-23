"""Writes the drone page's data, its registry entry and README.md from the saved studies.

    python3 tools/export_web_data.py <site page folder> <site projects.json>

Run from the repository root after the studies and tests. It stops if a study no longer supports a
sentence in the templates.
"""
import json
import math
import re
import sys
from pathlib import Path

from page_export import require, rounded, write

HUNT = {"patches": {"columns": 8, "rows": 5, "pitch": 0.3}, "thickness": 10, "thinnest": 4.2, "readings": 10, "pace": 1.5}
REACH = {"span": 15, "windNeeds": 3}


def study(name):
    return json.loads(Path(f"results/{name}.json").read_text())


def pick(rows, **wanted):
    return next(row for row in rows if all(row[key] == value for key, value in wanted.items()))


def defaults():
    text = Path("engine/include/drone/parameters.hpp").read_text().split("static Parameters quadrotor")[0]
    return {name: float(value) for name, value in re.findall(r"(\w+) = (?:radians\()?(-?\d[\d.e-]*)", text)}


def main(site_folder, registry_path):
    p = defaults()
    wind, cant, lean, slide, pipe, loop, suction, approach, parts, tuning = (study(name) for name in ("wind", "cant", "lean", "slide", "pipe", "loop", "suction", "approach", "parts", "tuning"))
    flight = study("flight")
    flights = wind[0]["flights"]
    chosen = pick(cant, cant=p["cant"])
    speeds = sorted({row["wind"] for row in wind})
    reading = lambda speed, tilted: pick(wind, wind=speed, tilted=tilted)["readings"]
    share = lambda row: 100 * row["readings"] / row["flights"]
    without = {row["without"]: row for row in parts}
    latencies = sorted({row["latency"] for row in loop})
    first_touch = next(t for t, phase in zip(flight["time"], flight["phase"]) if phase == 2)
    shown = [i for i, t in enumerate(flight["time"]) if t >= first_touch - 2]

    require(all(reading(s, True) >= reading(s, False) for s in speeds), "the quadrotor is ahead at some wind speed")
    require(reading(12, True) < 0.1 * flights and reading(12, False) < 0.1 * flights, "a drone still works at 12 m/s")
    require(without["wind and sensor bias"]["readings"] == without["wind and sensor bias"]["flights"], "misses in still air no longer come from the sensor")
    require(all(share(pick(cant, cant=c)) >= 84 for c in (24, 28, 32, 36, 40)) and share(pick(cant, cant=45)) < 75 and share(pick(cant, cant=12)) < 5, "the rotor tilt text no longer holds")
    require(share(pick(lean, lean=10, wind=0)) < 10 and share(pick(lean, lean=-10, wind=0)) < 10 and min(share(pick(lean, lean=a, wind=w)) for a in (-5, 0, 5) for w in (0, 6)) > 85, "the leaning wall text no longer holds")
    require(share(pick(loop, rate=250, latency=80)) > 95 and share(pick(loop, rate=20, latency=30)) < 40, "the late signal text no longer holds")
    require(without["disturbance"]["readings"] == 0 and without["motors"]["readings"] > 0.93 * without["nothing"]["readings"], "the switched-off parts text no longer holds")
    require(share(pick(suction, suction=0.2)) > 95 and pick(suction, suction=0.4)["slid"] == 0, "the suction text no longer holds")
    require(pick(approach, speed=0.15, stiffness=3000)["slid"] < 20 and pick(approach, speed=0.1, stiffness=3000)["slid"] > 55, "the bounce text no longer holds")
    require(flight["reading"], "the shown flight has no reading")

    numbers = {
        "flights": str(flights), "sixTilted": str(reading(6, True)), "sixQuad": str(reading(6, False)), "eightTilted": str(reading(8, True)), "eightQuad": str(reading(8, False)), "calmMisses": str(flights - reading(0, True)),
        "slideError": f"{pick(slide, wind=4, pace=0.1)['slide_error']:.2f}", "slideForce": f"{p['slide_force']:g}", "force": f"{p['force']:g}", "hold": f"{p['hold']:g}",
        "latencyHeld": f"{latencies[-1]:g}", "latency": f"{1000 * p['force_latency']:g}", "cant": f"{p['cant']:g}", "push": f"{chosen['push']:.1f}", "power": f"{100 * (chosen['power'] - 1):.0f}", "spare": f"{chosen['push'] - p['force']:.1f}",
        "pushLow": f"{pick(cant, cant=12)['push']:.1f}", "pushTwenty": f"{pick(cant, cant=20)['push']:.1f}", "powerMid": f"{100 * (pick(cant, cant=24)['power'] - 1):.0f}", "powerHigh": f"{100 * (pick(cant, cant=40)['power'] - 1):.0f}",
        "leanPush": f"{pick(lean, lean=10, wind=0)['push']:.1f}", "leanPull": f"{pick(lean, lean=-10, wind=0)['pull']:.1f}",
        "flightGust": f"{max(flight['wind_speed']):.0f} m/s", "flightSlide": f"{flight['slide_error']:.2f}", "suction": f"{100 * p['wall_suction']:g}", "approach": f"{p['approach_speed']:g}",
        "peakSoft": f"{pick(approach, speed=0.1, stiffness=3000)['peak']:.0f}", "peakStiff": f"{pick(approach, speed=0.1, stiffness=20000)['peak']:.0f}", "stiffness": f"{p['probe_stiffness']:,.0f}",
        "controlRate": f"{p['control_rate']:g}", "positionLatency": f"{1000 * p['position_latency']:g}", "tuningTried": f"{tuning[0]['tried']:,}", "huntReadings": str(HUNT["readings"]), "huntPace": str(HUNT["pace"]),
    }

    line = lambda x, x_label, y_label, series, **more: {"type": "line", "x": rounded(x, 3), "xLabel": x_label, "yLabel": y_label, "digits": 0, "xDigits": 0, "markers": True, "series": [{"name": name, "y": rounded(y, 2)} for name, y in series], **more}
    percent = {"yRange": [0, 100], "yTicks": [0, 25, 50, 75, 100]}
    limit = lambda value: f"{value:.1f} N" if value >= 0 else "–"
    approaches = sorted({row["speed"] for row in approach})
    names = {"nothing": "Nothing, the full controller", "motors": "Faster motor response", "integral": "Integral of the force error", "disturbance": "Estimate of outside forces"}
    charts = {
        "wind": line(speeds, "Mean wind, m/s", "Flights with a good reading, %", [("Tilted rotors", [reading(s, True) * 100 / flights for s in speeds]), ("Quadrotor", [reading(s, False) * 100 / flights for s in speeds])], xTicks=speeds, **percent),
        "flight": {**line([flight["time"][i] - first_touch for i in shown], "Seconds since the first touch", "Force on the wall, N", [("Force", [flight["force"][i] for i in shown])], digits=1, xTicks=[0, 5, 10, 15, 20], yRange=[0, 10], yTicks=[0, 2.5, 5, 7.5, 10]), "markers": False},
        "cant": line([row["cant"] for row in cant], "Rotor tilt, degrees", "Flights with a good reading, %", [("Readings", [share(row) for row in cant])], xTicks=[row["cant"] for row in cant], **percent),
        "lean": {"type": "table", "columns": ["Wall", "Can push", "Can pull", "Readings, still air", "Readings, 6 m/s"],
                 "rows": [[f"{'Leans over it' if a > 0 else 'Leans away'} {abs(a)}°" if a else "Upright", limit(pick(lean, lean=a, wind=0)["push"]), limit(pick(lean, lean=a, wind=0)["pull"]),
                           f"{share(pick(lean, lean=a, wind=0)):.0f}%", f"{share(pick(lean, lean=a, wind=6)):.0f}%"] for a in (20, 15, 10, 5, 0, -5, -10, -15)]},
        "loop": line(latencies, "Delay of the force signal, ms", "Flights with a good reading, %", [(f"Loop at {rate} Hz", [share(pick(loop, rate=rate, latency=l)) for l in latencies]) for rate in (250, 50, 20)], xTicks=[0, 20, 40, 60, 80], **percent),
        "parts": {"type": "table", "columns": ["Switched off", "Good readings", "Crashes"], "rows": [[label, f"{without[key]['readings']} of {without[key]['flights']}", str(without[key]["crashes"])] for key, label in names.items()]},
        "suction": line([100 * row["suction"] for row in suction], "Pull at the wall, % of thrust", "Flights, %", [("Good reading", [share(row) for row in suction]), ("Reading at the first try and back away", [100 * row["slid"] / row["flights"] for row in suction])], xTicks=[0, 10, 20, 30, 40], **percent),
        "approach": line(approaches, "Approach speed, m/s", "Peak force at the first touch, N", [("With the spring", [pick(approach, speed=s, stiffness=3000)["peak"] for s in approaches]), ("Stiff probe", [pick(approach, speed=s, stiffness=20000)["peak"] for s in approaches])],
                         xDigits=2, xTicks=[0.05, 0.1, 0.2, 0.3, 0.4, 0.5], yRange=[0, 120], yTicks=[0, 30, 60, 90, 120]),
        "slide": {"type": "table", "columns": ["Wind", "0.05 m/s", "0.1 m/s", "0.2 m/s"], "rows": [[f"{w} m/s" if w else "Still air"] + [f"{pick(slide, wind=w, pace=v)['slide_error']:.2f} N" for v in (0.05, 0.1, 0.2)] for w in (0, 4, 8)]},
        "pipe": {"type": "table", "columns": ["Pipe radius", "Readings, 6 m/s", "Force error while sliding", "Largest angle error"],
                 "rows": [[f"{r:g} m", f"{share(pick(pipe, radius=r, wind=6)):.0f}%", f"{pick(pipe, radius=r, wind=6)['slide_error']:.2f} N", f"{pick(pipe, radius=r, wind=6)['tilt']:.1f}°"] for r in (0.4, 0.6, 1, 2)]},
    }
    check = {"wind": 6, "flights": 40, "share": round(share(pick(wind, wind=6, tilted=True)), 1)}
    write("contact-inspection-drone", site_folder, registry_path, numbers, charts, {"hunt": HUNT, "reach": REACH, "check": check})


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
