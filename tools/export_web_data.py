"""Writes the drone page's data, its registry entry and README.md from the saved studies.

    python3 tools/export_web_data.py <site page folder> <site projects.json>

Run from the repository root after the studies and tests. It stops if a study no longer supports a
sentence in the templates.
"""

import json
import re
import sys
from pathlib import Path
from types import SimpleNamespace

from page_export import require, rounded, write

HUNT = {
    "patches": {"columns": 8, "rows": 5, "pitch": 0.3},
    "thickness": 10,
    "thinnest": 4.2,
    "readings": 10,
    "pace": 1.5,
}
REACH = {"span": 15, "windNeeds": 3}


def study(name):
    return json.loads(Path(f"results/{name}.json").read_text())


def pick(rows, **wanted):
    return next(row for row in rows if all((row[key] == value for key, value in wanted.items())))


def defaults():
    text = (
        Path("engine/include/drone/parameters.hpp")
        .read_text()
        .split("static Parameters quadrotor")[0]
    )
    return {
        name: float(value)
        for name, value in re.findall(r"(\w+) = (?:radians\()?(-?\d[\d.e-]*)", text)
    }


def reading(wind, speed, tilted):
    return pick(wind, wind=speed, tilted=tilted)["readings"]


def share(row):
    return 100 * row["readings"] / row["flights"]


def line(x, x_label, y_label, series, **more):
    return {
        "type": "line",
        "x": rounded(x, 3),
        "xLabel": x_label,
        "yLabel": y_label,
        "digits": 0,
        "xDigits": 0,
        "markers": True,
        "series": [{"name": name, "y": rounded(y, 2)} for name, y in series],
        **more,
    }


def limit(value):
    return f"{value:.1f} N" if value >= 0 else "–"


def load_results():
    wind, cant, lean, slide, pipe, loop, suction, approach, parts, tuning = (
        study(name)
        for name in (
            "wind",
            "cant",
            "lean",
            "slide",
            "pipe",
            "loop",
            "suction",
            "approach",
            "parts",
            "tuning",
        )
    )
    flight = study("flight")
    spread, calculations = study("spread"), study("calculations")
    flights = wind[0]["flights"]
    speeds = sorted({row["wind"] for row in wind})
    without = {row["without"]: row for row in parts}
    latencies = sorted({row["latency"] for row in loop})
    first_touch = next((t for t, phase in zip(flight["time"], flight["phase"]) if phase == 2))
    shown = [i for i, t in enumerate(flight["time"]) if t >= first_touch - 2]
    return SimpleNamespace(
        wind=wind,
        cant=cant,
        lean=lean,
        slide=slide,
        loop=loop,
        suction=suction,
        approach=approach,
        tuning=tuning,
        flight=flight,
        spread=spread,
        calculations=calculations,
        flights=flights,
        speeds=speeds,
        without=without,
        latencies=latencies,
        first_touch=first_touch,
        shown=shown,
    )


def flight_chart(results):
    return {
        **line(
            [results.flight["time"][i] - results.first_touch for i in results.shown],
            "Seconds since the first touch",
            "Force on the wall, N",
            [("Force", [results.flight["force"][i] for i in results.shown])],
            digits=1,
            xTicks=[0, 5, 10, 15, 20],
            yRange=[0, 10],
            yTicks=[0, 2.5, 5, 7.5, 10],
        ),
        "markers": False,
    }


def lean_table(results):
    return {
        "type": "table",
        "columns": ["Wall", "Can push", "Can pull", "Readings, still air", "Readings, 6 m/s"],
        "rows": [
            [
                f"{('Leans over it' if a > 0 else 'Leans away')} {abs(a)}°" if a else "Upright",
                limit(pick(results.lean, lean=a, wind=0)["push"]),
                limit(pick(results.lean, lean=a, wind=0)["pull"]),
                f"{share(pick(results.lean, lean=a, wind=0)):.0f}%",
                f"{share(pick(results.lean, lean=a, wind=6)):.0f}%",
            ]
            for a in (20, 15, 10, 5, 0, -5, -10, -15, -20)
        ],
    }


def spread_chart(results, percent):
    sizes = sorted({row["size"] for row in results.spread})
    return line(
        sizes,
        "Size of the errors, 1 is what I expect",
        "Flights with a good reading, %",
        [
            (label, [share(pick(results.spread, size=size, wind=wind)) for size in sizes])
            for label, wind in (("Still air", 0), ("8 m/s of wind", 8))
        ],
        xTicks=sizes,
        **percent,
    )


def strength_table(results):
    names = {
        "arm": "Arms",
        "probe_tube": "Tube of the probe",
        "plates": "Carbon plates",
        "printed_blocks": "Printed blocks",
        "motor_mount": "Motor mounts",
        "housing": "Housing of the probe",
        "leg": "Legs, in a hard landing",
        "load_cell": "Force sensor, nose pushed in fully",
        "motor_driver": "Motor drivers",
        "battery": "Battery",
        "propeller": "Propellers",
    }
    units = {"N/mm2": "N/mm²", "rpm": "turns/min"}
    rows = []
    for key, name in names.items():
        limits = results.calculations["limits"][key]
        unit = units.get(limits["unit"], limits["unit"])
        digits = 0 if limits["value"] >= 10 else 1
        rows.append(
            [name, f"{limits['value']:,.{digits}f} {unit}", f"{limits['limit']:,.0f} {unit}"]
        )
    return {"type": "table", "columns": ["Part", "Has to take", "Can take"], "rows": rows}


def power_table(results):
    found = results.calculations
    return {
        "type": "table",
        "columns": ["Hovering", "Value"],
        "rows": [
            ["Weight of the CAD model", f"{found['mass']:.2f} kg"],
            ["Weight with wires and radio", f"{found['flight_mass']:.2f} kg"],
            ["Thrust of each rotor", f"{found['hover_thrust']:.1f} N"],
            ["Most thrust of each rotor", f"{found['full_thrust']:.1f} N"],
            ["Power", f"{found['hover_watts']:.0f} W"],
            ["Current", f"{found['hover_amps']:.0f} A"],
            ["Time in the air", f"{found['flight_minutes']:.0f} minutes"],
        ],
    }


def shaking_chart(results):
    curve = results.calculations["curve"]
    shown = [i for i, rpm in enumerate(curve["rpm"]) if rpm >= 4000]
    return {
        **line(
            [curve["rpm"][i] for i in shown],
            "Turns of the propellers per minute",
            "Shaking of the computer, m/s²",
            [("Shaking", [curve["now"][i] for i in shown])],
            xTicks=[4000, 6000, 8000, 10000],
            yRange=[0, 30],
            yTicks=[0, 10, 20, 30],
        ),
        "markers": False,
    }


def approach_chart(results, approaches):
    approaches = [speed for speed in approaches if speed <= 0.3]
    return line(
        approaches,
        "Approach speed, m/s",
        "Hardest push at first touch, N",
        [
            (
                "With this spring",
                [pick(results.approach, speed=s, stiffness=3000)["peak"] for s in approaches],
            ),
            (
                "With a stiff spring",
                [pick(results.approach, speed=s, stiffness=20000)["peak"] for s in approaches],
            ),
        ],
        xDigits=2,
        xTicks=[0.05, 0.1, 0.2, 0.3],
        yRange=[0, 80],
        yTicks=[0, 20, 40, 60, 80],
    )


def check_claims(results):
    def good(name, **wanted):
        return share(pick(getattr(results, name), **wanted))

    calculations = results.calculations
    margins = {name: row["limit"] / row["value"] for name, row in calculations["limits"].items()}
    claims = {
        "the tilted drone is ahead at every wind speed": all(
            reading(results.wind, s, True) > reading(results.wind, s, False)
            for s in results.speeds
        ),
        "fewer than half of the flights work at 12 m/s": good("wind", wind=12, tilted=True) < 50,
        "tilt helps up to 32 degrees and barely after it": good("cant", cant=24) < 70
        and all(good("cant", cant=c) >= 93 for c in (32, 36, 40, 44, 48)),
        "walls may lean from -15 to 10 degrees": min(
            good("lean", lean=a, wind=w) for a in (-15, -10, -5, 0, 5, 10) for w in (0, 6)
        )
        > 93
        and max(good("lean", lean=15, wind=w) for w in (0, 6)) < 40
        and pick(results.lean, lean=20, wind=0)["push"] < 0,
        "late force signals work from 50 Hz up": min(
            good("loop", rate=r, latency=l) for r in (50, 100, 500) for l in results.latencies
        )
        >= 95
        and good("loop", rate=20, latency=10) < 10,
        "the wind estimate, the slide sensor and the second try matter, in this order": (
            results.without["disturbance"]["readings"]
            < results.without["slide sensor"]["readings"]
            < results.without["second try"]["readings"]
            < results.without["motors"]["readings"] - 5
        )
        and results.without["disturbance"]["readings"] > 100,
        "wrong parts do not matter": min(share(row) for row in results.spread) >= 97,
        "the touch is soft in light wind": max(
            pick(results.wind, wind=s, tilted=True)["worst_peak"] for s in (0, 2, 4, 6)
        )
        < 7.1,
        "the nose reaches its stop above 0.3 m/s": pick(
            results.approach, speed=0.4, stiffness=3000
        )["peak"]
        > pick(results.approach, speed=0.4, stiffness=20000)["peak"],
        "every part holds": min(margins.values()) > 1,
        "the printed blocks are the weakest part of the frame": margins["printed_blocks"]
        == min(margins[k] for k in ("arm", "probe_tube", "plates", "printed_blocks", "leg")),
        "hits in 10 m/s of wind can break it": pick(results.wind, wind=10, tilted=True)[
            "worst_peak"
        ]
        > calculations["breaking_hit"]
        > pick(results.wind, wind=8, tilted=True)["worst_peak"],
        "the shown flight has a reading": results.flight["reading"],
    }
    for claim, holds in claims.items():
        require(holds, f"no longer true: {claim}")


def numbers_for_text(results):
    parameters = defaults()
    chosen = pick(results.cant, cant=parameters["cant"])
    found = results.calculations
    return {
        "hit": f"{found['hit']:.0f}",
        "hardest": f"{found['hardest_push_8']:.0f}",
        "breaking": f"{round(found['breaking_hit'], -1):.0f}",
        "hoverRpm": f"{round(found['hover_rpm'], -2):,.0f}",
        "hertzOld": f"{found['hertz']['old'][0]:.0f}",
        "hertzNow": f"{found['hertz']['now'][0]:.0f}",
        "thickTimes": f"{found['shaking']['thick']['motor0'][0] / found['shaking']['now']['motor0'][0]:.0f}",
        "touchSpeed": f"{100 * parameters['touch_speed']:.1f}",
        "flights": str(results.flights),
        "sixTilted": str(reading(results.wind, 6, True)),
        "sixQuad": str(reading(results.wind, 6, False)),
        "tenTilted": str(reading(results.wind, 10, True)),
        "tenQuad": str(reading(results.wind, 10, False)),
        "eightTilted": str(reading(results.wind, 8, True)),
        "eightQuad": str(reading(results.wind, 8, False)),
        "slideError": f"{pick(results.slide, wind=4, pace=0.1)['slide_error']:.2f}",
        "slideForce": f"{parameters['slide_force']:g}",
        "force": f"{parameters['force']:g}",
        "hold": f"{parameters['hold']:g}",
        "latencyHeld": f"{results.latencies[-1]:g}",
        "latency": f"{1000 * parameters['force_latency']:g}",
        "cant": f"{parameters['cant']:g}",
        "push": f"{chosen['push']:.1f}",
        "power": f"{100 * (chosen['hover_power'] - 1):.0f}",
        "pushTwenty": f"{pick(results.cant, cant=20)['push']:.1f}",
        "flightGust": f"{max(results.flight['wind_speed']):.0f} m/s",
        "peakSoft": f"{pick(results.approach, speed=0.1, stiffness=3000)['peak']:.0f}",
        "peakStiff": f"{pick(results.approach, speed=0.1, stiffness=20000)['peak']:.0f}",
        "tuningTried": f"{results.tuning[0]['tried']:,}",
        "huntReadings": str(HUNT["readings"]),
        "huntPace": str(HUNT["pace"]),
    }


def main(site_folder, registry_path):
    results = load_results()
    check_claims(results)
    numbers = numbers_for_text(results)
    percent = {"yRange": [0, 100], "yTicks": [0, 25, 50, 75, 100]}
    approaches = sorted({row["speed"] for row in results.approach})
    names = {
        "nothing": "Nothing",
        "motors": "Quicker motors",
        "integral": "Slow correction of the force",
        "slide sensor": "Sensor on the spring",
        "second try": "Second and third try",
        "disturbance": "Estimating the wind",
    }
    charts = {
        "wind": line(
            results.speeds,
            "Mean wind, m/s",
            "Flights with a good reading, %",
            [
                (
                    "Tilted rotors",
                    [
                        reading(results.wind, s, True) * 100 / results.flights
                        for s in results.speeds
                    ],
                ),
                (
                    "Normal drone",
                    [
                        reading(results.wind, s, False) * 100 / results.flights
                        for s in results.speeds
                    ],
                ),
            ],
            xTicks=results.speeds,
            **percent,
        ),
        "flight": flight_chart(results),
        "cant": line(
            [row["cant"] for row in results.cant],
            "Rotor tilt, degrees",
            "Flights with a good reading, %",
            [("Good readings", [share(row) for row in results.cant])],
            xTicks=[row["cant"] for row in results.cant],
            **percent,
        ),
        "lean": lean_table(results),
        "loop": line(
            results.latencies,
            "Delay of the force signal, ms",
            "Flights with a good reading, %",
            [
                (
                    f"Corrects at {rate} Hz",
                    [share(pick(results.loop, rate=rate, latency=l)) for l in results.latencies],
                )
                for rate in (500, 50, 20)
            ],
            xTicks=[0, 20, 40, 60, 80],
            **percent,
        ),
        "parts": {
            "type": "table",
            "columns": ["Switched off", "Good readings", "Crashes"],
            "rows": [
                [
                    label,
                    f"{results.without[key]['readings']} of {results.without[key]['flights']}",
                    str(results.without[key]["crashes"]),
                ]
                for key, label in names.items()
            ],
        },
        "spread": spread_chart(results, percent),
        "strength": strength_table(results),
        "power": power_table(results),
        "shaking": shaking_chart(results),
        "approach": approach_chart(results, approaches),
    }
    check = {
        "wind": 6,
        "flights": 40,
        "share": round(share(pick(results.wind, wind=6, tilted=True)), 1),
    }
    write(
        "contact-inspection-drone",
        site_folder,
        registry_path,
        numbers,
        charts,
        {"hunt": HUNT, "reach": REACH, "check": check},
    )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
