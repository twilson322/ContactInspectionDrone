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
            for a in (20, 15, 10, 5, 0, -5, -10, -15)
        ],
    }


def suction_chart(results, percent):
    return line(
        [100 * row["suction"] for row in results.suction],
        "Pull at the wall, % of thrust",
        "Flights, %",
        [
            ("Good reading", [share(row) for row in results.suction]),
            (
                "Reading at the first try and back away",
                [100 * row["slid"] / row["flights"] for row in results.suction],
            ),
        ],
        xTicks=[0, 10, 20, 30, 40],
        **percent,
    )


def approach_chart(results, approaches):
    return line(
        approaches,
        "Approach speed, m/s",
        "Hardest push at first touch, N",
        [
            (
                "With the spring",
                [pick(results.approach, speed=s, stiffness=3000)["peak"] for s in approaches],
            ),
            (
                "Without the spring",
                [pick(results.approach, speed=s, stiffness=20000)["peak"] for s in approaches],
            ),
        ],
        xDigits=2,
        xTicks=[0.05, 0.1, 0.2, 0.3, 0.4, 0.5],
        yRange=[0, 120],
        yTicks=[0, 30, 60, 90, 120],
    )


def check_claims(results):
    require(
        all(
            reading(results.wind, s, True) >= reading(results.wind, s, False)
            for s in results.speeds
        ),
        "the quadrotor is ahead at some wind speed",
    )
    require(
        reading(results.wind, 12, True) < 0.1 * results.flights
        and reading(results.wind, 12, False) < 0.1 * results.flights,
        "a drone still works at 12 m/s",
    )
    require(
        results.without["wind and sensor bias"]["readings"]
        == results.without["wind and sensor bias"]["flights"],
        "misses in still air no longer come from the sensor",
    )
    require(
        all(share(pick(results.cant, cant=c)) >= 84 for c in (24, 28, 32, 36, 40))
        and share(pick(results.cant, cant=45)) < 75
        and (share(pick(results.cant, cant=12)) < 5),
        "the rotor tilt text no longer holds",
    )
    require(
        share(pick(results.lean, lean=10, wind=0)) < 10
        and share(pick(results.lean, lean=-10, wind=0)) < 10
        and (
            min(share(pick(results.lean, lean=a, wind=w)) for a in (-5, 0, 5) for w in (0, 6)) > 85
        ),
        "the leaning wall text no longer holds",
    )
    require(
        share(pick(results.loop, rate=250, latency=80)) > 95
        and share(pick(results.loop, rate=20, latency=30)) < 40,
        "the late signal text no longer holds",
    )
    require(
        results.without["disturbance"]["readings"] == 0
        and results.without["motors"]["readings"] > 0.93 * results.without["nothing"]["readings"],
        "the switched-off parts text no longer holds",
    )
    require(
        share(pick(results.suction, suction=0.2)) > 95
        and pick(results.suction, suction=0.4)["slid"] == 0,
        "the suction text no longer holds",
    )
    require(
        pick(results.approach, speed=0.15, stiffness=3000)["slid"] < 20
        and pick(results.approach, speed=0.1, stiffness=3000)["slid"] > 55,
        "the bounce text no longer holds",
    )
    require(results.flight["reading"], "the shown flight has no reading")


def numbers_for_text(results):
    parameters = defaults()
    chosen = pick(results.cant, cant=parameters["cant"])
    return {
        "flights": str(results.flights),
        "sixTilted": str(reading(results.wind, 6, True)),
        "sixQuad": str(reading(results.wind, 6, False)),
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
        "power": f"{100 * (chosen['power'] - 1):.0f}",
        "pushTwenty": f"{pick(results.cant, cant=20)['push']:.1f}",
        "flightGust": f"{max(results.flight['wind_speed']):.0f} m/s",
        "suction": f"{100 * parameters['wall_suction']:g}",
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
                for rate in (250, 50, 20)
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
        "suction": suction_chart(results, percent),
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
