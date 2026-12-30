# Contact Inspection Drone

A simulated drone with six tilted rotors that presses an ultrasonic probe against a steel wall in gusting wind and holds the force steady long enough for a thickness reading.

The project is built in three parts:

1. **Free flight**: rotor limits and allocation, state estimation from delayed and noisy sensors, and hovering while pitched.
2. **Contact**: force control on the wall, holding it through gusts, and dragging the probe along.
3. **Harder walls and a fair comparison**: leaning walls and pipes, the pull of the rotor wash, late force signals, parts that are off, and a quadrotor tuned with the same effort.

Project page, with the simulation running live: {siteUrl}

## Results

- {sixTilted} of {flights} flights give a good reading in 6 m/s of wind, against {sixQuad} for the quadrotor. At 8 m/s it is {eightTilted} against {eightQuad}, and at 10 m/s {tenTilted} against {tenQuad}.
- While the probe is dragged one meter along the wall at {slideForce} N, the force error is {slideError} N rms.
- The controller still works with a force signal that is {latencyHeld} ms late.
- The rotors can push {push} N while hovering level, for {power}% more hover power than upright ones.

A reading counts if the true force on the wall stayed within 10% of {force} N for {hold} s and the probe is within 5 cm of its spot.

## Where the Numbers Come From

Mass, inertia, center of mass, probe, spring and wind areas come from the CAD model of the drone. The thrust and power of the motors come from the maker's test table of the SunnySky X2216 with a 9 x 4.5 inch propeller on 4 cells. `results/calculations.json` holds the strength, vibration, power and flight time of the drone. Its code is in the ZIP file on the project page.

## Running It

Needs CMake, a C++17 compiler and Eigen 3.

```
cmake -S engine -B build
cmake --build build
./build/drone_tests
./build/fly --wind 6 --slide 1           # one flight
./build/fly --wind 8 --seeds 100 --quad  # the quadrotor
./build/study                            # every study, about half an hour, or name one
```

Then `python3 tools/export_web_data.py <site page folder> <site projects.json>` writes the page's data and this README from `results/`.

## Layout

- `engine/include/drone/parameters.hpp`: every tunable value
- `engine/src/airframe.cpp`: rotor map, allocation within limits, and what the rotors can push
- `engine/src/world.cpp`: wall, wind and probe contact
- `engine/src/estimator.cpp`: error-state Kalman filter with delayed position fixes
- `engine/src/controller.cpp`: flight and force control, and the steps of an inspection
- `engine/src/simulation.cpp`: physics, sensors, and the judge that decides whether a reading was good
- `engine/apps`: `fly` runs single flights, `study` the published studies, `live_web` is the page's interface
- `tests`: {testCount} automated tests
- `tools`: the WebAssembly build and the page's data export
