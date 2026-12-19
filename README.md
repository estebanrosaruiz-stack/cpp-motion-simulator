# C++17 motion simulator

A small deterministic 2D waypoint-following simulator for a mobile robot using a unicycle kinematic model. Intended to demonstrate simple control logic, fixed-step simulation, separation of model and application, and regression testing.

The model uses forward and angular velocity, exact constant-command integration across each timestep, wrapped heading error, clipped turn rate, and distance-dependent speed. The simulation clock is derived from integer step count. The demo follows four points around a rectangle.

## Build and run

Linux/macOS with a C++17 compiler and make:

```bash
make
make test
./build/simulator trajectory.csv
./build/simulator custom.csv examples/route.csv
```

Alternative with CMake, including Windows (choose appropriate generator):

```bash
cmake -S . -B build-cmake
cmake --build build-cmake --config Release
ctest --test-dir build-cmake -C Release --output-on-failure
```

For the optional plot install matplotlib and run:

```bash
python -m pip install matplotlib
python plot.py trajectory.csv --out trajectory.png
```

See `examples/` for the tested demo output and chart.

## Tests

Straight motion and constant-radius arc, angle wrapping, deterministic replay, actuator command bounds, reaching a waypoint within tolerance, correct initial completion and invalid configuration handling.

## Limitations

This is kinematics only: no force model, obstacle avoidance, wheel slip, sensor noise or hard real-time guarantees. The CLI also accepts an optional route CSV with x,y columns. Next steps: inject measurement noise and compare a lookahead controller.

Initial implementation developed with AI assistance; review and reproduce the experiments before relying on its results.

The included demo reached all four waypoints in 11.96 simulated seconds. This is simulation time, not measured execution latency.

![Demo trajectory](examples/trajectory.png)
