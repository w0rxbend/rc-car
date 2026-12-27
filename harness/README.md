# Test harness

Host unit tests and an offline differential simulator for the shared plain C++17 `rc_control` library (`firmware/lib/rc_control`). CAD geometry tests live in [`cad/tests`](../cad/tests).

## Build and run host tests

```sh
cmake -S harness -B harness/build -G Ninja
cmake --build harness/build
ctest --test-dir harness/build --output-on-failure
```

## Offline differential simulator

Inspect wheel speeds, DRV8833 decay modes, front steering angles, and unified saturation scaling across turns before flashing hardware:

```sh
./harness/build/rc_diff_sim --profile 0 --throttle 0.7
./harness/build/rc_diff_sim --profile 3 --throttle 0.7
./harness/build/rc_diff_sim --profile 4 --throttle 0.7
./harness/build/rc_diff_sim --profile 0 --throttle 0.7 --k 1.8
```
