# Run-and-tumble with magnetometer heading hold

This example combines Pogosim’s run-and-tumble behavior with the motion
stack from [go_straight_simple](../go_straight_simple/README.md). Each robot
loads a magnetometer model from PFFS and its calibrated motor settings from
persistent memory. After warming the heading filter, it starts with a forward
run. Subsequent runs can go forward or backward. The PID holds the body
heading at half calibrated power in either direction. A tumble powers one
wheel at a steady setting, with the wheel chosen at random. After each turn,
the robot stops for five fresh magnetometer samples (about 250 ms at 20 Hz)
and holds the resulting heading on its next run. Longer run durations give
the robot time to travel between turns.

The wall planner can interrupt the run, turn, or settling pause. An escape
turn replaces an interrupted tumble and the robot continues forward after
the escape. Phase timing pauses while the planner is in control or the
heading is unavailable. The planner uses forward-facing threats. A recent
rear IR wall message switches a backward run to forward for the rest of that
run. Wall messages have limited coverage, so this provides no distance
measurement or clearance guarantee.

## Build and run

From the repository root, use the matching calibration scenario to generate
`magnetometer.pgflash` if you do not already have it. Keep the robot count,
categories, and seed aligned so Pogosim can restore each robot’s calibration.
Exit the calibration run after the robots finish to save the flash image.

```sh
make -C examples/magnetometer_calibration sim
./examples/magnetometer_calibration/magnetometer_calibration -c conf/magnetometer_calibration.yaml
make -C examples/run_and_tumble sim
./examples/run_and_tumble/run_and_tumble -c conf/run_and_tumble.yaml
```

For a physical robot, first run the [calibration example](../magnetometer_calibration/README.md)
on that robot. Build `build/bin/firmware.bin` in the example directory using
`make -C examples/run_and_tumble bin`. See [hardware setup and upload](../../docs/getting_started.md#hardware).

## Motion settings

| YAML parameter | Default |
| --- | --- |
| `run_duration_min` / `run_duration_max` | 1,500–3,500 ms |
| `tumble_duration_min` / `tumble_duration_max` | 350–850 ms |
| `tumble_power_ratio` | 0.65 of the active wheel’s calibrated power |
| `enable_backward_dir` | `true` |
| `backward_dir_percent` | `50` |

Set `backward_dir_percent: 20` in [the scenario](../../conf/run_and_tumble.yaml)
to choose backward on about one in five runs after a tumble. The parameter
accepts integers from 0 to 100. A rear wall can still switch a run forward,
and the first run after startup, recovery, or a wall escape always starts
forward. Set `enable_backward_dir: false` to disable backward runs entirely.
For firmware, build with `POGOBIN_CPPFLAGS=-DRUN_AND_TUMBLE_BACKWARD_DIR_PERCENT=20`
or use `-DRUN_AND_TUMBLE_ENABLE_BACKWARD_DIR=0` to disable them. Rebuild from
clean when changing compiler flags. The [controller source](main.c) defines
the firmware duration ranges. Draws within a range are inclusive and phase
changes take place on the 20 Hz control ticks.

The LED is green for forward runs, cyan for backward runs, red for tumbles,
and blue during wall avoidance. Amber indicates heading acquisition, settling
after a tumble, or runtime recovery. Violet signals startup failure, including
missing calibration or a heading window that fails to fill within three
seconds. A runtime motion fault resets the coordinator and retries after a
pause of at least 500 ms once fresh headings are available.
