# Repeated Pogobot autotest

Each robot runs three rounds at startup. A round samples the sensors and tests
IR loopback before exercising the LEDs and motors. The tests follow the
Pogobios autotest in `Software/pogobios/cmds/cmd_pogobot.c`. Place physical
robots upright on a test stand or in a clear area. By default, each motor runs
at full power for one second per round.

| Test | What the report records |
| --- | --- |
| LEDs | `manual`. Each LED cycles through blue, green and red for visual inspection. |
| Motors | `manual`. Right, left and back motors receive separate pulses. |
| IMU | Z acceleration in thousandths of m/s². Passes between −10 and −8 m/s². |
| ADC | Battery voltage and three light readings. Passes between 2000 and 3700 mV, inclusive. |
| Magnetometer | The LIS2MDL chip ID, expected to be 64. |
| IR | A local echo on each available channel. The CSV masks show which channels passed and which were tested. |

Pogosim records its modeled IMU, battery and light readings. Physical checks
are marked `skip` there. The final CSV row summarizes the automated checks
across all rounds. A green final LED means the run completed without an
automated check or save failure. A red LED indicates a failure. The LED and
motor checks still need an observer.

## Configure and build

| Preprocessor constant | Default | Effect |
| --- | --- | --- |
| `AUTOTEST_ROUNDS` | `3` | Number of rounds, from 1 to 16. |
| `AUTOTEST_SAVE` | `1` | Save one CSV per run using the SDK PFFS API. |
| `AUTOTEST_BROADCAST` | `0` | Repeat the report over long IR packets after all rounds finish. |
| `AUTOTEST_MOTORS` | `1` | Exercise all three motors. Set to 0 for stationary diagnostics. |

The two outputs are independent. Clean before changing flags. For a hardware
build that sends reports to a probe and keeps its motors stopped, run

```sh
make -C examples/autotest clean
make -C examples/autotest bin AUTOTEST_CPPFLAGS='-DAUTOTEST_SAVE=0 -DAUTOTEST_BROADCAST=1 -DAUTOTEST_MOTORS=0'
```

The firmware is `examples/autotest/build/bin/firmware.bin`. With saving
enabled, each robot creates a new file such as `autotest-1.csv` using an available
ID. Blank flash can initialize on first save. A damaged or incompatible PFFS
catalog causes a save error. On a disposable test robot, the
[flash shell](../flash_file/README.md) can explicitly reset the filesystem.
Existing reports remain available for comparison with later runs.

To build the standalone simulator example, run
`make -C examples/autotest sim`, then launch
`./examples/autotest/autotest -c conf/autotest.yaml`.
The scenario exports `autotest.pgflash`. If fresh simulated flash contains
uninitialized data and saving reports a catalog error, use a formatted
flash archive with matching robot IDs, or use the broadcast demo below.

## Collect reports with the probe

On hardware, run [probe](../probe/README.md) on a separate Pogobot in IR range.
Leave reception enabled and wait for the sender runs to finish. Each sender
repeats its CSV with the same transfer ID for the run, paced with varying
delays. The probe keeps one record per sender and transfer. A later repeat
can supply a missing chunk. If a probe already holds another run's data,
save and clear it before starting a new collection.

For the mixed simulation, build the probe with the real autotest sender
enabled. The two senders use broadcast-only output and skip motor pulses.

```sh
make -C examples/probe clean
make -C examples/probe sim PROBE_AUTOTEST_DEMO=1
./examples/probe/probe -c conf/probe.yaml
```

In the probe console, run `status`, then `save fleet-autotest.json`.
If fresh simulated flash reports a catalog error, use `format YES` on this
disposable scenario and retry the save. Download the snapshot through the
flash shell or inspect the exported `probe.pgflash` as described in the
[probe README](../probe/README.md). If a file is incomplete, allow another
broadcast cycle and save under a new name. Each complete `autotest.csv`
record is a CSV file encoded in the JSON record's `hex` field.

The example below prints each complete report from a downloaded snapshot.

```python
import json

with open("fleet-autotest.json", encoding="utf-8") as stream:
    captures = json.load(stream)
for sender, records in captures.items():
    for record in records:
        if record.get("name") == "autotest.csv" and record["complete"]:
            print(f"Robot {sender}")
            print(bytes.fromhex(record["hex"]).decode("ascii"), end="")
```
