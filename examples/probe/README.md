# Stationary IR probe

The probe stops all three motors and starts receiving long IR user packets.
It uses the sender ID in the SDK packet header and keeps records in receive
order within each sender. Use `pogobot_infrared_sendLongMessage_omniGen()`
or a directed long-message send from your controller. Short messages carry
no sender ID and are skipped.

Build and run the demo from the repository root.

```sh
make -C examples/probe sim
./examples/probe/probe -c conf/probe.yaml
```

The scenario has one probe and two stationary senders. Each sender sends
`demo.txt` in two chunks using transfer ID 1. Type `status` and `save` in the
launch terminal after the senders finish. Fresh Pogosim flash can contain
uninitialized bytes. If the demo reports a catalog error, use `format YES`
then repeat `save`. Quit normally to export
`probe.pgflash`. On hardware, build with `make -C examples/probe bin` and
use a UART terminal with the running probe. Both builds use the SDK's PFFS
API. The Makefile accepts `POGO_SDK` for an alternate SDK path.

| Command | Action |
| --- | --- |
| `rx on` / `rx off` | Start or pause recording. Captured records stay in RAM. |
| `status` | Show reception state, record count, reserved bytes and rejected packets. |
| `save [name.json]` | Create a JSON file in a free PFFS slot. Defaults to `probe.json`. |
| `clear YES` | Discard the RAM capture, including incomplete files. |
| `format YES` | Reset PFFS and remove access to every saved file on this robot. Keeps the RAM capture. |
| `help` | List commands. |

`save` preserves the capture and requires a new filename each time. It can
initialize a blank filesystem. For a damaged or incompatible catalog, it
reports the error and keeps the RAM capture. Flash writing is synchronous.
Pause senders during a save if they might fill the IR receive queue.
Names take up to 32 ASCII letters, digits, dots, underscores or hyphens.

Each probe reserves 8 KiB for names and payloads and has room for 96 records
by default. To change the limits, clean the build and pass flags such as
`PROBE_CPPFLAGS="-DPROBE_DATA_BYTES=4096 -DPROBE_MAX_RECORDS=32"` to make.
A file header reserves its full declared size. When the
buffer fills, new records are dropped. Reserved files can still receive their
remaining chunks. `clear YES` releases all reserved space.

On hardware, inspect a saved file with the [flash shell](../flash_file/README.md)
or download it with `tools/pffs_transfer.py --port /dev/ttyUSB0 download probe.json capture.json`
while the flash shell is running. In Pogosim, copy `conf/probe.yaml`, keep its
object categories and counts, and change `flash_state` to
`input_file: "probe.pgflash"`. Launch `flash_file` with that copy. Use
`robots` and `use <id>` to select the probe printed by the `probe[ID]>` prompt,
then run `cat probe.json`.

The [autotest example](../autotest/README.md) can broadcast its diagnostic
reports to this probe. Build with `PROBE_AUTOTEST_DEMO=1` after cleaning to
use autotest senders in `conf/probe.yaml`.

## Send a file from a controller

Use the functions in [protocol.h](protocol.h) to produce the two headers below,
or encode the fields directly. All integers use little endian byte order.
The first four bytes are ASCII `PBR1`. The next byte is the packet kind.

| Kind | Bytes after the kind byte |
| --- | --- |
| `1` (begin) | 16-bit transfer ID, 16-bit file size, 32-bit file CRC-32/ISO-HDLC, then a 1–32 byte filename using the characters allowed by `save`. |
| `2` (chunk) | 16-bit transfer ID, 16-bit byte offset, then at least one file byte. |

Ordinary payloads can use any bytes except the reserved initial `PBR1`
prefix. Use a fresh transfer ID for each file from a given sender until the probe is
cleared. Send the begin packet first and then send chunks in order, within the
SDK's payload limit. Keep packets small and pace them for the IR link.
Duplicate headers and identical repeated chunks are accepted. If a chunk is
lost, the probe retains the contiguous prefix and rejects chunks past the gap.
This is a receive-only protocol. Reliability beyond the checksum and duplicate
checks depends on how the sender schedules or repeats transmissions.

The JSON object's keys are decimal sender IDs. Each value is an array of
packet and file records in arrival order, with a file's position set by its
begin packet. `hex` preserves arbitrary bytes. A file has `complete: true`
only when its declared length and CRC match. Otherwise `hex` contains the
prefix received so far, which may be empty or fail the checksum.

```json
{
  "31023": [
    {"kind": "packet", "hex": "00ff"},
    {"kind": "file", "name": "sample.bin", "id": 1, "size": 8, "crc32": 0, "complete": false, "hex": "0102"}
  ]
}
```
