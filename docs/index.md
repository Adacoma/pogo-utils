# Documentation map

Start with the [project README](../README.md), [getting started](getting_started.md),
[architecture](architecture.md), and [example/API coverage catalog](examples.md).

## Tutorials

| Task | Tutorial |
| --- | --- |
| Combine magnetometer, PID, wall avoidance, and kinematics | [Controllers](tutorials/controllers.md) |
| Create, read, replace, and manage files with exact byte lengths | [PFFS](tutorials/pffs.md) |
| Cache and persist print, CSV, or binary data | [Flash logs](tutorials/flash_logs.md) |
| Choose, configure, and integrate a neural network | [ANN](tutorials/ann.md) |
| Evaluate candidates with local or social optimizers | [Optimization](tutorials/optimization.md) |
| Choose and use fixed-point formats | [Fixed point](tutorials/fixed_point.md) |

## System guides

[Sensing and calibration](systems/sensing_and_calibration.md) ·
[Heading PID](systems/heading_pid.md) ·
[Motion and avoidance](systems/motion_and_avoidance.md) ·
[Run-and-tumble](../examples/run_and_tumble/README.md) ·
[PFFS and SDK integration](flash_files.md) · [UART transfers and automatic IDs](uart_file_transfer.md) ·
[Stationary IR probe](../examples/probe/README.md) · [Robot autotest](../examples/autotest/README.md) ·
[Flash logs](systems/flash_logs.md) ·
[Lightweight printing](systems/printing.md) ·
[Neural networks](systems/neural_networks.md) ·
[Optimization](systems/optimization.md) ·
[Social learning/HIT](systems/social_learning.md) ·
[SSR](systems/ssr.md) · [Fixed point](systems/fixed_point.md) ·
[tiny_alloc](systems/tiny_alloc.md).

## Development and evidence

[Extending the library](extending.md) · [Troubleshooting](troubleshooting.md) ·
[Current state and next tasks](current_state.md) · [Historical code audit](code_audit.md) ·
[Audit fixes and validation](code_audit.md#high-priority-fixes-after-follow-up-review).

The [example catalog](examples.md) links all example READMEs and maps all
installed public headers to guides. Internal headers are implementation details.

For a compact controller, start with
[go_straight_simple](../examples/go_straight_simple/README.md), with a fully commented main.c.
