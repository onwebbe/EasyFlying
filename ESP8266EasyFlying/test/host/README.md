# Body-axis regression checks

Run from the project root:

```sh
sh test/host/run.sh
```

Requires a C++17 compiler (`CXX` selects it). Builds into a temporary directory
and removes the test executable on exit. Requires Python 3.10+ for logger tests;
does not require PlatformIO or a board.

The stubs provide MPU6050 register samples and EEPROM; production sensor,
attitude, controller, mixer, RX and storage sources are compiled directly.
Checks cover dynamic tilt followed by a hold, physical restoring/damping torque
for the documented motor geometry, stick direction conversion and one-time
calibration migration. This is a direction/regression test, not a flight model.

Diagnostic tests additionally use the actual telemetry sender with fake WiFi:
no diagnostic UDP in ARMED/ARMING/FAILSAFE, bounded ring overwrite, disarmed
download, rate limiting and send retry. Fixed binary records are decoded by
the production Python logger, including an actual localhost two-port UDP test
and delayed-download CSV merging. Run with an approved `TMPDIR` when needed.
