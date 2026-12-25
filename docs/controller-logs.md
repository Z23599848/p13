# Flight log laboratory

The archive at /static/replay.html supports P13 CSV, PX4 ULog and ArduPilot
DataFlash. It runs entirely in the browser. It cannot issue commands, connect
to a vehicle, flash firmware or validate the legacy simulator. The optional
Python converter below uses the upstream projects' readers directly.
The static viewer implements a limited independent reader for each format.

## Compare recordings

1. Choose a trusted local .ulg, .bin or .csv file. Check the source, number of
   samples and any quality warning. Select a sample for its recorded values.
2. Select **Set reference**, then choose another recording. A dashed trace
   represents the reference and a solid trace represents the current file.
   The table and inspector follow the current file. **Compare examples**
   loads two synthetic traces without input files.
3. **Remove reference** keeps the current file. **Clear all recordings**
   removes both traces. An unsuccessful import clears the active data but
   retains a previously pinned reference. Nothing is saved or uploaded.

The input limit is 32 MiB per binary log or 1 MiB per CSV, 6,000 retained
samples per recording and one million binary messages. Oversized data is
rejected instead of silently sampled. The view exposes only elapsed time,
fix code or P13 phase, recorded altitude and recorded speed. Absolute
timestamps and position coordinates are excluded from controller results.
Use trusted files on a trusted device. Raw recordings can contain private
coordinates, device identifiers and parameters. Never commit them.

## Supported fields

| Source | Selected stream | Units and limitations |
|---|---|---|
| PX4 .ulg | Instance zero of vehicle_gps_position, otherwise sensor_gps | timestamp in microseconds, altitude_msl_m in metres or legacy alt in millimetres, vel_m_s in m/s, fix_type and vel_ned_valid. Flat GPS definitions only. Appended data and unsupported incompatible flags are rejected. |
| ArduPilot .bin | DataFlash GPS message, instance zero when I is present | TimeUS in microseconds, Status, Alt as signed centimetres and Spd as float m/s. Requires FMT definitions. A partial trailing non-GPS message produces a warning. Partial GPS payloads are rejected. |
| P13 CSV | Original strict six-column dashboard export | Recorded seconds, phase, metres and m/s. Diagnostic CSVs are excluded. |
| Reader CSV | Five columns from the optional converter | source, elapsed_us, fix, altitude_m, speed_m_s. Each file uses one source. |

The two controller readers exclude fix codes below 3, invalid velocity,
negative speed and non-finite measurements. Codes are displayed as recorded.
A numeric fix code alone does not certify GPS quality. The controller time
origin is the first retained sample. P13 CSV keeps its original timestamps
in the table. Both charts use elapsed time relative to each series. Lines
connect observations across gaps. No resampling or clock synchronisation.
Altitude references, velocity definitions and sample intervals can differ.
Use the original log and native tools for complete diagnostics.

## Optional upstream readers

Use an isolated Python 3.12 environment and trusted local recordings.
Install the separate hash lock. The converter refuses existing outputs.

    python -m pip install --only-binary=:all: --require-hashes -r requirements-logs.lock
    python -m tools.controller_import logs/example.ulg logs/px4.csv
    python -m tools.controller_import logs/example.bin logs/ardupilot.csv

Open the resulting CSV in the same viewer. The converter discards
coordinates and absolute timestamps. Its output includes only usable
samples, so review the original for gaps and warnings. Upstream readers
can tolerate different inputs from the stricter browser subset. This
optional environment is separate from the workspace and the simulator.

[PX4 pyulog](https://github.com/PX4/pyulog) and
[ArduPilot pymavlink](https://github.com/ArduPilot/pymavlink) are installed
only for the converter and compatibility tests. No firmware, upstream
binaries, raw logs or Python dependencies are bundled in the static ZIP.
The [ULog specification](https://docs.px4.io/main/en/dev_log/ulog_file_format.html)
and [GPS log definitions](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_GPS/LogStructure.h)
describe the upstream formats.

## Reproduction and public hosting

Run node --test tests/*.test.cjs and python -m tools.check_controller_logs
from the repository root. The latter downloads three upstream test files
at pinned revisions, verifies their SHA-256 hashes, compares every retained
row with the upstream Python libraries and removes temporary fixtures.
It sends no user recordings. CI checks both binary readers, invalid inputs,
reference handling and the absence of external requests in the browser.

For a public preview such as p13.labxiii.org, serve the verified portable
ZIP contents from a dedicated static directory, for example /lab/, with
the existing archive CSP including connect-src 'none' and the response
header frame-ancestors 'none'. Keep scripts and styles beside index.html.
Serve files over HTTPS without third-party analytics or upload endpoints.
Do not mount the private workspace, databases, raw logs or simulator sockets.
Verify the two synthetic traces, sample inspection, clear and blocked
network access before switching links. Roll back by restoring the prior
static directory. Building or merging this change does not deploy a site.
