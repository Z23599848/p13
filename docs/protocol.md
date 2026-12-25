# Local WebSocket protocol

The local service accepts one simulation per connection at /ws. Send a JSON object with exactly the seven numeric fields launch_lat, launch_lon, payload_lat, payload_lon, payload_alt, land_lat and land_lon. All latitude values must be in [-90,90], longitude in [-180,180], and payload altitude in [0,1000000] metres. Booleans, strings, duplicate fields and non-finite values are rejected. Maximum initial message size is 4 KiB.

Server messages have an explicit type:

- status: contains status and a human-readable message. running is nonterminal. finished, cancelled, invalid, error, timeout, busy and limit are terminal.
- telemetry: contains simulated time (seconds), latitude and longitude (degrees), altitude (metres), speed (metres per second), legacy phase and a four-element quaternion.

An invalid model orientation produces a terminal error before a running status or telemetry is emitted. This known legacy-model defect is not corrected by the transport layer. Failed runs release their resources and may leave header-only logs.

To cancel a running simulation, send the exact text stop. The connection closes after the terminal status. Disconnects also release local log handles and mission capacity. Start a fresh connection for another run.

The legacy phase label LANDED does not establish safe or successful landing. The server's finished status means only that the model reached its terminal state. All data are for educational visualisation, not real flight operations.

GET /health reports local service availability and active mission count. The default process listens only on loopback; browser-origin validation is not a substitute for authentication. Do not expose the development service publicly without a separate security review.
