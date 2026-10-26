# aero_offboard_checks

Telemetry safety checks shared by the Autonomy Park flight nodes:
autonomy_test's `hover_test` and apark_rise_controller. Pure Python, no ROS
dependency, so every check is unit tested without a vehicle
(`test/test_safety_checks.py`).

| Module | What it does |
|---|---|
| `safety_checks.py` | Checks fed one sample per received message and asked for their status at a given time: `Check` (keeps arriving, keeps being good), `StalenessCheck` (newest data recent enough), `TimesyncCheck` (MAVROS link round trip, clock offset set), `RtkFixCheck`, `RangeCheck`, `BatteryCheck`, and `SafetyMonitor` to evaluate a set |
| `clock_sync.py` | Is this machine's clock in sync with the lab time server (kernel flag plus an NTP query), as homebrew_docker's entrypoint checks |
| `system_stats.py` | CPU, RAM, GPU load, hottest thermal zone and CPU clocks, sampled once a second in a background thread; for logs, never a failsafe |

Nothing here commands a vehicle. Each node decides what an unhealthy check
means (refuse to arm, or land) and which exit code it reports.

The checks' behaviour, limits and exit codes are documented where they are
used: autonomy_test's README and apark_rise_controller's README.
