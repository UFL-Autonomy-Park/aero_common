# Changelog

The newest version is first. The version here, in `package.xml`, `setup.py`
and `aero_offboard_checks/__init__.py` must match (`test/test_version.py`).

## 0.1.0

First version.

- `safety_checks.py` and `clock_sync.py` moved here from autonomy_test
  (unchanged except that exit codes are plain ints), so autonomy_test's
  hover test and apark_rise_controller share one copy.
- `system_stats.py`: CPU, RAM, GPU load, hottest thermal zone and CPU
  clocks, sampled in a background thread, for logging.
