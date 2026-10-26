# Copyright 2026 Max Gardenswartz
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Unit tests for safety_checks (no ROS needed)."""

from enum import IntEnum

from aero_offboard_checks.safety_checks import (BatteryCheck, Check, RangeCheck, RtkFixCheck,
                                        SafetyMonitor, StalenessCheck, TimesyncCheck)
import pytest


class ExitCode(IntEnum):
    """Stand-in codes; the nodes define their own."""

    PREFLIGHT_TIMEOUT = 20
    POSITION_STALE = 41
    POSITION_LOST = 42
    LINK_RTT_HIGH = 43
    TIMESYNC_LOST = 44
    RTK_NOT_FIXED = 45
    GPS_LOST = 46
    DISTANCE_SENSOR_FAULT = 47
    BATTERY_LOW = 49


def staleness_check(limit_s=0.1):
    return StalenessCheck('position_staleness', limit_s, exit_code=ExitCode.POSITION_STALE,
                          lost_exit_code=ExitCode.POSITION_LOST)


def feed(c, t0, t1, rate_hz, age_s):
    """Messages arriving at rate_hz from t0 to t1 (monotonic = wall here), each age_s old."""
    n = round((t1 - t0) * rate_hz)
    for i in range(n + 1):
        t = t0 + i / rate_hz
        c.add_stamped(t, t, t - age_s)


def test_no_data_is_unhealthy_with_lost_code():
    s = staleness_check().status(0.0)
    assert not s.healthy and s.exit_code == ExitCode.POSITION_LOST


@pytest.mark.parametrize('rate_hz', [30.0, 50.0, 100.0])
def test_steady_stream_is_healthy_at_any_rate(rate_hz):
    c = staleness_check()
    feed(c, 1.0, 2.0, rate_hz, 0.02)
    assert c.status(2.0 + 0.5 / rate_hz).healthy


def test_stall_trips_as_lost_once_staleness_passes_limit():
    c = staleness_check()
    feed(c, 1.0, 2.0, 100.0, 0.008)
    assert c.status(2.09).healthy                      # 98 ms stale
    s = c.status(2.095)                                # 103 ms stale, silent for 95
    assert not s.healthy and s.exit_code == ExitCode.POSITION_LOST


def test_late_messages_trip_as_stale_with_no_count_needed():
    c = staleness_check()
    c.add_stamped(1.0, 1.0, 1.0 - 0.12)                # one message, already 120 ms old
    s = c.status(1.0)
    assert not s.healthy and s.exit_code == ExitCode.POSITION_STALE


def test_wifi_stall_and_catch_up_burst():
    """Homebrew08 at a ground PC, 2026-10-20: ~185 ms silence, then old messages at once."""
    def run(limit_s):
        c = staleness_check(limit_s)
        feed(c, 1.0, 2.0, 100.0, 0.008)
        during = c.status(2.15)                        # 150 ms into the stall
        for i, age in enumerate((0.111, 0.08, 0.054)):  # burst within 2 ms
            t = 2.185 + i * 0.001
            c.add_stamped(t, t, t - age)
        return during, c.status(2.19)                  # newest is 54 ms old + 3 ms
    during, after = run(0.1)
    assert not during.healthy and during.exit_code == ExitCode.POSITION_LOST
    assert after.healthy
    during, after = run(0.25)
    assert during.healthy and after.healthy


def test_older_message_arriving_late_does_not_reset_staleness():
    c = staleness_check()
    c.add_stamped(1.0, 1.0, 0.99)                      # sample at 0.99
    c.add_stamped(1.05, 1.05, 0.95)                    # older sample, out of order
    assert abs(c.staleness_s(1.05) - 0.06) < 1e-9


def test_negative_age_beyond_limit_is_bad():
    c = staleness_check()
    c.add_stamped(1.0, 100.0, 100.2)                   # stamp 200 ms in the future
    s = c.status(1.0)
    assert not s.healthy and s.exit_code == ExitCode.POSITION_STALE


def test_timesync_zero_offset_is_bad_even_with_good_rtt():
    c = TimesyncCheck('link_rtt', 50.0, exit_code=ExitCode.LINK_RTT_HIGH,
                      lost_exit_code=ExitCode.TIMESYNC_LOST, arrival_timeout_s=0.5,
                      consecutive=1)
    c.add_timesync(1.0, 2.0, 0)
    assert not c.status(1.0).healthy
    c.add_timesync(1.1, 2.0, 123456)
    assert c.status(1.1).healthy
    c.add_timesync(1.2, 60.0, 123456)
    s = c.status(1.2)
    assert not s.healthy and s.exit_code == ExitCode.LINK_RTT_HIGH


def test_rtk_trips_on_first_non_fixed():
    c = RtkFixCheck('rtk_fix', ExitCode.RTK_NOT_FIXED, ExitCode.GPS_LOST, 1.0)
    c.add_fix(1.0, 6)
    assert c.status(1.0).healthy
    c.add_fix(1.2, 5)
    s = c.status(1.2)
    assert not s.healthy and s.exit_code == ExitCode.RTK_NOT_FIXED


def test_range_validity_only_when_required():
    c = RangeCheck('distance_sensor', exit_code=ExitCode.DISTANCE_SENSOR_FAULT,
                   lost_exit_code=ExitCode.DISTANCE_SENSOR_FAULT,
                   arrival_timeout_s=0.5, consecutive=3)
    for i in range(5):
        c.add_range(1.0 + i * 0.1, 0.08, 0.2, 100.0)   # on the ground
    assert c.status(1.4).healthy
    c.require_valid = True
    for i in range(3):
        c.add_range(2.0 + i * 0.1, 0.08, 0.2, 100.0)
    assert not c.status(2.2).healthy
    c.add_range(2.3, 2.5, 0.2, 100.0)
    assert c.status(2.3).healthy


def test_range_nan_is_invalid():
    c = RangeCheck('distance_sensor', exit_code=ExitCode.DISTANCE_SENSOR_FAULT,
                   lost_exit_code=ExitCode.DISTANCE_SENSOR_FAULT,
                   arrival_timeout_s=0.5, consecutive=1)
    c.require_valid = True
    c.add_range(1.0, float('nan'), 0.2, 100.0)
    assert not c.status(1.0).healthy


def battery():
    return BatteryCheck('battery', 6, 3.7, 5.0, exit_code=ExitCode.BATTERY_LOW,
                        lost_exit_code=ExitCode.BATTERY_LOW, arrival_timeout_s=1.0)


def test_battery_sag_shorter_than_sustain_is_ok():
    c = battery()
    c.add_voltage(0.0, 21.0)          # 3.5 V/cell
    c.add_voltage(4.9, 21.0)
    assert c.status(4.9).healthy
    c.add_voltage(5.0, 23.0)          # recovered: timer resets
    c.add_voltage(9.0, 21.0)
    c.add_voltage(13.9, 21.0)
    assert c.status(13.9).healthy


def test_battery_sustained_low_trips():
    c = battery()
    c.add_voltage(0.0, 21.0)
    c.add_voltage(5.0, 21.0)
    s = c.status(5.0)
    assert not s.healthy and s.exit_code == ExitCode.BATTERY_LOW


def test_battery_exactly_at_limit_is_ok():
    c = battery()
    c.add_voltage(0.0, 22.2)
    c.add_voltage(10.0, 22.2)
    assert c.status(10.0).healthy


def test_monitor_skips_preflight_only_checks_in_flight():
    pre = Check('disarmed_at_start', ExitCode.PREFLIGHT_TIMEOUT, ExitCode.PREFLIGHT_TIMEOUT,
                1.0, applies_in_flight=False)
    flight = RtkFixCheck('rtk_fix', ExitCode.RTK_NOT_FIXED, ExitCode.GPS_LOST, 1.0)
    pre.add_sample(1.0, False, 'vehicle armed')
    flight.add_fix(1.0, 6)
    m = SafetyMonitor([pre, flight])
    assert [s.name for s in m.failing(1.0, in_flight=False)] == ['disarmed_at_start']
    assert m.failing(1.0, in_flight=True) == []


def test_duplicate_names_rejected():
    with pytest.raises(ValueError):
        SafetyMonitor([RtkFixCheck('x', ExitCode.RTK_NOT_FIXED, ExitCode.GPS_LOST, 1.0),
                       RtkFixCheck('x', ExitCode.RTK_NOT_FIXED, ExitCode.GPS_LOST, 1.0)])
