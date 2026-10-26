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

"""
Safety checks on vehicle telemetry, independent of ROS.

Each check is fed samples (one per received message) and asked for its
status at a given time. A check is unhealthy when

- it has never received a sample,
- no sample arrived within ``arrival_timeout_s`` (the stream stopped), or
- its last ``consecutive`` samples were all bad (the stream is wrong).

Times are passed in explicitly (a monotonic clock for arrivals), so the
checks can be unit tested without ROS. Used by autonomy_test's hover test
and apark_rise_controller. Nothing here commands the vehicle: callers
decide what an unhealthy check means (block arming, or land), and choose
the exit codes (any int; the nodes use their own IntEnum).
"""

from dataclasses import dataclass
import math
from typing import List, Optional

RTK_FIXED = 6  # mavros_msgs/GPSRAW.GPS_FIX_TYPE_RTK_FIXED


@dataclass
class CheckStatus:
    """Result of evaluating one check at one time."""

    name: str
    healthy: bool
    detail: str
    exit_code: int


class Check:
    """A stream of samples that must keep arriving and keep being good."""

    def __init__(self, name: str, exit_code: int, lost_exit_code: int,
                 arrival_timeout_s: float, consecutive: int = 1,
                 applies_in_flight: bool = True) -> None:
        if arrival_timeout_s <= 0.0:
            raise ValueError(f'{name}: arrival_timeout_s must be > 0')
        if consecutive < 1:
            raise ValueError(f'{name}: consecutive must be >= 1')
        self.name = name
        self.exit_code = exit_code              # used when samples are bad
        self.lost_exit_code = lost_exit_code    # used when samples stop
        self.arrival_timeout_s = arrival_timeout_s
        self.consecutive = consecutive
        self.applies_in_flight = applies_in_flight
        self.last_arrival_s: Optional[float] = None
        self.bad_streak = 0
        self.last_detail = 'no data yet'
        self.samples = 0

    def add_sample(self, now_s: float, ok: bool, detail: str) -> None:
        """Record one received message; ``now_s`` is a monotonic time."""
        self.last_arrival_s = now_s
        self.samples += 1
        self.bad_streak = 0 if ok else self.bad_streak + 1
        self.last_detail = detail

    def status(self, now_s: float) -> CheckStatus:
        """Evaluate the check at monotonic time ``now_s``."""
        if self.last_arrival_s is None:
            return CheckStatus(self.name, False, 'no message received yet',
                               self.lost_exit_code)
        silent_s = now_s - self.last_arrival_s
        if silent_s > self.arrival_timeout_s:
            return CheckStatus(
                self.name, False,
                f'no message for {silent_s:.2f} s (limit {self.arrival_timeout_s:.2f} s)',
                self.lost_exit_code)
        if self.bad_streak >= self.consecutive:
            return CheckStatus(
                self.name, False,
                f'{self.bad_streak} bad in a row (limit {self.consecutive}): {self.last_detail}',
                self.exit_code)
        return CheckStatus(self.name, True, self.last_detail, self.exit_code)


class StalenessCheck(Check):
    """
    The newest data must be recent: staleness = now - newest sample time.

    Evaluated whenever the status is asked for, not per message, so it does
    not depend on the message rate: a stall shows as growing staleness
    whether the stream runs at 30 or 100 Hz, and a burst of late messages
    arriving together after a stall counts once, as the stall it was.

    MAVROS stamps PX4 data with PX4's sample time converted to this
    machine's clock. At each arrival that stamp is moved onto the monotonic
    clock using the age at arrival (receive wall time - stamp), so staleness
    includes the serial link, MAVROS, DDS and (on a ground PC) Wi-Fi and the
    clock offset between the machines.

    Unhealthy when the newest data is older than the limit, or when a
    message arrived with an age below minus the limit (the clocks disagree).
    Staleness is the time since the last arrival plus that message's age at
    arrival; ``lost_exit_code`` is used when the silence is the larger part
    (the stream stalled or stopped), ``exit_code`` when the age is (messages
    arrive, but late).
    """

    def __init__(self, name: str, max_staleness_s: float, **kwargs) -> None:
        if max_staleness_s <= 0.0:
            raise ValueError(f'{name}: max_staleness_s must be > 0')
        # Silence longer than the limit is also staleness beyond it (the base
        # class reports it as lost); one clock-disagreement sample is enough.
        super().__init__(name, arrival_timeout_s=max_staleness_s, consecutive=1, **kwargs)
        self.max_staleness_s = max_staleness_s
        self.last_age_s = math.nan
        self.newest_sample_s: Optional[float] = None  # monotonic

    def add_stamped(self, now_s: float, receive_wall_s: float, stamp_wall_s: float) -> None:
        age_s = receive_wall_s - stamp_wall_s
        self.last_age_s = age_s
        sample_s = now_s - age_s
        if self.newest_sample_s is None or sample_s > self.newest_sample_s:
            self.newest_sample_s = sample_s
        ok = age_s >= -self.max_staleness_s
        self.add_sample(now_s, ok, f'age {age_s * 1e3:.1f} ms at arrival' if ok else
                        f'age {age_s * 1e3:.1f} ms: clocks disagree '
                        f'(limit -{self.max_staleness_s * 1e3:.0f} ms)')

    def staleness_s(self, now_s: float) -> float:
        return math.nan if self.newest_sample_s is None else now_s - self.newest_sample_s

    def status(self, now_s: float) -> CheckStatus:
        base = super().status(now_s)
        if not base.healthy:
            return base
        stale_s = self.staleness_s(now_s)
        silent_s = now_s - self.last_arrival_s
        detail = (f'newest data {stale_s * 1e3:.0f} ms old: {silent_s * 1e3:.0f} ms since the '
                  f'last message, which was {self.last_age_s * 1e3:.0f} ms old on arrival '
                  f'(limit {self.max_staleness_s * 1e3:.0f} ms)')
        code = self.lost_exit_code if silent_s >= self.last_age_s else self.exit_code
        return CheckStatus(self.name, stale_s <= self.max_staleness_s, detail, code)


class TimesyncCheck(Check):
    """
    MAVROS's link round trip must be short and its clock offset set.

    While MAVROS's estimated FCU clock offset is still 0 (just connected, or
    after a timesync reset) MAVROS stamps PX4 data with its own receive time
    instead of PX4's sample time, so ages computed from those stamps look
    perfect while meaning nothing. A zero offset therefore counts as bad.
    """

    def __init__(self, name: str, max_rtt_ms: float, **kwargs) -> None:
        super().__init__(name, **kwargs)
        if max_rtt_ms <= 0.0:
            raise ValueError(f'{name}: max_rtt_ms must be > 0')
        self.max_rtt_ms = max_rtt_ms
        self.last_rtt_ms = math.nan
        self.last_offset_ns = 0

    def add_timesync(self, now_s: float, rtt_ms: float, estimated_offset_ns: int) -> None:
        self.last_rtt_ms = rtt_ms
        self.last_offset_ns = estimated_offset_ns
        if estimated_offset_ns == 0:
            self.add_sample(now_s, False, 'MAVROS clock offset not estimated yet (0)')
            return
        ok = 0.0 <= rtt_ms <= self.max_rtt_ms
        self.add_sample(now_s, ok, f'round trip {rtt_ms:.1f} ms (limit {self.max_rtt_ms:.0f} ms)')


class RtkFixCheck(Check):
    """GPS fix type must be RTK fixed (6) on every message."""

    def add_fix(self, now_s: float, fix_type: int) -> None:
        self.add_sample(now_s, fix_type == RTK_FIXED,
                        f'fix_type {fix_type} (required {RTK_FIXED}, RTK fixed)')


class RangeCheck(Check):
    """
    Downward rangefinder: must keep arriving; in flight, must be valid.

    On the ground a downward lidar reads below its minimum range (the LW20
    on homebrew05 reads 0.08 m with a 0.20 m minimum), so validity is only
    required once ``require_valid`` is set (in the hold, after takeoff).
    """

    def __init__(self, name: str, **kwargs) -> None:
        super().__init__(name, **kwargs)
        self.require_valid = False
        self.last_range_m = math.nan

    def add_range(self, now_s: float, range_m: float, min_m: float, max_m: float) -> None:
        self.last_range_m = range_m
        valid = math.isfinite(range_m) and min_m <= range_m <= max_m
        detail = f'range {range_m:.2f} m (valid {min_m:.2f} to {max_m:.2f} m)'
        self.add_sample(now_s, valid or not self.require_valid, detail)


class BatteryCheck(Check):
    """
    Pack voltage per cell must not stay below the limit.

    Voltage sags under load, so a single low sample is not a fault: the
    check trips once the voltage has been below the limit continuously
    for ``sustain_s``. After landing the voltage recovers and arming may be
    allowed again; the pack should still be replaced.
    """

    def __init__(self, name: str, cells: int, min_cell_v: float, sustain_s: float,
                 **kwargs) -> None:
        super().__init__(name, **kwargs)
        if cells < 1 or min_cell_v <= 0.0 or sustain_s < 0.0:
            raise ValueError(f'{name}: cells >= 1, min_cell_v > 0 and sustain_s >= 0 required')
        self.cells = cells
        self.min_cell_v = min_cell_v
        self.sustain_s = sustain_s
        self.below_since_s: Optional[float] = None
        self.last_cell_v = math.nan

    def add_voltage(self, now_s: float, pack_v: float) -> None:
        cell_v = pack_v / self.cells
        self.last_cell_v = cell_v
        # Compare whole millivolts (MAVLink's unit): in floating point
        # 22.2 / 6 < 3.7, which would count a pack exactly at the limit as low.
        if round(pack_v * 1e3) >= round(self.cells * self.min_cell_v * 1e3):
            self.below_since_s = None
        elif self.below_since_s is None:
            self.below_since_s = now_s
        low_for_s = 0.0 if self.below_since_s is None else now_s - self.below_since_s
        ok = self.below_since_s is None or low_for_s < self.sustain_s
        self.add_sample(now_s, ok,
                        f'{pack_v:.2f} V = {cell_v:.3f} V/cell (limit {self.min_cell_v:.2f}), '
                        f'below for {low_for_s:.1f} s (limit {self.sustain_s:.1f} s)')


class SafetyMonitor:
    """A set of checks evaluated together."""

    def __init__(self, checks: List[Check]) -> None:
        names = [c.name for c in checks]
        if len(set(names)) != len(names):
            raise ValueError(f'duplicate check names: {names}')
        self.checks = checks

    def failing(self, now_s: float, in_flight: bool) -> List[CheckStatus]:
        """Unhealthy checks at ``now_s``; in flight, only those that apply."""
        result = []
        for check in self.checks:
            if in_flight and not check.applies_in_flight:
                continue
            status = check.status(now_s)
            if not status.healthy:
                result.append(status)
        return result
