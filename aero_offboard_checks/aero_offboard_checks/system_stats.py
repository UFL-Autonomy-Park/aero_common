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
Load of the machine a node runs on, for the log (never a failsafe).

CPU and RAM come from /proc, temperatures and CPU clocks from /sys, all of
which exist on the Jetsons and on Ubuntu PCs. GPU load comes from the
Jetson's sysfs node when there is one, otherwise from ``nvidia-smi``
(desktop GPUs); NaN when neither exists. A slow control loop shows up in
the node's own timing checks; these values explain why (e.g. a Jetson
throttling its clocks when hot, or the RAM nearly full).

``SystemStatsSampler`` reads everything in a background thread once per
period, so a caller on a control loop only copies the latest values.
"""

import glob
import math
import os
import subprocess
import threading
from typing import Dict, List, Optional, Tuple

# Jetson GPU load, 0-1000 (tenths of a percent). The path differs between
# L4T releases; the first one that exists is used.
JETSON_GPU_LOAD_GLOBS = [
    '/sys/devices/platform/bus@0/*.gpu/load',   # JetPack 6 (L4T 36)
    '/sys/devices/platform/*.gpu/load',
    '/sys/devices/gpu.0/load',                  # JetPack 4/5
    '/sys/devices/platform/gpu.0/load',
]

FIELDS = ['cpu_percent', 'ram_used_percent', 'ram_available_mb', 'gpu_percent',
          'max_temp_c', 'max_temp_zone', 'cpu_mhz_min', 'cpu_mhz_max']


def read_cpu_times(proc_stat: str = '/proc/stat') -> Tuple[int, int]:
    """Return (busy, total) jiffies summed over all CPUs (the 'cpu' line)."""
    with open(proc_stat) as f:
        fields = [int(x) for x in f.readline().split()[1:]]
    idle = fields[3] + (fields[4] if len(fields) > 4 else 0)  # idle + iowait
    total = sum(fields[:8])  # user..steal; guest is already counted in user
    return total - idle, total


def cpu_percent(previous: Tuple[int, int], current: Tuple[int, int]) -> float:
    busy = current[0] - previous[0]
    total = current[1] - previous[1]
    return math.nan if total <= 0 else 100.0 * busy / total


def read_memory(meminfo: str = '/proc/meminfo') -> Tuple[float, float]:
    """Return (used percent, available MB). Available counts reclaimable cache."""
    values: Dict[str, int] = {}
    with open(meminfo) as f:
        for line in f:
            key, _, rest = line.partition(':')
            values[key] = int(rest.split()[0])  # kB
    total, available = values['MemTotal'], values['MemAvailable']
    return 100.0 * (total - available) / total, available / 1024.0


def read_max_temperature(thermal_root: str = '/sys/class/thermal') -> Tuple[float, str]:
    """Return the hottest thermal zone (deg C, its type); (NaN, '') if none."""
    best, best_zone = math.nan, ''
    for zone in sorted(glob.glob(os.path.join(thermal_root, 'thermal_zone*'))):
        try:
            with open(os.path.join(zone, 'temp')) as f:
                temp_c = int(f.read().strip()) / 1000.0
            with open(os.path.join(zone, 'type')) as f:
                kind = f.read().strip()
        except (OSError, ValueError, TypeError):
            # Some zones refuse reads when their sensor is off; on Jetsons some
            # return no data at all, which Python raises as a TypeError
            continue
        if math.isnan(best) or temp_c > best:
            best, best_zone = temp_c, kind
    return best, best_zone


def read_cpu_mhz(cpu_root: str = '/sys/devices/system/cpu') -> Tuple[float, float]:
    """Return (lowest, highest) current CPU clock in MHz; NaN if unreadable."""
    mhz: List[float] = []
    for path in glob.glob(os.path.join(cpu_root, 'cpu[0-9]*', 'cpufreq', 'scaling_cur_freq')):
        try:
            with open(path) as f:
                mhz.append(int(f.read().strip()) / 1000.0)
        except (OSError, ValueError):
            continue
    return (min(mhz), max(mhz)) if mhz else (math.nan, math.nan)


def find_jetson_gpu_load(patterns: List[str] = JETSON_GPU_LOAD_GLOBS) -> Optional[str]:
    for pattern in patterns:
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    return None


def read_jetson_gpu_percent(path: str) -> float:
    with open(path) as f:
        return int(f.read().strip()) / 10.0


def read_nvidia_smi_percent() -> float:
    """Busiest desktop GPU's utilization; NaN if nvidia-smi is missing or fails."""
    try:
        out = subprocess.run(
            ['nvidia-smi', '--query-gpu=utilization.gpu', '--format=csv,noheader,nounits'],
            capture_output=True, text=True, timeout=2.0, check=True).stdout
        return max(float(x) for x in out.split())
    except (OSError, subprocess.SubprocessError, ValueError):
        return math.nan


class SystemStatsSampler:
    """Samples the values in ``FIELDS`` every ``period_s`` in a daemon thread."""

    def __init__(self, period_s: float = 1.0) -> None:
        self.period_s = period_s
        self._lock = threading.Lock()
        self._latest: Dict[str, object] = {k: math.nan for k in FIELDS}
        self._latest['max_temp_zone'] = ''
        self._stop = threading.Event()
        self._jetson_gpu = find_jetson_gpu_load()
        self._prev_cpu: Optional[Tuple[int, int]] = None
        self._thread = threading.Thread(target=self._run, daemon=True)

    @property
    def gpu_source(self) -> str:
        return self._jetson_gpu or 'nvidia-smi'

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def latest(self) -> Dict[str, object]:
        with self._lock:
            return dict(self._latest)

    def sample_once(self) -> Dict[str, object]:
        sample: Dict[str, object] = {}
        try:
            cpu = read_cpu_times()
            sample['cpu_percent'] = (math.nan if self._prev_cpu is None
                                     else cpu_percent(self._prev_cpu, cpu))
            self._prev_cpu = cpu
        except (OSError, ValueError, IndexError):
            sample['cpu_percent'] = math.nan
        try:
            sample['ram_used_percent'], sample['ram_available_mb'] = read_memory()
        except (OSError, ValueError, KeyError):
            sample['ram_used_percent'] = sample['ram_available_mb'] = math.nan
        try:
            sample['gpu_percent'] = (read_jetson_gpu_percent(self._jetson_gpu)
                                     if self._jetson_gpu else read_nvidia_smi_percent())
        except (OSError, ValueError):
            sample['gpu_percent'] = math.nan
        sample['max_temp_c'], sample['max_temp_zone'] = read_max_temperature()
        sample['cpu_mhz_min'], sample['cpu_mhz_max'] = read_cpu_mhz()
        with self._lock:
            self._latest = sample
        return sample

    def _run(self) -> None:
        while not self._stop.is_set():
            self.sample_once()
            self._stop.wait(self.period_s)
