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

"""Unit tests for system_stats' parsers, on fake /proc and /sys files."""

import math
import os

from aero_offboard_checks import system_stats
from aero_offboard_checks.system_stats import (cpu_percent, find_jetson_gpu_load, read_cpu_mhz,
                                       read_cpu_times, read_jetson_gpu_percent,
                                       read_max_temperature, read_memory, SystemStatsSampler)


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write(text)


def test_cpu_percent_from_two_samples(tmp_path):
    stat = str(tmp_path / 'stat')
    # user nice system idle iowait irq softirq steal guest guest_nice
    write(stat, 'cpu  100 0 100 700 100 0 0 0 0 0\ncpu0 1 2 3 4\n')
    first = read_cpu_times(stat)
    write(stat, 'cpu  150 0 150 750 150 0 0 0 0 0\n')
    second = read_cpu_times(stat)
    assert first == (200, 1000)
    assert cpu_percent(first, second) == 50.0   # 100 busy of 200 jiffies
    assert math.isnan(cpu_percent(first, first))


def test_memory_uses_available_not_free(tmp_path):
    meminfo = str(tmp_path / 'meminfo')
    write(meminfo, 'MemTotal: 1000 kB\nMemFree: 100 kB\nMemAvailable: 750 kB\n')
    used, available_mb = read_memory(meminfo)
    assert used == 25.0
    assert abs(available_mb - 750 / 1024) < 1e-9


def test_hottest_zone_and_unreadable_zones_skipped(tmp_path):
    root = str(tmp_path)
    write(os.path.join(root, 'thermal_zone0', 'temp'), '45500\n')
    write(os.path.join(root, 'thermal_zone0', 'type'), 'cpu-thermal\n')
    write(os.path.join(root, 'thermal_zone1', 'temp'), '61000\n')
    write(os.path.join(root, 'thermal_zone1', 'type'), 'gpu-thermal\n')
    write(os.path.join(root, 'thermal_zone2', 'temp'), 'not a number\n')
    write(os.path.join(root, 'thermal_zone2', 'type'), 'broken\n')
    assert read_max_temperature(root) == (61.0, 'gpu-thermal')
    assert math.isnan(read_max_temperature(str(tmp_path / 'none'))[0])


def test_zone_returning_no_data_skipped(tmp_path, monkeypatch):
    # A Jetson zone whose read returns nothing: Python raises TypeError
    root = str(tmp_path)
    write(os.path.join(root, 'thermal_zone0', 'temp'), '45500\n')
    write(os.path.join(root, 'thermal_zone0', 'type'), 'cpu-thermal\n')
    write(os.path.join(root, 'thermal_zone1', 'temp'), '61000\n')
    write(os.path.join(root, 'thermal_zone1', 'type'), 'tj-thermal\n')
    real_open = open

    def flaky_open(path, *args, **kwargs):
        if path.endswith(os.path.join('thermal_zone1', 'temp')):
            raise TypeError("can't concat NoneType to bytes")
        return real_open(path, *args, **kwargs)

    monkeypatch.setattr(system_stats, 'open', flaky_open, raising=False)
    assert read_max_temperature(root) == (45.5, 'cpu-thermal')


def test_cpu_clocks_min_max(tmp_path):
    root = str(tmp_path)
    write(os.path.join(root, 'cpu0', 'cpufreq', 'scaling_cur_freq'), '1984000\n')
    write(os.path.join(root, 'cpu1', 'cpufreq', 'scaling_cur_freq'), '729600\n')
    assert read_cpu_mhz(root) == (729.6, 1984.0)
    assert all(math.isnan(x) for x in read_cpu_mhz(str(tmp_path / 'none')))


def test_jetson_gpu_load_is_tenths_of_a_percent(tmp_path):
    load = str(tmp_path / 'bus@0' / '17000000.gpu' / 'load')
    write(load, '355\n')
    assert find_jetson_gpu_load([str(tmp_path / 'bus@0' / '*.gpu' / 'load')]) == load
    assert read_jetson_gpu_percent(load) == 35.5
    assert find_jetson_gpu_load([str(tmp_path / 'missing')]) is None


def test_sampler_on_this_machine_fills_every_field():
    sampler = SystemStatsSampler()
    sampler.sample_once()
    sample = sampler.sample_once()   # CPU percent needs two readings
    assert set(sample) == {'cpu_percent', 'ram_used_percent', 'ram_available_mb',
                           'gpu_percent', 'max_temp_c', 'max_temp_zone',
                           'cpu_mhz_min', 'cpu_mhz_max'}
    assert 0.0 <= sample['cpu_percent'] <= 100.0
    assert sample['ram_available_mb'] > 0.0
