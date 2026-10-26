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
Check whether this machine's clock is in sync with the lab time server.

Same test as the homebrew container's entrypoint
(homebrew_docker/docker/ros_entrypoint.sh, docs/TIME_SYNC.md):

1. the kernel reports the clock synchronized (adjtimex state is not
   TIME_ERROR; chrony maintains this), and
2. the time server answers an NTP query and this clock is within
   ``max_offset_ms`` of it, counting the worst case given the network
   delay (|offset| + delay / 2).

The kernel flag alone is not enough: on homebrew05 it reported
"synchronized" while the clock was still 83 ms off the server.
"""

import ctypes
import socket
import struct
import time
from typing import Tuple

_NTP_EPOCH_OFFSET_S = 2208988800  # 1900-01-01 to 1970-01-01
_TIME_ERROR = 5  # adjtimex return value: clock not synchronized (man 2 adjtimex)


def kernel_clock_synchronized() -> Tuple[bool, str]:
    """Read the kernel's clock state (read-only adjtimex, no privileges)."""
    # struct timex with modes = 0 only reads; 256 bytes covers its size.
    state = ctypes.CDLL(None, use_errno=True).adjtimex(ctypes.create_string_buffer(256))
    if state < 0 or state == _TIME_ERROR:
        return False, f'kernel clock not synchronized (adjtimex state {state})'
    return True, 'kernel clock synchronized'


def _to_ntp(t: float) -> bytes:
    return struct.pack('!II', int(t) + _NTP_EPOCH_OFFSET_S, int((t % 1.0) * 2**32))


def _from_ntp(b: bytes) -> float:
    seconds, fraction = struct.unpack('!II', b)
    return seconds - _NTP_EPOCH_OFFSET_S + fraction / 2**32


def offset_to_server(server: str, timeout_s: float = 1.0) -> Tuple[float, float, int]:
    """
    Query ``server`` once over NTP.

    Returns (offset_ms, delay_ms, server_stratum); offset is server minus
    this clock. Raises OSError on no reply and ValueError on an unusable one.
    """
    request = bytearray(48)
    request[0] = 0x23  # NTP version 4, client mode
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout_s)
        t0 = time.time()
        transmit = _to_ntp(t0)
        request[40:48] = transmit
        sock.sendto(request, (server, 123))
        reply, _ = sock.recvfrom(512)
        t3 = time.time()
    # Server mode, leap indicator not "alarm", stratum 1-15, our request echoed
    if (len(reply) < 48 or reply[0] & 7 != 4 or reply[0] >> 6 == 3
            or not 1 <= reply[1] <= 15 or reply[24:32] != transmit):
        raise ValueError(f'unusable NTP reply from {server} '
                         f'(header 0x{reply[0]:02x}, stratum {reply[1]})')
    t1, t2 = _from_ntp(reply[32:40]), _from_ntp(reply[40:48])
    offset_ms = ((t1 - t0) + (t2 - t3)) / 2.0 * 1e3
    delay_ms = ((t3 - t0) - (t2 - t1)) * 1e3
    return offset_ms, delay_ms, reply[1]


def clock_in_sync(server: str, max_offset_ms: float) -> Tuple[bool, str]:
    """Both tests from the module docstring; never raises."""
    ok, detail = kernel_clock_synchronized()
    if not ok:
        return False, detail
    try:
        offset_ms, delay_ms, stratum = offset_to_server(server)
    except (OSError, ValueError) as e:
        return False, f'no usable NTP reply from {server}: {e}'
    detail = (f'offset to {server} {offset_ms:+.2f} ms, delay {delay_ms:.2f} ms, '
              f'server stratum {stratum} (limit {max_offset_ms:.0f} ms)')
    # The true offset lies within offset +/- delay/2
    return abs(offset_ms) + delay_ms / 2.0 <= max_offset_ms, detail
