# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""One thread that owns the mapping session, and what it gets: all in their order."""

from concurrent.futures import Future
import queue
import threading


class ImuBatches:
    """
    Hold IMU messages until the session needs them, and send them on together.

    The session needs them for the next scan only. Waking its thread for each of 200 messages a
    second costs more CPU time than using them. While a scan waits to be registered, messages
    pass at once: they may be the ones it waits for.
    """

    def __init__(self, send, limit=100):
        """``send(messages)`` gets them in their order; at most ``limit`` are held."""
        self._send = send
        self._limit = limit
        self._held = []
        self._received = self._registered = 0

    def add(self, message):
        """Take one message."""
        self._held.append(message)
        if self._received > self._registered or len(self._held) >= self._limit:
            self.send()

    def scan(self, time_ns):
        """Send what is held: a scan with this header time follows."""
        self.send()
        # A scan can begin before the last one ended: it is waiting all the same.
        self._received = max(time_ns, self._registered + 1)

    def registered(self, time_ns):
        """Note the time of the odometry's last output (from any thread)."""
        self._registered = time_ns

    def send(self):
        """Send what is held."""
        if self._held:
            held, self._held = self._held, []
            self._send(held)


class Worker:
    """
    Call functions one after another on a thread of its own.

    The session is not thread-safe, and a scan must not wait in a ROS callback. Sensor data is
    dropped, oldest first, when more than ``limit`` scans are waiting; requests never are.
    """

    def __init__(self, on_error, limit=50):
        """Start the thread; ``on_error(exception)`` gets what a function raises."""
        self._queue = queue.Queue()
        self._on_error = on_error
        self._limit = limit
        self._scans = 0
        self._skip = 0
        self._lock = threading.Lock()
        self.dropped_scans = 0
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def post(self, function, *args):
        """Queue a call whose result nobody waits for; ``on_error`` gets what it raises."""
        self._queue.put((False, function, args, None))

    def scan(self, function, *args):
        """Queue a scan; when too many wait, the oldest waiting one is dropped instead."""
        with self._lock:
            self._scans += 1
            if self._scans - self._skip > self._limit:
                self._skip += 1
        self._queue.put((True, function, args, None))

    def request(self, function, *args):
        """Queue a call and return the concurrent.futures.Future of its result."""
        future = Future()
        self._queue.put((False, function, args, future))
        return future

    def _run(self):
        while True:
            is_scan, function, args, future = self._queue.get()
            if is_scan:
                with self._lock:
                    self._scans -= 1
                    drop = self._skip > 0
                    self._skip -= int(drop)
                    self.dropped_scans += int(drop)
                if drop:
                    continue
            try:
                value = function(*args)
            except Exception as error:  # noqa: B902 (reported to the caller or the log)
                if future is not None:
                    future.set_exception(error)
                else:
                    self._on_error(error)
                continue
            if future is not None:
                future.set_result(value)
