"""Disk writes of a running session on a thread of their own.

A write or an unlink can wait for the disk for hundreds of milliseconds. On the thread that
processes the scans the pose would stand still for as long.
"""

import queue
import threading


class DiskWriter:
    """Does calls one after another, in the order given. When ``limit`` of them wait, the next one
    waits too: a disk that is too slow for the session must not fill the memory."""

    def __init__(self, limit=32):
        self._calls = queue.Queue(limit)
        self._thread = None
        self._error = None

    def post(self, function, *args):
        """Queues a call. Raises what an earlier one raised."""
        self._check()
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()
        self._calls.put((function, args))

    def flush(self):
        """Waits until every queued call is done and ends the thread; a later call starts a new
        one. Raises what one of them raised."""
        if self._thread is not None:
            self._calls.put((None, ()))
            self._thread.join()
            self._thread = None
        self._check()

    def _check(self):
        if self._error is not None:
            error, self._error = self._error, None
            raise error

    def _run(self):
        while True:
            function, args = self._calls.get()
            try:
                if function is None:
                    return
                function(*args)
            except Exception as error:  # noqa: B902 (raised by the next post or flush)
                self._error = self._error or error
            # The arrays of a call that is done must not live until the next one.
            function = args = None
