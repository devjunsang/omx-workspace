"""ACT worker for running policy inference in an isolated local process."""
import argparse
from contextlib import contextmanager, redirect_stdout
import io
import json
from pathlib import Path
import struct
import subprocess
import sys

import numpy as np

from .policy import ActPolicy


def _read_line(stream):
    line = stream.readline()
    if not line:
        raise RuntimeError('ACT worker exited without a response')
    return json.loads(line)


def _write_line(stream, message):
    stream.write(json.dumps(message, allow_nan=False).encode() + b'\n')
    stream.flush()


class WorkerPolicy:
    """Use the same policy API over a subprocess's standard streams."""

    def __init__(self, process):
        self.process = process
        self.cameras = _read_line(process.stdout)['cameras']

    def action(self, state, images):
        """Send one local rendered observation and receive joint targets."""
        payload = io.BytesIO()
        np.savez(payload, state=np.asarray(state),
                 **{key: images[key] for key in self.cameras})
        data = payload.getbuffer()
        self.process.stdin.write(struct.pack('!I', len(data)))
        self.process.stdin.write(data)
        self.process.stdin.flush()
        return np.asarray(_read_line(self.process.stdout)['action_rad'], float)


@contextmanager
def start_worker(command_file):
    """Start an explicitly supplied argv without invoking a shell."""
    argv = json.loads(Path(command_file).read_text())
    if (not isinstance(argv, list) or not argv
            or any(not isinstance(value, str) or not value for value in argv)):
        raise ValueError('Worker command must be a nonempty JSON argv array')
    with subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as process:
        try:
            yield WorkerPolicy(process)
        finally:
            process.stdin.close()
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def main():
    """Serve length-prefixed NumPy observation packets on standard input."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkpoint')
    parser.add_argument('--device', default='cpu')
    args = parser.parse_args()
    source, sink = sys.stdin.buffer, sys.stdout.buffer
    with redirect_stdout(sys.stderr):
        policy = ActPolicy(args.checkpoint, args.device)
    _write_line(sink, {'cameras': policy.cameras})
    while prefix := source.read(4):
        if len(prefix) != 4:
            raise ValueError('Incomplete ACT observation packet header')
        size = struct.unpack('!I', prefix)[0]
        limit = sum(int(np.prod(shape)) for shape in policy.cameras.values()) + 65536
        if size > limit:
            raise ValueError('ACT observation packet exceeds the expected size')
        payload = source.read(size)
        if len(payload) != size:
            raise ValueError('Incomplete ACT observation packet')
        with np.load(io.BytesIO(payload), allow_pickle=False) as request:
            images = {key: request[key] for key in policy.cameras}
            with redirect_stdout(sys.stderr):
                action = policy.action(request['state'], images)
        _write_line(sink, {'action_rad': action.tolist()})


if __name__ == '__main__':
    main()
