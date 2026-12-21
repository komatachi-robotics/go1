"""Install one verified file on Linux. Read the payload from stdin."""
import hashlib
import os
from pathlib import Path
import sys
import tempfile


def install(path, data, digest, mode=0o600):
    if not data or hashlib.sha256(data).hexdigest() != digest:
        raise ValueError('empty or incomplete transfer')
    parent = str(path.parent)
    fd, name = tempfile.mkstemp(dir=parent)
    try:
        with os.fdopen(fd, 'wb') as f:
            os.fchmod(fd, mode)
            f.write(data)
            f.flush()
            os.fsync(fd)
        if hashlib.sha256(Path(name).read_bytes()).hexdigest() != digest:
            raise OSError('staged content mismatch')
        os.replace(name, str(path))
        directory = os.open(parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    finally:
        if os.path.exists(name):
            os.unlink(name)


if __name__ == '__main__':
    install(Path(sys.argv[1]), sys.stdin.buffer.read(), sys.argv[2])
