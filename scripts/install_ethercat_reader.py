#!/usr/bin/env python3
"""Install the fixed enp1s0 inventory command for the ti5 bench (Ubuntu x86-64, Python 3.12)."""
import argparse
import fcntl
import hashlib
import io
import os
from pathlib import Path
import stat
import subprocess
import tempfile
import zipfile


LIB = Path("/usr/local/lib/ti5-ec-info")
COMMAND = Path("/usr/local/sbin/ti5-ec-info")
RULE = Path("/etc/sudoers.d/ti5-ec-info")
LOCK = "/run/ti5-ec-info.lock"
WHEEL_SHA256 = "9361224159d707fd0bd0eda05c7d3c8a8442dce0bf16ab25d3e0df2ac42f7c07"
PACKAGE_FILES = {
    "pysoem/__init__.py": "pysoem/__init__.py",
    "pysoem/pysoem.cpython-312-x86_64-linux-gnu.so": "pysoem/pysoem.cpython-312-x86_64-linux-gnu.so",
    "pysoem-1.1.13.dist-info/licenses/LICENSE": "LICENSE-pysoem",
}
SUDOERS = b'ti5 ALL=(root) NOPASSWD: NOSETENV: /usr/local/sbin/ti5-ec-info ""\n'
# SOEM needs NET_ADMIN for SIOCSIFFLAGS in master.open(). The fixed reader
# drops UID, GID, groups and capabilities before initializing the mailbox.
LAUNCHER = b"""#!/bin/sh
set -eu
[ "$#" -eq 0 ] || exit 64
cd /
exec </dev/null
exec /usr/bin/flock --nonblock --close /run/ti5-ec-info.lock \\
    /usr/bin/setpriv --bounding-set=-all,+net_raw,+net_admin,+setuid,+setgid \\
    --inh-caps=-all --ambient-caps=-all \\
    --no-new-privs --reset-env \\
    /usr/bin/python3.12 -EsBS /usr/local/lib/ti5-ec-info/read_ethercat_info.py --drop-privileges enp1s0
"""


def private_install_dir(path):
    path.mkdir(mode=0o755, exist_ok=True)
    info = path.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
        raise RuntimeError(f"Expected root-owned, non-writable directory: {path}")


def publish(path, data, mode, check=None):
    # A leading dot keeps sudo from including an incomplete candidate rule.
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".ti5-ec-", delete=False) as file:
        staged = Path(file.name)
    try:
        staged.write_bytes(data)
        staged.chmod(mode)
        if check:
            subprocess.run([*check, str(staged)], check=True)
        os.replace(staged, path)
    finally:
        staged.unlink(missing_ok=True)


def package_files(wheel_path):
    wheel = wheel_path.read_bytes()
    if hashlib.sha256(wheel).hexdigest() != WHEEL_SHA256:
        raise ValueError("Expected the official PySOEM 1.1.13 CPython 3.12 manylinux x86-64 wheel")
    with zipfile.ZipFile(io.BytesIO(wheel)) as archive:
        return {name: archive.read(member) for member, name in PACKAGE_FILES.items()}


def install(wheel_path):
    if os.geteuid() != 0:
        raise SystemExit("One-time installation needs sudo.")
    os.umask(0o022)
    files = package_files(wheel_path)
    here = Path(__file__).resolve().parent
    for name in ("read_ethercat_info.py", "detect_ethercat.py"):
        files[name] = (here / name).read_bytes()
    for binary in ("/usr/bin/python3.12", "/usr/bin/setpriv", "/usr/bin/flock", "/usr/sbin/visudo"):
        if not os.access(binary, os.X_OK):
            raise RuntimeError(f"Required system program missing: {binary}")
    with open(LOCK, "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        private_install_dir(LIB)
        private_install_dir(LIB / "pysoem")
        for name, data in files.items():
            publish(LIB / name, data, 0o644)
        publish(COMMAND, LAUNCHER, 0o755)
        publish(RULE, SUDOERS, 0o440, check=["/usr/sbin/visudo", "-cf"])
    print("Installed. Read with: sudo -n /usr/local/sbin/ti5-ec-info")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wheel", type=Path)
    install(parser.parse_args().wheel)
