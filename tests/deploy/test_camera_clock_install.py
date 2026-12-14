"""Exercise the camera's offline preflight without changing any host service."""

import os
from pathlib import Path
import subprocess

import pytest


@pytest.mark.parametrize("broken", ["chronyd", "chronyc", "ldd", ""])
def test_camera_clock_libraries_checked_before_network_and_services(tmp_path, broken):
    bundle = Path(__file__).resolve().parents[2] / "deploy/camera-clock"
    script = (bundle / "install.sh").read_text()
    preflight, first_write, _ = script.partition('python3 "$here/usb_network.py" --apply')
    assert first_write and "systemctl" not in preflight
    preflight = preflight.replace("$EUID", "0")
    shim = '''
uname() { echo aarch64; }
pgrep() { return 1; }
ldd() {
    echo "${1##*/}" >> "$TMPDIR/checked"
    if [[ "$BROKEN" == ldd ]]; then return 1; fi
    if [[ "$BROKEN" == "${1##*/}" ]]; then echo 'libexample.so => not found'; fi
}
'''
    # Extract the actual ARM64 deb into the temporary directory. No binary runs.
    driver = tmp_path / "test.sh"
    driver.write_text(shim + preflight.replace(
        'here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)', 'here="$BUNDLE"'))
    result = subprocess.run(["bash", str(driver)], capture_output=True, text=True,
                            env={**os.environ, "TMPDIR": str(tmp_path), "BROKEN": broken, "BUNDLE": str(bundle)})
    assert result.returncode == int(bool(broken)), result.stderr
    assert (tmp_path / "checked").read_text().splitlines() == (
        ["chronyd"] if broken in ("ldd", "chronyd") else ["chronyd", "chronyc"])
    if broken in ("chronyd", "chronyc"):
        assert broken in result.stderr and "libexample.so" in result.stderr
