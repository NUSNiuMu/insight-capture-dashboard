"""Exercise the packaged host installer with no access to host package or service tools."""
from pathlib import Path
import shutil
import subprocess
import sys

import pytest


OFFLINE = Path(__file__).resolve().parents[2] / "deploy/offline"
CE = "docker-ce docker-ce-cli containerd.io"


def prepare(root, engine="docker.io", compose="ready", removal="systemd-timesyncd", failure=""):
    script = root / "prepare_host.sh"
    script.write_text((OFFLINE / script.name).read_text().replace("$EUID", "0"))
    shutil.copy(OFFLINE / "HOST_PACKAGES", root)
    (root / "setup.sh").touch()
    (root / "deploy").mkdir()
    (root / "deploy/select_iptables_backend.sh").touch()
    for name in ("bash", "dirname", "mktemp", "mkdir", "awk", "rm"):
        (root / name).symlink_to(shutil.which(name))
    (root / "python3").symlink_to(sys.executable)
    shim = root / "shim"
    shim.write_text(r'''#!/bin/bash
case "${0##*/} $*" in
    "uname -m") echo aarch64 ;;
    "uname -r") echo 5.15.148-tegra ;;
    "dpkg-query "*)
        case "${!#}" in
            nvidia-l4t-*) [[ $2 == *Status* ]] && printf 'installed:'; echo 36.4 ;;
            docker.io|docker-ce|docker-ce-cli|containerd.io|docker-compose-plugin|docker-compose-v2)
                [[ " $ENGINE " == *" ${!#} "* ]] || exit 1
                echo installed ;;
            chrony) exit 1 ;;
            *) echo installed ;;
        esac ;;
    "docker --version") [[ $FAILURE != cli && -n $ENGINE ]] ;;
    "docker compose version") [[ $COMPOSE != missing ]] ;;
    "docker compose config --help") echo --format; [[ $COMPOSE == old ]] || echo --environment ;;
    "apt-get "*' update') ;;
    "apt-get "*' -s '*) echo "Remv $REMOVAL" ;;
    "apt-get "*' --download-only '*) ;;
    "apt-get "*' install '*) args="$*"; echo "${args##* install }" >> installed ;;
    "gst-inspect-1.0 "*) ;;
    "systemctl enable --now docker.service") echo enabled > daemon ;;
    "docker info "*) [[ -f daemon && $FAILURE != daemon ]] || exit 1; echo '{"nvidia": {}}' ;;
    "nproc ") echo 8 ;;
    *) echo "Unexpected: $0 $*" >&2; exit 99 ;;
esac
''')
    shim.chmod(0o755)
    for name in ("uname", "dpkg-query", "docker", "apt-get", "gst-inspect-1.0", "systemctl", "nproc"):
        (root / name).symlink_to(shim)
    return subprocess.run(
        ["/bin/bash", script, root / "target"], cwd=root, timeout=10,
        env=dict(PATH=str(root), TMPDIR=str(root), ENGINE=engine, COMPOSE=compose,
                 REMOVAL=removal, FAILURE=failure), capture_output=True, text=True,
    )


@pytest.mark.parametrize("engine, compose, expected", [
    ("docker.io", "ready", "chrony"),
    ("docker.io docker-compose-v2", "ready", "chrony"),
    ("docker.io", "missing", "docker-compose-plugin chrony"),
    ("", "missing", CE + " docker-compose-plugin chrony"),
    (CE + " docker-compose-plugin", "ready", "chrony"),
    (CE, "missing", "docker-compose-plugin chrony"),
])
def test_offline_dependencies(tmp_path, engine, compose, expected):
    result = prepare(tmp_path, engine, compose)
    assert result.returncode == 0, result.stdout + result.stderr
    assert (tmp_path / "installed").read_text().splitlines() == [expected]
    assert (tmp_path / "HOST_PACKAGES").read_bytes() == (OFFLINE / "HOST_PACKAGES").read_bytes()


@pytest.mark.parametrize("options, message", [
    (dict(failure="cli"), "docker.io"),
    (dict(compose="old"), "--environment"),
    (dict(engine="docker.io docker-compose-plugin", compose="missing"), "docker compose version"),
    (dict(engine="docker.io docker-compose-v2", compose="missing"), "docker compose version"),
    (dict(removal="runc:arm64"), "runc:arm64"),
])
def test_unsafe_plan_stops_before_install(tmp_path, options, message):
    result = prepare(tmp_path, **options)
    assert result.returncode == 1 and message in result.stderr
    assert not (tmp_path / "installed").exists()
    assert not (tmp_path / "daemon").exists()


def test_unreachable_daemon_does_not_trigger_runtime_reconfiguration(tmp_path):
    result = prepare(tmp_path, failure="daemon")
    assert result.returncode == 1 and "sudo docker info" in result.stderr
