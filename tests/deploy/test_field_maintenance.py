"""Exercise field commands with local fixtures. Never operate a real Docker daemon."""

import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
from unittest.mock import patch

import pytest

from deploy.migrate_release import migrate
from insight_capture.runtime.recording.storage import resolve_recording_root


ROOT = Path(__file__).resolve().parents[2]


def executable(path, body):
    path.write_text("#!/bin/bash\nset -eu\n" + body)
    path.chmod(0o755)


@pytest.fixture
def site(tmp_path, monkeypatch):
    for name in ("scripts", "bin", "deploy", "config"):
        (tmp_path / name).mkdir()
    for name in ("scripts/select_device.sh", "scripts/reboot_cameras.sh", "deploy/run_dashboard.sh",
                 "deploy/device_services.sh", "scripts/localize_egohalo_uq2168.sh"):
        shutil.copy(ROOT / name, tmp_path / name)
    config = tmp_path / "config"
    shutil.copytree(ROOT / "config/devices", config / "devices")
    for name in ("cameras.json", "runtime.json"):
        shutil.copy(config / "devices/jetson-nx" / name, config / name)
    (config / ".device").write_text("jetson-nx\n")
    monkeypatch.setenv("PATH", str(tmp_path / "bin") + ":" + os.environ["PATH"])
    monkeypatch.delenv("DASHBOARD_PORT", raising=False)
    monkeypatch.chdir(tmp_path)
    executable(tmp_path / "bin/docker", """
echo "$*" >> docker.log
case "$*" in
    "compose config --environment") echo DASHBOARD_PORT=8765 ;;
    "compose config --format json") echo '{"services":{"insight-dashboard":{"environment":{"DASHBOARD_PORT":"8899"}}}}' ;;
    "compose ps "*) echo insight-dashboard ;;
    "inspect "*) echo DASHBOARD_PORT=8899 ;;
    "compose up "*|"compose restart "*|"compose stop "*)
        if flock -n -s config/.capture-upgrade.lock true; then echo missing-lock >> unsafe; exit 1; fi
        if [[ "$*" == "compose up "* && -e fail-next ]]; then
            mv fail-next failed
            exit 42
        fi ;;
esac
""")
    executable(tmp_path / "bin/curl", """
echo "$*" >> curl.log
[[ "$*" == *:8899/* ]] || exit 2
echo '{"recording":false,"state":"idle"}'
""")
    return tmp_path


def run(*args):
    return subprocess.run(args, text=True, capture_output=True, timeout=10)


@pytest.mark.parametrize("args", [
    ("deploy/run_dashboard.sh",), ("scripts/reboot_cameras.sh",),
    ("scripts/select_device.sh", "jetson-nx-egohalo"), ("deploy/device_services.sh", "stop"),
])
def test_service_changes_respect_the_recorder_lock(site, args):
    with (site / "config/.capture-upgrade.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_SH)
        result = run(*args)
    assert result.returncode and "Capture start" in result.stderr
    assert not (site / "unsafe").exists()


def test_launcher_keeps_exclusion_through_restart_and_uses_configured_port(site):
    result = run("deploy/run_dashboard.sh")
    assert result.returncode == 0, result.stderr
    assert "compose restart insight-dashboard" in (site / "docker.log").read_text()
    assert not (site / "unsafe").exists()
    assert ":8899/mobile" in result.stdout


def test_switch_restores_config_and_services_on_failed_start(site):
    old = {path: path.read_bytes() for path in (site / "config").iterdir() if path.is_file()}
    (site / "fail-next").touch()
    result = run("scripts/select_device.sh", "jetson-nx-egohalo")
    assert result.returncode and (site / "failed").exists()
    assert all(path.read_bytes() == data for path, data in old.items())
    failed, restored, algorithms = [line for line in (site / "docker.log").read_text().splitlines()
                                    if line.startswith("compose up ")]
    assert "egohalo-stereo-rectifier" in failed
    assert restored == "compose up -d --no-deps insight-dashboard device-domain-relay"
    assert "insight3-global-localizer" in algorithms
    assert not (site / "unsafe").exists()


def test_switch_checks_destinations_before_stopping_services(site):
    runtime = site / "config/runtime.json"
    runtime.rename(site / "original.json")
    runtime.symlink_to(site / "original.json")
    result = run("scripts/select_device.sh", "jetson-nx-egohalo")
    assert result.returncode and "runtime.json" in result.stderr
    assert "compose stop" not in (site / "docker.log").read_text()


def test_no_start_cannot_change_an_installed_recording_in_progress(site):
    (site / "docker-compose.yml").touch()
    executable(site / "bin/curl", """echo '{"recording":true,"state":"recording"}'""")
    result = run("scripts/select_device.sh", "jetson-nx-egohalo", "--no-start")
    assert result.returncode and "recording or saving" in result.stderr
    assert (site / "config/.device").read_text().strip() == "jetson-nx"


def test_offline_selection_still_works_without_docker(site):
    result = run("scripts/select_device.sh", "jetson-nx-egohalo", "--no-start")
    assert result.returncode == 0, result.stderr
    assert (site / "config/.device").read_text().strip() == "jetson-nx-egohalo"
    assert not (site / "docker.log").exists()


@pytest.mark.parametrize("name", ["cameras.json", "runtime.json", "capture_tasks.json"])
def test_invalid_site_json_blocks_migration_before_any_file_is_changed(site, name):
    config = site / "config"
    (config / name).write_text('{"unreadable":')
    (site / ".env").write_text("ROS_DOMAIN_ID=20\n")
    originals = {path: path.read_bytes() for path in config.rglob("*") if path.is_file()}
    with pytest.raises(ValueError, match=name):
        migrate(site, ROOT / "config")
    assert {path: path.read_bytes() for path in config.rglob("*") if path.is_file()} == originals
    assert (site / ".env").read_text() == "ROS_DOMAIN_ID=20\n"


def test_migration_check_only_never_publishes_changes(site):
    plan = migrate(site, ROOT / "config", check=True)
    assert "config/capture_tasks.json" in plan["changed"]
    assert not (site / "config/capture_tasks.json").exists()
    assert plan["backup"] is None
    assert migrate(site, ROOT / "config")["changed"] == plan["changed"]


def test_usb_alias_and_device_number_work_across_the_container_boundary(site, monkeypatch):
    primary = site / "usb"
    primary.mkdir()
    device, alias = site / "device", site / "by-uuid"
    device.touch()
    alias.symlink_to(device)
    monkeypatch.setenv("INSIGHT_ROSBAG_REQUIRED_SOURCE", str(alias))
    monkeypatch.delenv("INSIGHT_ROSBAG_DEVICE_ID", raising=False)
    monkeypatch.delenv("INSIGHT_ROSBAG_FALLBACK_DIR", raising=False)
    with patch("insight_capture.runtime.recording.storage.subprocess.run") as findmnt:
        findmnt.return_value.stdout = f"{device}[/rosbags]\n"
        assert resolve_recording_root(primary, site)[0] == primary
        monkeypatch.setenv("INSIGHT_ROSBAG_DEVICE_ID", "?")
        monkeypatch.setenv("INSIGHT_ROSBAG_REQUIRED_SOURCE", str(device))
        assert not resolve_recording_root(primary, site)[1]["using_fallback"]
        findmnt.return_value.stdout = f"{site}/other[/rosbags]\n"
        assert resolve_recording_root(primary, site)[1]["using_fallback"]
        monkeypatch.setenv("INSIGHT_ROSBAG_REQUIRED_SOURCE", str(alias))
        alias.unlink()
        monkeypatch.setenv("INSIGHT_ROSBAG_DEVICE_ID", str(primary.stat().st_dev))
        assert resolve_recording_root(primary, site)[0] == primary
        monkeypatch.setenv("INSIGHT_ROSBAG_DEVICE_ID", str(primary.stat().st_dev + 1))
        assert resolve_recording_root(primary, site)[1]["using_fallback"]


@pytest.mark.parametrize("checkout", [False, True])
def test_offline_localization_imports_from_full_package(site, checkout):
    package = site / "insight_capture"
    package.mkdir()
    (package / "__init__.py").touch()
    if checkout:
        (site / "pyproject.toml").touch()
        (package / "postprocess/bags").mkdir(parents=True)
        (package / "postprocess/bags/egohalo_uq2168.py").touch()
    for name in ("metadata.yaml", "time_alignment.json", "calib.json"):
        (site / name).touch()
    executable(site / "bin/docker", """
case "$1" in
    ps|inspect) echo fake ;;
    cp) touch "$3" ;;
    run)
        if [[ "$3" == -d ]]; then
            for arg in "$@"; do
                if [[ "$arg" == *:/run/trial ]]; then
                    python3 -c 'import socket,sys; socket.socket(socket.AF_UNIX).bind(sys.argv[1])' "${arg%:/run/trial}/map.sock"
                fi
            done
            echo mapper
        else
            python3 -c 'import json,sys; print(json.dumps(sys.argv[1:]))' "$@" > args.json
        fi ;;
esac
""")
    result = run("scripts/localize_egohalo_uq2168.sh", ".", "report.json", "calib.json", "calib.json")
    assert result.returncode == 0, result.stderr
    args = json.loads((site / "args.json").read_text())
    assert args[args.index("--workdir") + 1] == "/workspaces/insight_capture"
    assert (f"{site}:/workspaces/insight_capture:ro" in args) is checkout
    assert not any("/source" in arg for arg in args)


@pytest.mark.parametrize("server", [[], ["--server", "http://example.test:9000"], ["--server=http://example.test:9000"]])
def test_desktop_launcher_uses_site_port_and_preserves_explicit_server(site, monkeypatch, server):
    build = site / "qt"
    (build / "runtime/usr/lib/aarch64-linux-gnu").mkdir(parents=True)
    executable(build / "insight-native", """printf '%s\\n' "$@" """)
    monkeypatch.setenv("INSIGHT_NATIVE_BUILD_DIR", str(build))
    monkeypatch.setenv("DASHBOARD_PORT", "8899")
    result = run(str(ROOT / "native_dashboard/run.sh"), *server)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == (server or ["--fps", "30", "--fullscreen", "--server", "http://127.0.0.1:8899"])


@pytest.mark.parametrize("entry", [
    ("deploy/device_services.sh", "start"),
    ("deploy/run_dashboard.sh",),
    ("scripts/select_device.sh", "jetson-nx-egohalo-insight1"),
])
def test_localization_failure_does_not_rollback_working_capture(site, entry):
    docker = site / "bin/docker"
    docker.write_text(docker.read_text().replace('case "$*" in', '''
if [[ "$*" == "compose up "* && "$*" == *superglue-inference* ]]; then exit 47; fi
case "$*" in'''))
    result = run(*entry)
    assert result.returncode == 0, result.stderr
    assert "localization unavailable" in result.stderr
    capture, algorithms = [line for line in (site / "docker.log").read_text().splitlines()
                           if line.startswith("compose up ")]
    assert capture.startswith("compose up -d --no-deps insight-dashboard device-domain-relay")
    assert "superglue" not in capture and "insight-dashboard" not in algorithms
    assert "/healthz" in (site / "curl.log").read_text()
    if entry[0] == "scripts/select_device.sh":
        assert (site / "config/.device").read_text().strip() == entry[1]
    with (site / "config/.capture-upgrade.lock").open() as lock:
        fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)


@pytest.mark.parametrize("compose", ["docker-compose.yml", "deploy/docker-compose.yml"])
def test_capture_has_no_algorithm_startup_dependency(compose):
    import yaml
    services = yaml.safe_load((ROOT / compose).read_text())["services"]
    assert not services["insight-dashboard"].get("depends_on")
    assert "/healthz" in services["insight-dashboard"]["healthcheck"]["test"][-1]
    deps = services["insight3-global-localizer"]["depends_on"]
    assert deps["superglue-inference"]["condition"] == "service_started"
    assert deps["insight9-sparse-mapper"]["condition"] == "service_healthy"
    probe = services["insight9-sparse-mapper"]["healthcheck"]["test"]
    assert probe[-1] == "/proc/net/unix"
    for flags, code in [("00010000 0001 01", 0), ("00000000 0001 03", 1)]:
        line = f"0000: 00000002 00000000 {flags} 42 /run/looper/mapping.sock\n"
        assert subprocess.run([*probe[1:3], probe[3].replace("$$", "$")], input=line, text=True).returncode == code
