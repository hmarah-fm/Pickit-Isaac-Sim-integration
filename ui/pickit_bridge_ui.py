#!/usr/bin/env python3
"""Local web dashboard for the Pickit simulated-camera bridge."""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit


SCRIPT_DIR = Path(__file__).resolve().parent
PICKIT_REPO = SCRIPT_DIR.parent
BRIDGE_SCRIPT = Path(
    os.environ.get(
        "PICKIT_BRIDGE_SCRIPT",
        str(PICKIT_REPO / "scripts" / "pickit_bridge.sh"),
    )
).resolve()
PAGE_FILE = SCRIPT_DIR / "pickit_bridge_ui.html"

CONTAINERS = {
    "publisher": "ros2_pcd_publisher",
    "zenoh": "zenoh_bridge_connector",
}
TOPIC_PROBES = {
    "input_pointcloud": ("/ZividCamera/pointcloud", "header.stamp"),
    "input_rgb": ("/ZividCamera/rgb", "header.stamp"),
    "input_camera_info": ("/ZividCamera/camera_info", "header.stamp"),
    "output_pointcloud": (
        "/simulated_camera/depth_registered/points_3d_rectified",
        "header.stamp",
    ),
    "output_camera_info": (
        "/simulated_camera/depth_registered/camera_info",
        "header.stamp",
    ),
    "camera_registration": ("/pickit/camera_registrations", None),
}
STALE_AFTER_SECONDS = 30.0
TOPIC_PROBE_TIMEOUT_SECONDS = 8.0
REFRESH_RATES_SECONDS = (5, 10, 15, 30, 60)
ANSI_ESCAPE = re.compile(r"\x1B(?:[@-Z\\-_]|\[[0-?]*[ -/]*[@-~])")
CONTROL_CHARACTER = re.compile(r"[\x00-\x08\x0b-\x1a\x1c-\x1f\x7f]")
HZ_VALUE = re.compile(r"average rate:\s*([0-9]+(?:\.[0-9]+)?)", re.IGNORECASE)
PARAM_DOUBLE_VALUE = re.compile(
    r"(?:Double|Integer) value is:\s*([0-9]+(?:\.[0-9]+)?)",
    re.IGNORECASE,
)


def _clean_log(text: str) -> str:
    clean = ANSI_ESCAPE.sub("", text).replace("\r\n", "\n").replace("\r", "\n")
    return CONTROL_CHARACTER.sub("", clean)


def analyze_zenoh_log(text: str) -> dict:
    """Summarize expected policy denials separately from transport failures."""
    clean = _clean_log(text)
    expected_policy = []
    problems = []
    for line in clean.splitlines():
        if "Denied per config" in line:
            if "/_ros2cli_" in line:
                expected_policy.append(
                    "Temporary ros2 CLI node ignored by the Zenoh allow-list."
                )
            elif "/ZividCamera/" in line and "Subscriber" in line:
                expected_policy.append(
                    "Local camera input subscriber ignored by Zenoh; only "
                    "converted output publishers are forwarded."
                )
            else:
                expected_policy.append(line)
        elif any(
            marker in line.lower()
            for marker in ("error", "failed", "congestion", "connection refused")
        ):
            problems.append(line)
    return {
        "policy_denials": len(expected_policy),
        "policy_message": (
            "Expected policy filtering; these records are not Zenoh transport errors. "
            + " ".join(dict.fromkeys(expected_policy))
            if expected_policy
            else "No policy denials in the captured log window."
        ),
        "problem_count": len(problems),
        "recent_problems": problems[-5:],
    }


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _read_env_file(path: Path, key: str, default: str) -> str:
    """Read a single KEY=value entry without evaluating shell syntax."""
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError:
        return default
    for line in lines:
        candidate = line.strip()
        if not candidate or candidate.startswith("#") or "=" not in candidate:
            continue
        name, value = candidate.split("=", 1)
        if name.strip() == key:
            return value.strip().strip("\"'")
    return default


def _topic_state(
    last_seen: float | None,
    now: float,
    error: str | None,
    stale_after: float = STALE_AFTER_SECONDS,
) -> dict:
    age = None if last_seen is None else max(0.0, now - last_seen)
    if error is None and age is not None and age <= stale_after:
        state = "healthy"
    elif last_seen is None:
        state = "waiting"
    else:
        state = "stale"
    return {
        "state": state,
        "age_seconds": None if age is None else round(age, 1),
        "last_seen_at": (
            None
            if last_seen is None
            else datetime.fromtimestamp(last_seen, timezone.utc).isoformat(timespec="seconds")
        ),
        "error": error if state != "healthy" else None,
    }


class BridgeDashboard:
    """Collect bridge status and run a small, fixed set of operator actions."""

    def __init__(self, refresh_seconds: float = 5.0):
        self.refresh_seconds = refresh_seconds
        self.ros_domain_id = os.environ.get(
            "ROS_DOMAIN_ID",
            _read_env_file(
                PICKIT_REPO / ".env",
                "ROS_DOMAIN_ID",
                _read_env_file(PICKIT_REPO / ".env.example", "ROS_DOMAIN_ID", "0"),
            ),
        )
        self.pickit_ip = os.environ.get(
            "PICKIT_ROS2_IP",
            _read_env_file(
                PICKIT_REPO / ".env",
                "PICKIT_ROS2_IP",
                _read_env_file(
                    PICKIT_REPO / ".env.example",
                    "PICKIT_ROS2_IP",
                    "192.168.66.1",
                ),
            ),
        )
        self.zenoh_port = int(
            os.environ.get(
                "PICKIT_ZENOH_PORT",
                _read_env_file(
                    PICKIT_REPO / ".env",
                    "PICKIT_ZENOH_PORT",
                    _read_env_file(
                        PICKIT_REPO / ".env.example", "PICKIT_ZENOH_PORT", "7447"
                    ),
                ),
            )
        )
        self._lock = threading.RLock()
        self._action_lock = threading.Lock()
        self._last_seen: dict[str, float] = {}
        self._topic_rates: dict[str, float] = {}
        self._topic_rate_sources: dict[str, str] = {}
        self._topic_errors: dict[str, str] = {}
        self._containers = {
            key: {"name": name, "state": "checking", "restarts": None, "error": None}
            for key, name in CONTAINERS.items()
        }
        self._endpoint = {"host": self.pickit_ip, "port": self.zenoh_port, "state": "checking"}
        self._updated_at: str | None = None
        self._refresh_error: str | None = None
        self._stop_event = threading.Event()
        self._refresh_requested = threading.Event()
        self._worker = threading.Thread(target=self._refresh_loop, daemon=True)
        self._worker.start()

    @staticmethod
    def _run(args: list[str], timeout: float = 20.0) -> subprocess.CompletedProcess:
        return subprocess.run(
            args,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )

    def close(self) -> None:
        self._stop_event.set()
        self._worker.join(timeout=1.0)

    def _refresh_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                self.refresh_status()
            except Exception as exc:  # Keep the dashboard available and expose refresh errors.
                with self._lock:
                    self._refresh_error = str(exc)
                    self._updated_at = _utc_now()
            with self._lock:
                refresh_seconds = self.refresh_seconds
            self._refresh_requested.wait(refresh_seconds)
            self._refresh_requested.clear()

    def request_refresh(self) -> None:
        self._refresh_requested.set()

    def set_refresh_seconds(self, refresh_seconds: object) -> dict:
        if (
            isinstance(refresh_seconds, bool)
            or not isinstance(refresh_seconds, (int, float))
            or int(refresh_seconds) not in REFRESH_RATES_SECONDS
            or refresh_seconds != int(refresh_seconds)
        ):
            allowed = ", ".join(str(rate) for rate in REFRESH_RATES_SECONDS)
            raise ValueError(f"Refresh rate must be one of: {allowed} seconds.")
        with self._lock:
            self.refresh_seconds = float(refresh_seconds)
        self.request_refresh()
        return {"ok": True, "refresh_seconds": int(refresh_seconds)}

    def _inspect_containers(self) -> None:
        names = list(CONTAINERS.values())
        result = self._run(
            [
                "docker",
                "inspect",
                "--format",
                "{{.Name}}|{{.State.Status}}|{{.RestartCount}}",
                *names,
            ],
            timeout=5.0,
        )
        if result.returncode != 0:
            detail = (result.stderr or result.stdout).strip() or "Docker inspect failed."
            with self._lock:
                for container in self._containers.values():
                    container.update(state="unavailable", error=detail)
            return

        found = {}
        for line in result.stdout.splitlines():
            parts = line.strip().lstrip("/").split("|")
            if len(parts) != 3:
                continue
            name, state, restarts = parts
            found[name] = {
                "name": name,
                "state": state,
                "restarts": int(restarts),
                "error": None,
            }
        with self._lock:
            for key, name in CONTAINERS.items():
                self._containers[key] = found.get(
                    name,
                    {"name": name, "state": "missing", "restarts": None, "error": None},
                )

    def _probe_topic(self, key: str, topic: str, _field: str | None) -> None:
        source = (
            "source /opt/ros/jazzy/setup.bash && "
            "source /ros2_ws/install/setup.bash && "
        )
        if key == "camera_registration":
            probe = (
                f"ros2 topic echo {topic} --qos-reliability reliable "
                "--qos-durability transient_local --once >/dev/null && "
                "ros2 param get /zivid_to_simulated_camera "
                "registration_publish_hz"
            )
        else:
            probe = (
                "timeout --signal=INT "
                f"--kill-after=1s {TOPIC_PROBE_TIMEOUT_SECONDS:g}s "
                f"ros2 topic hz --window 2 --wall-time {topic}"
            )
        command = [
            "docker",
            "exec",
            CONTAINERS["publisher"],
            "bash",
            "-lc",
            source + probe,
        ]
        try:
            result = self._run(command, timeout=TOPIC_PROBE_TIMEOUT_SECONDS + 2.0)
        except subprocess.TimeoutExpired:
            result = None
            detail = "No rate sample received before the probe timed out."
        else:
            detail = (
                _clean_log((result.stderr or result.stdout or "")).strip()
                or "No rate sample received during the probe."
            )

        with self._lock:
            output = "" if result is None else _clean_log(
                result.stdout + result.stderr
            )
            match = HZ_VALUE.search(output)
            rate_source = "measured"
            if match is None and key == "camera_registration":
                match = PARAM_DOUBLE_VALUE.search(output)
                rate_source = "configured"
            if match is not None:
                self._last_seen[key] = time.time()
                self._topic_rates[key] = float(match.group(1))
                self._topic_rate_sources[key] = rate_source
                self._topic_errors.pop(key, None)
            else:
                self._topic_errors[key] = detail[-400:]

    def refresh_status(self) -> None:
        self._inspect_containers()
        with self._lock:
            publisher_running = self._containers["publisher"]["state"] == "running"
            zenoh_running = self._containers["zenoh"]["state"] == "running"

        if publisher_running:
            with ThreadPoolExecutor(max_workers=len(TOPIC_PROBES)) as executor:
                futures = [
                    executor.submit(self._probe_topic, key, topic, field)
                    for key, (topic, field) in TOPIC_PROBES.items()
                ]
                for future in futures:
                    future.result()
        else:
            with self._lock:
                for key in TOPIC_PROBES:
                    self._topic_errors[key] = "Publisher container is not running."

        endpoint_state = "not_checked"
        if zenoh_running:
            try:
                with socket.create_connection(
                    (self.pickit_ip, self.zenoh_port), timeout=1.0
                ):
                    endpoint_state = "reachable"
            except (OSError, ValueError):
                endpoint_state = "unreachable"

        with self._lock:
            self._endpoint = {
                "host": self.pickit_ip,
                "port": self.zenoh_port,
                "state": endpoint_state,
            }
            self._updated_at = _utc_now()
            self._refresh_error = None

    def status(self) -> dict:
        now = time.time()
        with self._lock:
            refresh_seconds = self.refresh_seconds
            containers = {key: value.copy() for key, value in self._containers.items()}
            topics = {
                key: {
                    "topic": topic,
                    **_topic_state(
                        self._last_seen.get(key),
                        now,
                        self._topic_errors.get(key),
                        max(STALE_AFTER_SECONDS, refresh_seconds * 2),
                    ),
                    "rate_hz": self._topic_rates.get(key),
                    "rate_source": self._topic_rate_sources.get(key),
                }
                for key, (topic, _field) in TOPIC_PROBES.items()
            }
            endpoint = self._endpoint.copy()
            refresh_error = self._refresh_error
            updated_at = self._updated_at

        required_topics = (
            "input_pointcloud",
            "input_rgb",
            "input_camera_info",
            "output_pointcloud",
            "output_camera_info",
            "camera_registration",
        )
        if all(containers[key]["state"] == "running" for key in containers) and all(
            topics[key]["state"] == "healthy" for key in required_topics
        ) and endpoint["state"] == "reachable":
            overall = "healthy"
        elif all(containers[key]["state"] in ("missing", "exited") for key in containers):
            overall = "stopped"
        else:
            overall = "degraded"

        return {
            "overall": overall,
            "updated_at": updated_at,
            "refresh_error": refresh_error,
            "refresh_seconds": refresh_seconds,
            "containers": containers,
            "topics": topics,
            "zenoh_endpoint": endpoint,
            "pickit_delivery": {
                "state": "unverified",
                "message": (
                    "Local ROS topics and TCP reachability do not confirm that Pickit "
                    "received or accepted a frame. Verify with a Pickit capture."
                ),
            },
            "config": {
                "ros_domain_id": self.ros_domain_id,
                "allowed_direction": "Outbound converted-camera publishers only",
                "policy_note": (
                    "The Zenoh allow-list intentionally denies temporary ros2 CLI "
                    "nodes and /ZividCamera subscribers. Input topics stay local; "
                    "only /pickit/camera_registrations and /simulated_camera/* "
                    "publishers cross the bridge."
                ),
            },
        }

    def action(self, payload: object) -> dict:
        if not isinstance(payload, dict):
            raise ValueError("Request body must be a JSON object.")
        name = payload.get("action")
        if name not in (
            "start",
            "stop",
            "restart",
            "build",
            "clean_build",
            "set_quality",
            "set_publish_hz",
        ):
            raise ValueError(
                "Choose start, stop, restart, build, clean_build, "
                "set_quality, or set_publish_hz."
            )

        if name == "set_quality":
            factor = payload.get("factor")
            if (
                isinstance(factor, bool)
                or not isinstance(factor, int)
                or factor not in (1, 2, 3, 4)
            ):
                raise ValueError("Quality factor must be 1, 2, 3, or 4.")
            command = ["bash", str(BRIDGE_SCRIPT), "set-quality", str(factor)]
        elif name == "set_publish_hz":
            publish_hz = payload.get("publish_hz")
            if (
                isinstance(publish_hz, bool)
                or not isinstance(publish_hz, (int, float))
                or not 0.05 <= publish_hz <= 10.0
            ):
                raise ValueError("publish_hz must be between 0.05 and 10.0.")
            command = [
                "bash",
                str(BRIDGE_SCRIPT),
                "param-set",
                "publish_hz",
                str(float(publish_hz)),
            ]
        else:
            script_action = "clean-build" if name == "clean_build" else name
            command = ["bash", str(BRIDGE_SCRIPT), script_action]

        if not self._action_lock.acquire(blocking=False):
            raise RuntimeError("Another bridge action is already running.")
        try:
            timeout = 1200.0 if name in ("build", "clean_build") else 180.0
            result = self._run(command, timeout=timeout)
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(f"Bridge action timed out after {exc.timeout:g} seconds.") from exc
        finally:
            self._action_lock.release()

        output = _clean_log(
            "\n".join(
                part.strip()
                for part in (result.stdout, result.stderr)
                if part.strip()
            )
        )
        if result.returncode != 0:
            raise RuntimeError(output or f"Bridge command exited with status {result.returncode}.")
        return {"ok": True, "message": output or "Bridge action completed."}

    def logs(self) -> dict:
        outputs = []
        diagnostics = {
            "policy_denials": 0,
            "policy_message": "Zenoh logs are unavailable.",
            "problem_count": 0,
            "recent_problems": [],
        }
        for label, name in CONTAINERS.items():
            result = self._run(["docker", "logs", "--tail", "60", "--timestamps", name], timeout=8.0)
            output = _clean_log(result.stdout + result.stderr)
            if label == "zenoh":
                diagnostics = analyze_zenoh_log(output)
            heading = f"--- {label}: {name}"
            if result.returncode != 0:
                heading += f" (unavailable, exit {result.returncode})"
            outputs.append(f"{heading} ---\n{output.strip() or '(no logs)'}")
        return {
            "text": "\n\n".join(outputs)[-24000:],
            "diagnostics": diagnostics,
        }


class DashboardServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address: tuple[str, int], dashboard: BridgeDashboard):
        self.dashboard = dashboard
        super().__init__(address, DashboardHandler)


class DashboardHandler(BaseHTTPRequestHandler):
    server: DashboardServer

    def log_message(self, _format: str, *_args: object) -> None:
        return

    def _send_json(self, status: int, payload: dict) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _valid_local_request(self) -> bool:
        if self.client_address[0] not in ("127.0.0.1", "::1"):
            return False
        host = self.headers.get("Host", "").split(":", 1)[0].strip("[]").lower()
        if host not in ("127.0.0.1", "localhost", "::1"):
            return False
        origin = self.headers.get("Origin")
        if origin:
            return urlsplit(origin).netloc.lower() == self.headers.get("Host", "").lower()
        return True

    def do_GET(self) -> None:
        if not self._valid_local_request():
            self._send_json(403, {"error": "Only local browser requests are allowed."})
            return
        if self.path == "/":
            try:
                body = PAGE_FILE.read_bytes()
            except OSError as exc:
                self._send_json(500, {"error": f"Dashboard page could not be read: {exc}"})
                return
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/api/status":
            self._send_json(200, self.server.dashboard.status())
        elif self.path == "/api/logs":
            try:
                self._send_json(200, self.server.dashboard.logs())
            except (OSError, subprocess.SubprocessError) as exc:
                self._send_json(502, {"error": str(exc)})
        else:
            self._send_json(404, {"error": "Not found."})

    def do_POST(self) -> None:
        if not self._valid_local_request():
            self._send_json(403, {"error": "Only local browser requests are allowed."})
            return
        if self.path == "/api/refresh":
            self.server.dashboard.request_refresh()
            self._send_json(202, {"ok": True, "message": "Health refresh requested."})
            return
        if self.path == "/api/settings":
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if length < 1 or length > 4096:
                    raise ValueError("Request body must be between 1 and 4096 bytes.")
                payload = json.loads(self.rfile.read(length))
                if not isinstance(payload, dict):
                    raise ValueError("Request body must be a JSON object.")
                result = self.server.dashboard.set_refresh_seconds(
                    payload.get("refresh_seconds")
                )
            except (json.JSONDecodeError, UnicodeDecodeError, ValueError) as exc:
                self._send_json(400, {"error": str(exc)})
            else:
                self._send_json(200, result)
            return
        if self.path != "/api/action":
            self._send_json(404, {"error": "Not found."})
            return
        if self.headers.get_content_type() != "application/json":
            self._send_json(415, {"error": "Content-Type must be application/json."})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            self._send_json(400, {"error": "Invalid Content-Length."})
            return
        if length < 1 or length > 4096:
            self._send_json(413, {"error": "Request body must be between 1 and 4096 bytes."})
            return
        try:
            payload = json.loads(self.rfile.read(length))
            result = self.server.dashboard.action(payload)
        except (json.JSONDecodeError, UnicodeDecodeError, ValueError) as exc:
            self._send_json(400, {"error": str(exc)})
        except RuntimeError as exc:
            self._send_json(409, {"error": str(exc)})
        except (OSError, subprocess.SubprocessError) as exc:
            self._send_json(502, {"error": str(exc)})
        else:
            self._send_json(200, result)


def _pid_file(port: int) -> Path:
    return Path(tempfile.gettempdir()) / f"pickit_bridge_ui_{port}.pid"


def _log_file(port: int) -> Path:
    return Path(tempfile.gettempdir()) / f"pickit_bridge_ui_{port}.log"


def _is_pid_running(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _read_running_pid(port: int) -> int | None:
    pid_path = _pid_file(port)
    try:
        pid = int(pid_path.read_text(encoding="utf-8").strip())
    except (OSError, ValueError):
        return None
    if not _is_pid_running(pid):
        try:
            pid_path.unlink(missing_ok=True)
        except OSError:
            pass
        return None
    return pid


def _stop_daemon(port: int) -> bool:
    pid = _read_running_pid(port)
    if pid is None:
        return False
    try:
        os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        _pid_file(port).unlink(missing_ok=True)
        return False
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if not _is_pid_running(pid):
            break
        time.sleep(0.1)
    else:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    _pid_file(port).unlink(missing_ok=True)
    return True


def _wait_for_server(
    host: str,
    port: int,
    proc: subprocess.Popen,
    timeout: float = 5.0,
) -> bool:
    deadline = time.monotonic() + timeout
    connect_host = "127.0.0.1" if host == "localhost" else host
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return False
        try:
            with socket.create_connection((connect_host, port), timeout=0.2):
                return True
        except OSError:
            time.sleep(0.1)
    return proc.poll() is None


def _start_daemon(args: argparse.Namespace) -> int:
    existing_pid = _read_running_pid(args.port)
    if existing_pid is not None:
        print(
            f"Pickit bridge dashboard is already running (PID {existing_pid}): "
            f"http://127.0.0.1:{args.port}"
        )
        print(f"Use --restart to restart it or --stop to stop it.")
        return 0

    log_path = _log_file(args.port)
    cmd = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--foreground",
        "--host",
        args.host,
        "--port",
        str(args.port),
        "--refresh-seconds",
        str(int(args.refresh_seconds)),
    ]
    with log_path.open("a", encoding="utf-8") as log_fh:
        log_fh.write(f"\n=== Starting Pickit bridge dashboard at {_utc_now()} ===\n")
        log_fh.flush()
        proc = subprocess.Popen(
            cmd,
            stdin=subprocess.DEVNULL,
            stdout=log_fh,
            stderr=log_fh,
            start_new_session=True,
            close_fds=True,
        )

    if not _wait_for_server(args.host, args.port, proc):
        print(
            f"Failed to start Pickit bridge dashboard on {args.host}:{args.port}. "
            f"See log: {log_path}",
            file=sys.stderr,
        )
        try:
            tail = "\n".join(log_path.read_text(encoding="utf-8").splitlines()[-10:])
            if tail:
                print(tail, file=sys.stderr)
        except OSError:
            pass
        return 1

    print(
        f"Pickit bridge dashboard running in background (PID {proc.pid}): "
        f"http://127.0.0.1:{args.port}"
    )
    print(f"Logs: {log_path}")
    print(f"Stop with: {Path(sys.argv[0]).name} --port {args.port} --stop")
    return 0


def _run_foreground(args: argparse.Namespace) -> None:
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, signal.SIG_IGN)

    dashboard = BridgeDashboard(refresh_seconds=args.refresh_seconds)
    server = DashboardServer((args.host, args.port), dashboard)
    pid_path = _pid_file(args.port)
    pid_path.write_text(f"{os.getpid()}\n", encoding="utf-8")

    def _handle_sigterm(_signum: int, _frame: object) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _handle_sigterm)
    print(f"Pickit bridge dashboard: http://127.0.0.1:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        dashboard.close()
        try:
            if pid_path.is_file() and pid_path.read_text(encoding="utf-8").strip() == str(os.getpid()):
                pid_path.unlink(missing_ok=True)
        except OSError:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="Bind address (default: localhost only).")
    parser.add_argument("--port", type=int, default=8765, help="HTTP port (default: 8765).")
    parser.add_argument(
        "--refresh-seconds",
        type=float,
        default=5.0,
        help="Status probe interval: 5, 10, 15, 30, or 60 seconds (default: 5).",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--foreground",
        action="store_true",
        help="Run in the foreground instead of detaching into the background.",
    )
    mode.add_argument(
        "--stop",
        action="store_true",
        help="Stop the background dashboard running on --port and exit.",
    )
    mode.add_argument(
        "--restart",
        action="store_true",
        help="Restart the background dashboard on --port.",
    )
    mode.add_argument(
        "--status",
        action="store_true",
        help="Check whether the background dashboard is running on --port.",
    )
    args = parser.parse_args()
    if args.host not in ("127.0.0.1", "localhost", "::1"):
        parser.error("The dashboard must bind to localhost; remote binding is intentionally disabled.")
    if (
        args.refresh_seconds != int(args.refresh_seconds)
        or int(args.refresh_seconds) not in REFRESH_RATES_SECONDS
    ):
        parser.error("--refresh-seconds must be 5, 10, 15, 30, or 60.")

    if args.status:
        pid = _read_running_pid(args.port)
        if pid is None:
            print(f"Pickit bridge dashboard is not running on port {args.port}.")
            raise SystemExit(1)
        print(
            f"Pickit bridge dashboard is running (PID {pid}): "
            f"http://127.0.0.1:{args.port} (logs: {_log_file(args.port)})"
        )
        return

    if args.stop:
        if _stop_daemon(args.port):
            print(f"Stopped Pickit bridge dashboard on port {args.port}.")
        else:
            print(f"No managed Pickit bridge dashboard running on port {args.port}.")
        return

    if not BRIDGE_SCRIPT.is_file():
        parser.error(
            "Pickit bridge manager not found. Set PICKIT_BRIDGE_SCRIPT to the "
            f"lifecycle script path (looked for {BRIDGE_SCRIPT})."
        )

    if args.restart:
        _stop_daemon(args.port)
        raise SystemExit(_start_daemon(args))

    if args.foreground:
        _run_foreground(args)
    else:
        raise SystemExit(_start_daemon(args))


if __name__ == "__main__":
    main()
