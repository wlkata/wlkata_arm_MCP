import atexit
import asyncio
import json
import logging
import sys
import time
from collections.abc import Awaitable, Callable
from contextlib import asynccontextmanager
from typing import Any, Union

import serial.tools.list_ports
from mcp.server.fastmcp import FastMCP
from wlkatapython import (
    BLE,
    E4,
    Harobot,
    MT4,
    MiroMax,
    Mirobot,
    ParameterError,
    ProtocolError,
    Rs485,
    TransportError,
    Uart,
    Wifi,
    list_devices,
)
from wlkatapython.status import parse_status

# Log to stderr so stdio MCP transport is not corrupted
logging.basicConfig(level=logging.INFO, stream=sys.stderr, format="%(levelname)s: %(message)s")
logger = logging.getLogger(__name__)

IDLE_TIMEOUT_MS = 120_000
HOMING_IDLE_TIMEOUT_MS = 180_000
FILE_IDLE_TIMEOUT_MS = 180_000
FILE_START_OBSERVE_S = 5.0
CONNECT_SETTLE_S = 1.5
CONNECT_READY_TIMEOUT_S = 6.0
CLOSE_SETTLE_S = 0.3
ERROR_PREFIX = "⚠️ error: "
OK = "✅ OK"


def _as_mcp_result(value: Any, *, success_message: str = "OK") -> dict[str, Any]:
    """Normalize tool returns to {ok, message/error, data}."""
    if isinstance(value, dict) and "ok" in value and (
        "data" in value or "error" in value or "message" in value
    ):
        return value

    if isinstance(value, str) and value.startswith(ERROR_PREFIX):
        return {"ok": False, "error": value[len(ERROR_PREFIX) :].strip()}

    if isinstance(value, dict):
        if value.get("error"):
            return {"ok": False, "error": str(value["error"]), "data": value}
        init_errors = {
            key: item
            for key, item in value.items()
            if str(key).endswith("_init_error")
        }
        if init_errors and not value.get("connected"):
            first = next(iter(init_errors.values()))
            return {"ok": False, "error": str(first), "data": value}
        if value and all(
            isinstance(item, str) and str(item).startswith("unknown error:")
            for item in value.values()
        ):
            return {
                "ok": False,
                "error": "No Wlkata robot identified",
                "data": value,
            }
        message = value.get("message") if isinstance(value.get("message"), str) else success_message
        return {"ok": True, "message": message or success_message, "data": value}

    if isinstance(value, str):
        if (
            value == OK
            or value.startswith(OK)
            or value in (
                "serial close",
                "serial already closed",
                "connection close",
                "connection already closed",
            )
        ):
            return {"ok": True, "message": value}
        return {"ok": True, "message": success_message, "data": value}

    return {"ok": True, "message": success_message, "data": value}

mcp = FastMCP("wlkata_mcp", dependencies=["pyserial", "wlkatapython"])

ROBOT_CLASSES = {
    "Mirobot": Mirobot,
    "E4": E4,
    "MT4": MT4,
    "Harobot": Harobot,
    "MiroMax": MiroMax,
}

MODEL_ALIASES = {
    "mirobot": "Mirobot",
    "e4": "E4",
    "mt4": "MT4",
    "e4/mt4": "E4",
    "harobot": "Harobot",
    "haro380": "Harobot",
    "miromax": "MiroMax",
}

SERIAL_ONLY_MODELS = {"Mirobot", "E4", "MT4", "Harobot"}
FOUR_AXIS_MODELS = {"E4", "MT4"}
MIROBOT_FAMILY = {"Mirobot", "E4", "MT4"}

LINK_ALIASES = {
    "uart": "uart",
    "serial": "uart",
    "usb": "uart",
    "rs485": "rs485",
    "485": "rs485",
    "wifi": "wifi",
    "tcp": "wifi",
    "ble": "ble",
    "bluetooth": "ble",
    "bt": "ble",
}


class CommandBusyError(Exception):
    def __init__(self, command: str):
        self.command = command
        super().__init__(command)


class CommandFailedError(Exception):
    def __init__(self, message: str):
        self.message = message
        super().__init__(message)


def _normalize_model(model: str | None) -> str | None:
    if model is None:
        return None
    key = str(model).strip()
    if not key:
        return None
    if key in ROBOT_CLASSES:
        return key
    return MODEL_ALIASES.get(key.lower())


def _normalize_link(link: str | None) -> str:
    if not link:
        return "uart"
    mapped = LINK_ALIASES.get(str(link).strip().lower())
    if mapped is None:
        raise ParameterError(f"Unknown link {link!r}; use uart / rs485 / wifi / ble")
    return mapped


def _looks_like_ip(value: str) -> bool:
    parts = value.split(".")
    if len(parts) != 4:
        return False
    try:
        return all(0 <= int(part) <= 255 for part in parts)
    except ValueError:
        return False


def _looks_like_ble(value: str) -> bool:
    text = value.strip()
    if text.lower().startswith("exbox-"):
        return True
    compact = text.replace(":", "").replace("-", "")
    return len(compact) == 12 and all(ch in "0123456789abcdefABCDEF" for ch in compact)


def _identify_model(text: str) -> str | None:
    value = str(text)
    if "MiroMax" in value or "MirobotMax" in value:
        return "MiroMax"
    if "Harobot" in value or "Haro380" in value:
        return "Harobot"
    if "MT4" in value:
        return "MT4"
    if "E4" in value:
        return "E4"
    if "Mirobot" in value or "EXbox" in value:
        return "Mirobot"
    return None


def _identify_from_status_line(line: str) -> str | None:
    text = str(line).strip()
    if not text.startswith("<"):
        return _identify_model(text)
    if "|" in text:
        return "MiroMax"
    if "Cartesian:" in text and "Angle:" in text:
        return "Harobot"
    if "Angle(ABCDXYZ)" in text:
        return "Mirobot"
    data = parse_status(text, include_io=True)
    if data is not None:
        return "Mirobot"
    return _identify_model(text)


def _make_transport(link: str):
    if link == "uart":
        return Uart()
    if link == "rs485":
        return Rs485()
    if link == "wifi":
        return Wifi()
    if link == "ble":
        return BLE()
    raise ParameterError(f"Unknown link {link!r}")


def _transport_connect(transport, link: str, target: str, address: int, tcp_port: int) -> None:
    if link == "uart":
        transport.connect(target)
    elif link == "rs485":
        transport.connect(target, address)
    elif link == "wifi":
        if address >= 0:
            transport.connect(target, tcp_port, address)
        else:
            transport.connect(target, tcp_port)
    elif link == "ble":
        transport.connect(target)
    else:
        raise ParameterError(f"Unknown link {link!r}")


def _read_transport_lines(transport, timeout: float = 2.0, max_lines: int = 12) -> list[str]:
    lines: list[str] = []
    deadline = time.time() + timeout
    while time.time() < deadline and len(lines) < max_lines:
        try:
            msg = transport.read_message()
        except ProtocolError:
            raise
        if msg:
            lines.append(str(msg).strip())
        else:
            time.sleep(0.05)
    return lines


def _settle_after_open(link: str) -> None:
    # USB CDC boards may reboot when the port opens; wait before probing.
    time.sleep(CONNECT_SETTLE_S if link == "uart" else 0.3)


def _identify_on_transport(transport, link: str) -> tuple[str | None, str | None]:
    drain = getattr(transport, "drain_rx", None)
    if callable(drain):
        drain()

    transport.send_msg("$V")
    version_lines = _read_transport_lines(transport, timeout=2.5)
    for line in version_lines:
        model = _identify_model(line)
        if model:
            return model, None
    model = _identify_model(" ".join(version_lines))
    if model:
        return model, None

    transport.send_msg("?")
    status_lines = _read_transport_lines(transport, timeout=2.0, max_lines=6)
    for line in status_lines:
        model = _identify_from_status_line(line)
        if model:
            return model, None

    if "ok" in version_lines and link == "uart":
        logger.info("Assuming Mirobot ($V returned ok)")
        return "Mirobot", None

    all_lines = version_lines + status_lines
    return None, f"unknown device: {all_lines if all_lines else 'no response'}"


def _close_transport(transport) -> None:
    if transport is None:
        return
    try:
        transport.close()
    except Exception as exc:
        logger.warning("Failed to close transport: %s", exc)
    time.sleep(CLOSE_SETTLE_S)


class WlkataMirobotServer:
    def __init__(self):
        self.robot = None
        self.robot_model: str | None = None
        self.link: str | None = None
        self.target: str | None = None
        self.address: int = -1
        self.tcp_port: int = 7676
        self._io_lock = asyncio.Lock()
        self._command_lock = asyncio.Lock()
        self._current_command: str | None = None

    def is_connected(self) -> bool:
        if self.robot is None:
            return False
        stream = getattr(self.robot.transport, "stream", None)
        if stream is None:
            return False
        if getattr(stream, "is_open", True) is False:
            return False
        if getattr(stream, "alive", True) is False:
            return False
        return True

    @staticmethod
    def _connection_error() -> str:
        return (
            f"{ERROR_PREFIX}Not connected. "
            "Call robot_connection_tool to check status, then robot_name_tool to connect."
        )

    @staticmethod
    def _busy_error() -> str:
        return (
            f"{ERROR_PREFIX}Robot busy executing a previous command. "
            "Wait for it to finish, poll robot_connection_tool, or call robot_stop_tool."
        )

    @staticmethod
    def _is_error(value) -> bool:
        return isinstance(value, str) and value.startswith(ERROR_PREFIX)

    @staticmethod
    def _format_sdk_error(exc: Exception) -> str:
        return f"{ERROR_PREFIX}{exc}"

    def _close_connection(self) -> None:
        # Same shutdown path as the SDK examples: robot.close() -> transport.close().
        if self.robot is not None:
            try:
                self.robot.close()
            except Exception as exc:
                logger.warning("Failed to close robot: %s", exc)
            time.sleep(CLOSE_SETTLE_S)
        self.robot = None
        self.robot_model = None
        self.link = None
        self.target = None
        self.address = -1
        self.tcp_port = 7676

    def _bind_robot(
        self,
        model: str,
        link: str,
        target: str,
        transport,
        address: int = -1,
        tcp_port: int = 7676,
    ) -> None:
        if model not in ROBOT_CLASSES:
            raise ParameterError(
                f"Unknown model: {model}. Valid: {list(ROBOT_CLASSES)}"
            )
        if model in SERIAL_ONLY_MODELS and link in ("wifi", "ble"):
            raise ParameterError(
                f"{model} supports UART / RS485 only; WiFi / BLE are for MiroMax"
            )
        robot = ROBOT_CLASSES[model](
            transport=transport,
            wait_idle=True,
            debug=False,
            idle_timeout_ms=IDLE_TIMEOUT_MS,
        )
        bind = getattr(transport, "_bind_context", None)
        if callable(bind):
            bind(target, address if link in ("rs485", "wifi") else -1, device=model)
        self.robot = robot
        self.robot_model = model
        self.link = link
        self.target = target
        self.address = address if link in ("rs485", "wifi") else -1
        self.tcp_port = tcp_port

    def _open_connection(
        self,
        model: str,
        link: str,
        target: str,
        address: int = -1,
        tcp_port: int = 7676,
        transport=None,
    ) -> None:
        if model not in ROBOT_CLASSES:
            raise ParameterError(
                f"Unknown model: {model}. Valid: {list(ROBOT_CLASSES)}"
            )
        if model in SERIAL_ONLY_MODELS and link in ("wifi", "ble"):
            raise ParameterError(
                f"{model} supports UART / RS485 only; WiFi / BLE are for MiroMax"
            )
        if link == "rs485" and address < 0:
            raise ParameterError("RS485 requires address >= 0")

        if transport is None:
            transport = _make_transport(link)
            _transport_connect(transport, link, target, address, tcp_port)
            _settle_after_open(link)
        self._bind_robot(model, link, target, transport, address, tcp_port)
        state = self._wait_until_responsive()
        if not self._is_valid_state(state):
            self._close_connection()
            raise TransportError(
                f"Controller on {link}:{target} did not respond after connect"
            )

    def _wait_until_responsive(self, timeout: float = CONNECT_READY_TIMEOUT_S) -> str:
        deadline = time.time() + timeout
        last_error = None
        while time.time() < deadline:
            try:
                state = self.robot.get_state()
                if state is not None and self._is_valid_state(str(state)):
                    return str(state)
            except Exception as exc:
                last_error = exc
            time.sleep(0.25)
        if last_error is not None:
            logger.warning("Controller not responsive after connect: %s", last_error)
        return "-1"

    def _require_attr(self, method_name: str):
        if not hasattr(self.robot, method_name):
            raise ParameterError(
                f"{self.robot_model} does not support {method_name}"
            )
        return getattr(self.robot, method_name)

    async def _run_method(self, method_name: str, *args, **kwargs) -> Any:
        if not self.is_connected():
            return self._connection_error()
        async with self._io_lock:
            if not self.is_connected():
                return self._connection_error()
            try:
                fn = self._require_attr(method_name)
                return await asyncio.to_thread(fn, *args, **kwargs)
            except Exception as exc:
                logger.exception("Robot operation failed")
                return self._format_sdk_error(exc)

    async def _get_robot_state(self) -> str:
        if not self.is_connected():
            return "error"
        async with self._io_lock:
            try:
                return await asyncio.to_thread(self.robot.get_state)
            except Exception as exc:
                logger.warning("State query failed: %s", exc)
                return "-1"

    @staticmethod
    def _is_valid_state(state: str) -> bool:
        return state not in ("-1", "error", "", " ")

    @staticmethod
    def _state_read_error() -> str:
        return (
            f"{ERROR_PREFIX}Unable to read robot state. "
            "Try robot_name_tool with force_rescan=true, or check the link."
        )

    @asynccontextmanager
    async def _command_session(self, command_name: str, *, exclusive: bool = True):
        if exclusive and self._command_lock.locked():
            raise CommandBusyError(self._current_command or "unknown")

        async with self._command_lock:
            self._current_command = command_name
            try:
                yield
            finally:
                self._current_command = None

    async def _execute_command(
        self,
        command_name: str,
        action: Callable[[], Awaitable[Any]],
        *,
        require_idle: bool = True,
        exclusive: bool = True,
    ) -> Any:
        try:
            async with self._command_session(command_name, exclusive=exclusive):
                if not self.is_connected():
                    return self._connection_error()

                if require_idle:
                    state = await self._get_robot_state()
                    if not self._is_valid_state(state):
                        return self._state_read_error()
                    if self._is_error(state):
                        return state
                    if state == "Alarm":
                        return (
                            f"{ERROR_PREFIX}Robot is in Alarm. "
                            "Call robot_homing_tool before sending motion commands."
                        )
                    if state != "Idle":
                        return (
                            f"{ERROR_PREFIX}Robot not idle (state: {state}). "
                            "Wait for the current motion to finish or call robot_stop_tool."
                        )

                result = await action()
                if self._is_error(result):
                    return result
                if result is None:
                    return OK
                return result
        except CommandBusyError as exc:
            return (
                f"{ERROR_PREFIX}Robot busy executing '{exc.command}'. "
                "Wait for completion, poll robot_connection_tool, or call robot_stop_tool."
            )
        except CommandFailedError as exc:
            return str(exc)

    async def get_connection_status(self) -> dict:
        info: dict[str, Any] = {
            "connected": self.is_connected(),
            "model": self.robot_model,
            "port": self.target,
            "link": self.link,
            "address": self.address if self.is_connected() else None,
            "busy": self._command_lock.locked(),
            "current_command": self._current_command,
            "robot_state": None,
            "ready": False,
            "pose": None,
            "message": "",
        }

        if not info["connected"]:
            info["message"] = (
                "Not connected. Call robot_name_tool to scan/connect before motion commands."
            )
            return info

        if info["busy"]:
            info["message"] = (
                f"Connected ({info['model']} on {info['link']}:{info['port']}). "
                f"Busy executing: {info['current_command']}"
            )
            return info

        state = await self._get_robot_state()
        if not self._is_valid_state(state):
            info["robot_state"] = None
            info["state_read_failed"] = True
            info["message"] = (
                f"Connected ({info['model']} on {info['link']}:{info['port']}) "
                "but cannot read robot state. Check the link or call "
                "robot_name_tool with force_rescan=true."
            )
            return info

        info["robot_state"] = state
        try:
            status = await self._run_method("get_status")
            if isinstance(status, dict):
                info["pose"] = {
                    "x": status.get("coordinate_X"),
                    "y": status.get("coordinate_Y"),
                    "z": status.get("coordinate_Z"),
                    "rx": status.get("coordinate_RX"),
                    "ry": status.get("coordinate_RY"),
                    "rz": status.get("coordinate_RZ"),
                    "joint1": status.get("angle_X"),
                    "joint2": status.get("angle_Y"),
                    "joint3": status.get("angle_Z"),
                    "joint4": status.get("angle_A"),
                    "joint5": status.get("angle_B"),
                    "joint6": status.get("angle_C"),
                    "joint7": status.get("angle_D"),
                }
        except Exception as exc:
            logger.warning("Pose query failed: %s", exc)

        info["ready"] = state == "Idle"
        if info["ready"]:
            info["message"] = (
                f"Ready. {info['model']} on {info['link']}:{info['port']}, state=Idle. "
                "Safe to send the next command. Keep the connection open until the task is finished."
            )
        elif state == "Alarm":
            info["message"] = (
                f"Connected ({info['model']} on {info['link']}:{info['port']}) "
                "but state=Alarm. Call robot_homing_tool before motion commands."
            )
        else:
            info["message"] = (
                f"Connected ({info['model']} on {info['link']}:{info['port']}) "
                f"but state={state}. Wait until Idle before sending a new command."
            )
        return info

    def _scan_candidates(
        self,
        link: str | None,
        include_wifi: bool,
        include_ble: bool,
    ) -> dict[str, Any]:
        found: dict[str, Any] = {"uart": [], "rs485": [], "wifi": [], "ble": []}
        errors: dict[str, str] = {}

        links = [link] if link else ["uart", "rs485"]
        if include_wifi and (link is None or link == "wifi"):
            if "wifi" not in links:
                links.append("wifi")
        if include_ble and (link is None or link == "ble"):
            if "ble" not in links:
                links.append("ble")

        for item in links:
            try:
                found[item] = list_devices(item)
            except Exception as exc:
                errors[item] = str(exc)
                found[item] = []

        if (link in (None, "uart")) and not found["uart"]:
            fallback = [entry.device for entry in serial.tools.list_ports.comports()]
            found["uart_fallback"] = fallback

        if errors:
            found["scan_errors"] = errors
        return found

    async def scan_devices(
        self,
        link: str | None = None,
        include_wifi: bool = False,
        include_ble: bool = False,
    ) -> dict:
        try:
            normalized = _normalize_link(link) if link else None
        except Exception as exc:
            return {"error": str(exc)}
        return await asyncio.to_thread(
            self._scan_candidates, normalized, include_wifi, include_ble
        )

    def _candidate_targets(
        self,
        link: str,
        port: str | None,
    ) -> list[tuple[str, str]]:
        if port:
            return [(link, port)]

        targets: list[tuple[str, str]] = []
        scan = self._scan_candidates(
            link if link != "uart" else None,
            include_wifi=(link == "wifi"),
            include_ble=(link == "ble"),
        )
        if link == "uart":
            for item in scan.get("uart") or []:
                targets.append(("uart", item))
            if not targets:
                for item in scan.get("uart_fallback") or []:
                    targets.append(("uart", item))
            if not port:
                for item in scan.get("rs485") or []:
                    targets.append(("rs485", item))
        elif link == "rs485":
            for item in scan.get("rs485") or []:
                targets.append(("rs485", item))
        elif link == "wifi":
            for item in scan.get("wifi") or []:
                targets.append(("wifi", item))
        elif link == "ble":
            for item in scan.get("ble") or []:
                targets.append(("ble", item))
        return targets

    async def get_robot_name(
        self,
        force_rescan: bool = False,
        port: str | None = None,
        model: str | None = None,
        link: str | None = None,
        address: int | None = None,
        tcp_port: int = 7676,
    ) -> dict:
        if self._command_lock.locked():
            return {
                "error": (
                    f"Robot busy executing '{self._current_command}'. "
                    "Wait for completion before reconnecting."
                ),
                "busy": True,
                "current_command": self._current_command,
            }

        try:
            resolved_model = _normalize_model(model)
            if model and resolved_model is None:
                return {
                    "error": (
                        f"Unknown model: {model}. "
                        f"Valid: {list(ROBOT_CLASSES)} (aliases: Haro380, E4/MT4)"
                    )
                }

            inferred_link = link
            if inferred_link is None and port:
                if _looks_like_ip(port):
                    inferred_link = "wifi"
                elif _looks_like_ble(port):
                    inferred_link = "ble"
            resolved_link = _normalize_link(inferred_link)
        except Exception as exc:
            return {"error": str(exc)}

        if not force_rescan and self.is_connected():
            return {
                "connected": True,
                "model": self.robot_model,
                "link": self.link,
                "port": self.target,
                "address": self.address,
            }

        resolved_address = -1 if address is None else int(address)
        if resolved_link == "rs485" and resolved_address < 0:
            resolved_address = 1

        async with self._command_lock:
            if force_rescan:
                self._close_connection()

            if port and resolved_model:
                try:
                    self._open_connection(
                        resolved_model,
                        resolved_link,
                        port,
                        resolved_address,
                        tcp_port,
                    )
                    return {
                        resolved_model: port,
                        "connected": True,
                        "model": resolved_model,
                        "link": resolved_link,
                        "port": port,
                        "address": self.address,
                    }
                except Exception as exc:
                    self._close_connection()
                    return {f"{resolved_model}_init_error": str(exc)}

            probe_results: dict[str, Any] = {}
            candidates = self._candidate_targets(resolved_link, port)
            if not candidates:
                return {
                    "error": f"No {resolved_link} devices found",
                    "scan": self._scan_candidates(
                        resolved_link,
                        include_wifi=(resolved_link == "wifi"),
                        include_ble=(resolved_link == "ble"),
                    ),
                }

            for candidate_link, target in candidates:
                candidate_address = resolved_address if candidate_link == "rs485" else -1
                transport = None
                try:
                    transport = _make_transport(candidate_link)
                    await asyncio.to_thread(
                        _transport_connect,
                        transport,
                        candidate_link,
                        target,
                        candidate_address,
                        tcp_port,
                    )
                    await asyncio.to_thread(_settle_after_open, candidate_link)
                    detected, err = await asyncio.to_thread(
                        _identify_on_transport, transport, candidate_link
                    )
                    if (
                        detected is None
                        and port
                        and candidate_link == "uart"
                        and resolved_model is None
                        and link is None
                    ):
                        _close_transport(transport)
                        transport = None
                        rs485_address = resolved_address if resolved_address >= 0 else 1
                        transport = _make_transport("rs485")
                        await asyncio.to_thread(
                            _transport_connect,
                            transport,
                            "rs485",
                            target,
                            rs485_address,
                            tcp_port,
                        )
                        detected, err = await asyncio.to_thread(
                            _identify_on_transport, transport, "rs485"
                        )
                        if detected:
                            candidate_link = "rs485"
                            candidate_address = rs485_address
                    if resolved_model and detected:
                        detected = resolved_model
                    elif resolved_model and port:
                        detected = resolved_model
                    if detected:
                        self._open_connection(
                            detected,
                            candidate_link,
                            target,
                            candidate_address,
                            tcp_port,
                            transport=transport,
                        )
                        transport = None
                        return {
                            detected: target,
                            "connected": True,
                            "model": detected,
                            "link": candidate_link,
                            "port": target,
                            "address": self.address,
                        }
                    if err:
                        probe_results[target] = f"unknown error: {err}"
                except Exception as exc:
                    probe_results[target] = f"unknown error: {exc}"
                finally:
                    if transport is not None:
                        _close_transport(transport)

            if probe_results:
                return probe_results
            return {"error": "No Wlkata robot identified"}

    async def robot_reset_homing(self, restart: bool = False, mode: int = 8) -> str:
        async def action() -> None:
            if restart and self.robot_model != "Harobot":
                result = await self._run_method("restart")
                if self._is_error(result):
                    raise CommandFailedError(result)
            result = await self._run_method(
                "homing", mode, idle_timeout_ms=HOMING_IDLE_TIMEOUT_MS
            )
            if self._is_error(result):
                raise CommandFailedError(result)

        try:
            async with self._command_session("homing"):
                if not self.is_connected():
                    return self._connection_error()
                state = await self._get_robot_state()
                if not self._is_valid_state(state):
                    return self._state_read_error()
                # SDK examples recover Alarm by homing; other motions still require Idle.
                if state not in ("Idle", "Alarm"):
                    return (
                        f"{ERROR_PREFIX}Robot not idle (state: {state}). "
                        "Wait or call robot_stop_tool before homing."
                    )
                await action()
                return OK
        except CommandBusyError as exc:
            return (
                f"{ERROR_PREFIX}Robot busy executing '{exc.command}'. "
                "Wait for completion or call robot_stop_tool."
            )
        except CommandFailedError as exc:
            return str(exc)

    async def robot_sendMsg(self, num: str) -> str:
        async def action() -> None:
            result = await self._run_method("send_msg", num)
            if self._is_error(result):
                raise CommandFailedError(result)
            wait_result = await self._run_method("wait_ok_and_idle")
            if self._is_error(wait_result):
                raise CommandFailedError(wait_result)

        return await self._execute_command("sendMsg", action)

    def _wait_file_started(self, timeout_s: float = FILE_START_OBSERVE_S) -> bool:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            state = str(self.robot.get_state())
            if self._is_valid_state(state) and state != "Idle":
                return True
            time.sleep(0.1)
        return False

    async def robot_runFile(self, file_path: str, loop: bool = False) -> str:
        async def action():
            if not self.is_connected():
                return self._connection_error()

            def _start_file() -> None:
                # SDK wait_until_idle returns on the first Idle. After o111/o112
                # the controller often replies ok while still Idle, then starts
                # the file. Send first, then wait for the real run/idle cycle.
                self.robot.set_wait_idle(False)
                try:
                    self.robot.run_file(file_path, loop)
                finally:
                    self.robot.set_wait_idle(True)

            def _wait_file() -> None:
                started = self._wait_file_started()
                if loop:
                    if not started:
                        raise ParameterError(
                            f"Offline file {file_path!r} did not start looping"
                        )
                    return
                if started:
                    self.robot.wait_until_idle(FILE_IDLE_TIMEOUT_MS)

            async with self._io_lock:
                try:
                    await asyncio.to_thread(_start_file)
                    await asyncio.to_thread(_wait_file)
                except Exception as exc:
                    logger.exception("Offline file execution failed")
                    return self._format_sdk_error(exc)
            return OK

        return await self._execute_command("runFile", action)

    async def robot_stop(self) -> str:
        if not self.is_connected():
            return self._connection_error()

        def _cancel() -> None:
            # MiroMax cancel waits for Hold:0; that never arrives while Alarm.
            try:
                state = self.robot.get_state()
            except Exception:
                state = None
            if self.robot_model == "MiroMax" and state == "Alarm":
                with self.robot.transport.transaction():
                    self.robot.send_msg(self.robot.gc.get("Stop", "%"))
                return
            prev = self.robot._wait_idle
            self.robot.set_wait_idle(False)
            try:
                self.robot.cancel()
            finally:
                self.robot.set_wait_idle(prev)

        try:
            await asyncio.to_thread(_cancel)
            return OK
        except Exception as exc:
            logger.exception("Stop failed")
            return self._format_sdk_error(exc)

    async def robot_gripper(self, num: int, pin: int | None = None, speed: int | None = None) -> str:
        async def action():
            kwargs: dict[str, Any] = {}
            if pin is not None:
                kwargs["pin"] = pin
            if speed is not None and self.robot_model == "MiroMax":
                kwargs["speed"] = speed
            return await self._run_method("gripper", num, **kwargs)

        return await self._execute_command("gripper", action)

    def _gripper_action_num(self, action: str) -> int | str:
        if not self.is_connected():
            return self._connection_error()
        if action == "open":
            return 1
        if self.robot_model == "MiroMax":
            return 2
        return 0

    async def robot_gripper_open(
        self, pin: int | None = None, speed: int | None = None
    ) -> str:
        num = self._gripper_action_num("open")
        if isinstance(num, str):
            return num
        return await self.robot_gripper(num, pin=pin, speed=speed)

    async def robot_gripper_close(
        self, pin: int | None = None, speed: int | None = None
    ) -> str:
        num = self._gripper_action_num("close")
        if isinstance(num, str):
            return num
        return await self.robot_gripper(num, pin=pin, speed=speed)

    async def robot_pump(self, num: int, pin: int | None = None) -> str:
        async def action():
            if self.robot_model == "MiroMax":
                kwargs = {} if pin is None else {"pin": pin}
                return await self._run_method("pump_suction", num, **kwargs)
            kwargs = {} if pin is None else {"pin": pin}
            return await self._run_method("pump", num, **kwargs)

        return await self._execute_command("pump", action)

    async def robot_pump_on(self, pin: int | None = None) -> str:
        return await self.robot_pump(1, pin=pin)

    async def robot_pump_off(self, pin: int | None = None) -> str:
        return await self.robot_pump(0, pin=pin)

    def _require_miromax(self) -> str | None:
        if not self.is_connected():
            return self._connection_error()
        if self.robot_model != "MiroMax":
            return (
                f"{ERROR_PREFIX}{self.robot_model} does not support this MiroMax "
                "end-effector tool."
            )
        return None

    async def robot_pump_gripper(self, num: int, pin: int | None = None) -> str:
        error = self._require_miromax()
        if error:
            return error

        async def action():
            kwargs = {} if pin is None else {"pin": pin}
            return await self._run_method("pump_gripper", num, **kwargs)

        return await self._execute_command("pump_gripper", action)

    async def robot_pump_soft_gripper(self, num: int, pin: int | None = None) -> str:
        error = self._require_miromax()
        if error:
            return error

        async def action():
            kwargs = {} if pin is None else {"pin": pin}
            return await self._run_method("pump_soft_gripper", num, **kwargs)

        return await self._execute_command("pump_soft_gripper", action)

    async def robot_auto_swap(self, num: int) -> str:
        error = self._require_miromax()
        if error:
            return error
        return await self._execute_command(
            "auto_swap", lambda: self._run_method("auto_swap_end_effector", num)
        )

    async def robot_pwm_write(self, num: int, pin: int | None = None) -> str:
        async def action():
            kwargs = {} if pin is None else {"pin": pin}
            return await self._run_method("pwm_write", num, **kwargs)

        return await self._execute_command("pwm_write", action)

    async def robot_zero(self) -> str:
        return await self._execute_command("zero", lambda: self._run_method("zero"))

    async def robot_speed(self, num: int) -> str:
        if num < 0 or num > 4000:
            return (
                f"{ERROR_PREFIX}Speed must be in 0-4000. "
                "Typical value is 4000. Use below 1000 only for fine motion."
            )
        result = await self._execute_command(
            "speed", lambda: self._run_method("speed", num)
        )
        if result == OK and num < 1000:
            return (
                f"{OK} Speed set to {num}. "
                "Values below 1000 are for fine motion; typical speed is 4000."
            )
        return result

    async def robot_writecoordinate(
        self,
        x: float | None = None,
        y: float | None = None,
        z: float | None = None,
        a: float | None = None,
        b: float | None = None,
        c: float | None = None,
        motion: int = 0,
        position: int = 0,
    ) -> str:
        async def action():
            kwargs = {
                name: value
                for name, value in {
                    "x": x,
                    "y": y,
                    "z": z,
                    "a": a,
                }.items()
                if value is not None
            }
            if self.robot_model not in FOUR_AXIS_MODELS:
                if b is not None:
                    kwargs["b"] = b
                if c is not None:
                    kwargs["c"] = c
            if not kwargs:
                return (
                    f"{ERROR_PREFIX}Provide at least one coordinate axis "
                    "(x/y/z/a/b/c). Omitted absolute axes keep their current values."
                )
            return await self._run_method(
                "write_coordinate", motion, position, **kwargs
            )

        return await self._execute_command("writecoordinate", action)

    async def robot_writeangle(
        self,
        x: float | None = None,
        y: float | None = None,
        z: float | None = None,
        a: float | None = None,
        b: float | None = None,
        c: float | None = None,
        d: float | None = None,
        position: int = 0,
    ) -> str:
        async def action():
            kwargs: dict[str, Any] = {}
            mapping = {
                "joint1": x,
                "joint2": y,
                "joint3": z,
                "joint4": a,
            }
            if self.robot_model not in FOUR_AXIS_MODELS:
                mapping["joint5"] = b
                mapping["joint6"] = c
                mapping["joint7"] = d
            for name, value in mapping.items():
                if value is not None:
                    kwargs[name] = value
            if not kwargs:
                return (
                    f"{ERROR_PREFIX}Provide at least one joint axis. "
                    "Omitted absolute joints keep their current values."
                )
            return await self._run_method("write_angle", position, **kwargs)

        return await self._execute_command("writeangle", action)

    async def robot_writeexpand(self, num: int, motion: int = 0, position: int = 0) -> str:
        return await self._execute_command(
            "writeexpand",
            lambda: self._run_method("write_expand", motion, position, num),
        )

    async def robot_restart(self) -> str:
        return await self._execute_command(
            "restart",
            lambda: self._run_method("restart"),
            require_idle=False,
        )

    async def robot_version(self) -> Union[tuple, list, str]:
        async def action():
            result = await self._run_method("version")
            if not self._is_error(result):
                return result

            def _raw_version() -> list[str] | str:
                try:
                    self.robot.send_msg("$V")
                    lines: list[str] = []
                    deadline = time.time() + 2.5
                    while time.time() < deadline and len(lines) < 6:
                        msg = self.robot.read_message()
                        if msg and msg != "ok":
                            lines.append(str(msg))
                        elif not msg:
                            time.sleep(0.05)
                    return lines if lines else result
                except Exception as exc:
                    return self._format_sdk_error(exc)

            async with self._io_lock:
                return await asyncio.to_thread(_raw_version)

        return await self._execute_command("version", action, require_idle=False)

    async def robot_get_State(self) -> str:
        if self._command_lock.locked():
            return (
                f"{ERROR_PREFIX}Cannot query state while '{self._current_command}' "
                "is running. Use robot_connection_tool instead."
            )
        state = await self._get_robot_state()
        if not self._is_valid_state(state):
            return self._state_read_error()
        return state

    async def robot_get_Status(self) -> Union[dict, str]:
        if self._command_lock.locked():
            return (
                f"{ERROR_PREFIX}Cannot query status while '{self._current_command}' "
                "is running. Use robot_connection_tool instead."
            )
        return await self._run_method("get_status")

    async def robot_getAngle(self, num: int) -> Union[float, str]:
        if self._command_lock.locked():
            return self._busy_error()
        return await self._run_method("get_angle", num)

    async def robot_getcoordinate(self, num: int) -> Union[float, str]:
        if self._command_lock.locked():
            return self._busy_error()
        return await self._run_method("get_coordinate", num)

    async def robot_getpump(self) -> str:
        if self._command_lock.locked():
            return self._busy_error()
        if not self.is_connected():
            return self._connection_error()
        if hasattr(self.robot, "get_pump"):
            result = await self._run_method("get_pump")
            return str(result) if not isinstance(result, str) else result
        status = await self._run_method("get_status")
        if isinstance(status, dict) and status.get("pump") not in (None, -1):
            return str(status.get("pump"))
        return (
            f"{ERROR_PREFIX}{self.robot_model} does not expose a pump field; "
            "use robot_get_Status_tool."
        )

    async def robot_getmode(self) -> str:
        if self._command_lock.locked():
            return self._busy_error()
        if not self.is_connected():
            return self._connection_error()
        if hasattr(self.robot, "get_mode"):
            result = await self._run_method("get_mode")
            return str(result) if not isinstance(result, str) else result
        status = await self._run_method("get_status")
        if isinstance(status, dict) and status.get("mode") not in (None, -1):
            return str(status.get("mode"))
        return (
            f"{ERROR_PREFIX}{self.robot_model} does not expose a mode field; "
            "use robot_get_Status_tool."
        )

    async def robot_read_file(self, program_id: str = "110") -> str:
        command = f"o{program_id}"

        async def action() -> str:
            result = await self._run_method("send_msg", command)
            if self._is_error(result):
                raise CommandFailedError(result)

            def _collect() -> str:
                lines: list[str] = []
                deadline = time.time() + 3.0
                while time.time() < deadline:
                    msg = self.robot.read_message()
                    if msg:
                        lines.append(str(msg))
                    else:
                        time.sleep(0.05)
                return "\n".join(lines) if lines else ""

            async with self._io_lock:
                content = await asyncio.to_thread(_collect)
            logger.info("Read offline program %s", program_id)
            return content

        return await self._execute_command(
            "read_file", action, require_idle=False
        )

    async def robot_serial_close(self) -> str:
        if self._command_lock.locked():
            return (
                f"{ERROR_PREFIX}Cannot close connection while '{self._current_command}' "
                "is running. Wait for completion or call robot_stop_tool."
            )
        async with self._command_lock:
            was_connected = self.is_connected()
            self._close_connection()
            return "connection close" if was_connected else "connection already closed"


robot = WlkataMirobotServer()


def _cleanup() -> None:
    if robot.is_connected() or robot.robot is not None:
        robot._close_connection()
        logger.info("Connection closed on exit")


atexit.register(_cleanup)


WORKFLOW_TEXT = """You control a Wlkata robot arm via MCP tools. Follow this workflow strictly:

1. ALWAYS call robot_connection_tool first to check:
   - ok / connected: did the query succeed, and is the link up?
   - data.model: which arm (Mirobot / E4 / MT4 / Harobot / MiroMax)?
   - data.ready: connected AND state=Idle AND not busy?
   - data.pose: current Cartesian coordinates and joint angles
   - If data.robot_state=Alarm, call robot_homing_tool. Do not wait for Idle.

2. If not connected, call robot_scan_tool or robot_name_tool
   (optionally with port/model/link/address), then robot_connection_tool again.

3. Only when data.ready=true, send ONE motion/control command at a time.
   Commands are serialized: if data.busy=true, do NOT send another command.
   Poll robot_connection_tool until data.ready=true.

4. Keep the connection open for the whole task/session.
   Call robot_close_tool or robot_serial_close_tool only after the last command.

5. Tool selection by task:
   - Return to zero position: robot_zero_tool
   - Full homing sequence, including Alarm recovery: robot_homing_tool
   - Cartesian move: robot_writecoordinate_tool (pass only the axes to change)
   - Joint move: robot_writeangle_tool (pass only the joints to change)
   - Gripper open/close: robot_gripper_open_tool / robot_gripper_close_tool
   - Pump on/off: robot_pump_on_tool / robot_pump_off_tool
   - Speed: robot_speed_tool (range 0-4000; typical 4000; below 1000 only for fine motion)
   - Emergency abort: robot_stop_tool

6. Each tool returns {ok, message, data} or {ok:false, error}.
   Continue only when ok=true. Motion tools block until Idle.
   robot_runFile_tool with loop=false also waits until the arm is Idle again.

Notes:
- UART is default. RS485 needs link="rs485" and address (default 1).
- MiroMax also supports WiFi / BLE, plus pneumatic gripper / soft gripper / auto swap / PWM tools.
- Prefer robot_gripper_open_tool / robot_gripper_close_tool.
  Raw robot_gripper_tool: Mirobot family 0=close, 1=open, 2=mid;
  MiroMax electric gripper 0=off, 1=open, 2=close.
- Speed range is 0-4000. Use 4000 for normal motion.
  Avoid values below 1000 unless the move must be fine/precise.
- Axis/coordinate queries are 1-based (1=X/joint1).
- Read-only background is also available as MCP resources:
  robot://status, robot://capabilities, robot://workflow.
"""


@mcp.prompt()
def robot_workflow_prompt() -> str:
    """Guide the agent through safe Wlkata robot arm operation."""
    return WORKFLOW_TEXT


@mcp.resource(
    "robot://status",
    name="robot_status",
    description="Current connection, readiness, state, and pose.",
    mime_type="application/json",
)
async def robot_status_resource() -> str:
    return json.dumps(await robot.get_connection_status(), ensure_ascii=False)


@mcp.resource(
    "robot://capabilities",
    name="robot_capabilities",
    description="Supported models, links, and end-effector semantics.",
    mime_type="application/json",
)
def robot_capabilities_resource() -> str:
    payload = {
        "models": {
            "Mirobot": {"links": ["uart", "rs485"], "axes": 6},
            "E4": {"links": ["uart", "rs485"], "axes": 4},
            "MT4": {"links": ["uart", "rs485"], "axes": 4},
            "Harobot": {"links": ["uart", "rs485"], "axes": 6},
            "MiroMax": {"links": ["uart", "rs485", "wifi", "ble"], "axes": 6},
        },
        "defaults": {"uart_baud": 115200, "rs485_baud": 38400, "wifi_tcp": 7676},
        "gripper": {
            "Mirobot/E4/MT4/Harobot": {"close": 0, "open": 1, "mid": 2},
            "MiroMax_electric": {"off": 0, "open": 1, "close": 2},
        },
        "pump": {
            "Mirobot/E4/MT4": {"off": 0, "on": 1, "blow": 2},
            "MiroMax_suction": {"off": 0, "suck": 1},
            "MiroMax_pneumatic_gripper": {"off": 0, "open": 1, "close": 2},
        },
        "speed": {
            "range": [0, 4000],
            "typical": 4000,
            "fine_motion_below": 1000,
            "hint": "Use 4000 normally. Avoid values below 1000 unless fine motion is required.",
        },
        "query_index": "1-based; 1=X/joint1",
    }
    return json.dumps(payload, ensure_ascii=False)


@mcp.resource(
    "robot://workflow",
    name="robot_workflow",
    description="Safe operation workflow for the robot arm.",
    mime_type="text/plain",
)
def robot_workflow_resource() -> str:
    return WORKFLOW_TEXT


@mcp.tool()
async def robot_connection_tool() -> dict:
    """
    Check robot connection status. ALWAYS call this before any motion command.
    Returns: connected, model, port, link, address, robot_state, busy, current_command, ready, pose, message.
    Only proceed when data.ready=true (connected, Idle, and not busy).
    If data.robot_state=Alarm, call robot_homing_tool instead of waiting for Idle.
    Keep the connection open until the whole task/session is finished.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.get_connection_status())


@mcp.tool()
async def robot_scan_tool(
    link: str | None = None,
    include_wifi: bool = False,
    include_ble: bool = False,
) -> dict:
    """
    Scan Wlkata devices without connecting.
    link: uart / rs485 / wifi / ble. Default scans UART and RS485 USB ports.
    Set include_wifi/include_ble to also scan MiroMax network/Bluetooth devices.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(
        await robot.scan_devices(
            link=link, include_wifi=include_wifi, include_ble=include_ble
        )
    )


@mcp.tool()
async def robot_name_tool(
    force_rescan: bool = False,
    port: str | None = None,
    model: str | None = None,
    link: str | None = None,
    address: int | None = None,
    tcp_port: int = 7676,
) -> dict:
    """
    Scan/connect to the robot. Call robot_connection_tool afterward to verify ready=true.
    If already connected, returns current connection unless force_rescan is True.
    port: COM name, WiFi host, or BLE name.
    model: Mirobot / E4 / MT4 / Harobot / MiroMax (aliases: Haro380, E4/MT4).
    link: uart (default) / rs485 / wifi / ble. RS485 requires address (default 1).
    Returns {ok, message, data}.
    """
    return _as_mcp_result(
        await robot.get_robot_name(
            force_rescan=force_rescan,
            port=port,
            model=model,
            link=link,
            address=address,
            tcp_port=tcp_port,
        )
    )


@mcp.tool()
async def robot_homing_tool(restart: bool = False, mode: int = 8) -> dict:
    """
    Perform homing on the robot.
    Prerequisite: connected, and state is Idle or Alarm.
    Alarm is recovered by homing, matching the SDK examples.
    Blocks until homing completes. Rejects if another command is running.
    Set restart=True to restart the controller before homing.
    Harobot homing already restarts internally.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_reset_homing(restart=restart, mode=mode))


@mcp.tool()
async def robot_sendMsg_tool(num: str) -> dict:
    """
    Send raw G-code or control commands to the robot.
    Prerequisite: robot_connection_tool shows ready=true.
    Blocks until the robot is Idle. Rejects if another command is running.
    Parameter num: e.g. "$H", "G0 X150 Y0 Z80".
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_sendMsg(num))


@mcp.tool()
async def robot_runFile_tool(file_path: str, loop: bool = False) -> dict:
    """
    Run an offline program file on the robot.
    Parameter file_path: name of the offline program.
    loop: False=run once, True=loop.
    A single run waits until the arm leaves Idle and then returns to Idle.
    Loop mode waits until the file starts running; use robot_stop_tool to end it.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_runFile(file_path, loop=loop))


@mcp.tool()
async def robot_stop_tool() -> dict:
    """
    Immediately cancel the current robot motion (emergency stop / abort current task).
    Can be called while another command is running. Does not require ready=true.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_stop())


@mcp.tool()
async def robot_gripper_tool(
    num: int, pin: int | None = None, speed: int | None = None
) -> dict:
    """
    Control gripper with the model's raw numeric code.
    Prefer robot_gripper_open_tool / robot_gripper_close_tool.
    Mirobot/E4/MT4/Harobot: 0=close, 1=open, 2=mid.
    MiroMax electric gripper: 0=off, 1=open, 2=close; optional pin 20-23 and speed 1-5.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_gripper(num, pin=pin, speed=speed))


@mcp.tool()
async def robot_gripper_open_tool(pin: int | None = None, speed: int | None = None) -> dict:
    """
    Open the gripper. Maps to the correct numeric code for the connected model.
    MiroMax optional pin 20-23 and speed 1-5.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_gripper_open(pin=pin, speed=speed))


@mcp.tool()
async def robot_gripper_close_tool(pin: int | None = None, speed: int | None = None) -> dict:
    """
    Close the gripper. Maps to the correct numeric code for the connected model:
    Mirobot family=0, MiroMax electric gripper=2.
    MiroMax optional pin 20-23 and speed 1-5.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_gripper_close(pin=pin, speed=speed))


@mcp.tool()
async def robot_pump_tool(num: int, pin: int | None = None) -> dict:
    """
    Control vacuum pump / suction with a raw numeric code.
    Prefer robot_pump_on_tool / robot_pump_off_tool.
    Mirobot family: 0=off, 1=on, 2=blow.
    MiroMax: maps to pump_suction (1=suck, 0=off); optional pin 10/11.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_pump(num, pin=pin))


@mcp.tool()
async def robot_pump_on_tool(pin: int | None = None) -> dict:
    """
    Turn the vacuum pump / suction on.
    MiroMax optional pin 10/11.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_pump_on(pin=pin))


@mcp.tool()
async def robot_pump_off_tool(pin: int | None = None) -> dict:
    """
    Turn the vacuum pump / suction off.
    MiroMax optional pin 10/11.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_pump_off(pin=pin))


@mcp.tool()
async def robot_miromax_pump_gripper_tool(num: int, pin: int | None = None) -> dict:
    """
    Control a MiroMax pneumatic gripper. 0=off, 1=open, 2=close. Optional pin 10/11.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_pump_gripper(num, pin=pin))


@mcp.tool()
async def robot_miromax_soft_gripper_tool(num: int, pin: int | None = None) -> dict:
    """
    Control a MiroMax pneumatic soft gripper. 0=off, 1=open, 2=close. Optional pin 10/11.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_pump_soft_gripper(num, pin=pin))


@mcp.tool()
async def robot_miromax_auto_swap_tool(num: int) -> dict:
    """
    Control the MiroMax auto tool-changer. 0=open, 1=close.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_auto_swap(num))


@mcp.tool()
async def robot_pwm_write_tool(num: int, pin: int | None = None) -> dict:
    """
    Write PWM / analog output to the end effector.
    Mirobot family: 0-1000. MiroMax: 0-100; optional pin.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_pwm_write(num, pin=pin))


@mcp.tool()
async def robot_zero_tool() -> dict:
    """
    Move the robot back to the initial zero position.
    Unlike homing, this returns to the configured start position.
    Prerequisite: robot_connection_tool shows ready=true.
    Blocks until motion completes. Rejects if another command is running.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_zero())


@mcp.tool()
async def robot_speed_tool(num: int) -> dict:
    """
    Set motion speed. Range is 0-4000.
    Typical value is 4000. Avoid values below 1000 unless the motion must be fine/precise.
    Prerequisite: robot_connection_tool shows ready=true.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_speed(num))


@mcp.tool()
async def robot_writecoordinate_tool(
    x: float | None = None,
    y: float | None = None,
    z: float | None = None,
    a: float | None = None,
    b: float | None = None,
    c: float | None = None,
    motion: int = 0,
    position: int = 0,
) -> dict:
    """
    Move the robot using Cartesian coordinates.
    Pass only the axes that should change; omitted absolute axes keep current values.
    Example: x=198 moves X and keeps Y/Z/orientation.
    motion: 0=fast/PTP, 1=linear, 2=gantry (model-dependent).
    position: 0=absolute, 1=incremental. In incremental mode, omitted axes are 0.
    E4/MT4 use x/y/z/a; b/c are ignored.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(
        await robot.robot_writecoordinate(
            x, y, z, a, b, c, motion=motion, position=position
        )
    )


@mcp.tool()
async def robot_writeangle_tool(
    x: float | None = None,
    y: float | None = None,
    z: float | None = None,
    a: float | None = None,
    b: float | None = None,
    c: float | None = None,
    d: float | None = None,
    position: int = 0,
) -> dict:
    """
    Move the robot using joint angles.
    Pass only the joints that should change; omitted absolute joints keep current values.
    x/y/z/a/b/c map to joint1..joint6; optional d is joint7.
    E4/MT4 use x/y/z/a only. position: 0=absolute, 1=incremental.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(
        await robot.robot_writeangle(x, y, z, a, b, c, d=d, position=position)
    )


@mcp.tool()
async def robot_writeexpand_tool(
    num: int, motion: int = 0, position: int = 0
) -> dict:
    """
    Control linear rail (extension axis) movement.
    Parameter num: target position or displacement.
    motion: 0=fast, 1=linear. position: 0=absolute, 1=incremental.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(
        await robot.robot_writeexpand(num, motion=motion, position=position)
    )


@mcp.tool()
async def robot_restart_tool() -> dict:
    """
    Restart the robot controller.
    After restart, query status again and run homing if needed.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_restart())


@mcp.tool()
async def robot_version_tool() -> dict:
    """
    Get firmware/device version info. UART only; not for RS485.
    Returns {ok, message, data} with SDK version lines or raw $V replies.
    """
    return _as_mcp_result(await robot.robot_version())


@mcp.tool()
async def robot_get_State_tool() -> dict:
    """
    Get the robot's current runtime state (e.g. Idle, Run).
    Prefer robot_connection_tool for pre-flight checks.
    Blocked while a motion command is executing; use robot_connection_tool instead.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_get_State())


@mcp.tool()
async def robot_get_Status_tool() -> dict:
    """
    Get full robot status information.
    Returns {ok, message, data} with the status dict on success.
    """
    return _as_mcp_result(await robot.robot_get_Status())


@mcp.tool()
async def robot_getAngle_tool(num: int) -> dict:
    """
    Query the current angle of a specified axis.
    Parameter num is 1-based: 1=joint1 ... 6=joint6, 7=joint7 when available.
    Returns {ok, message, data} with the angle value on success.
    """
    return _as_mcp_result(await robot.robot_getAngle(num))


@mcp.tool()
async def robot_getcoordinate_tool(num: int) -> dict:
    """
    Query a specified coordinate component value.
    Parameter num is 1-based: 1=X, 2=Y, 3=Z, 4=RX, 5=RY, 6=RZ.
    Returns {ok, message, data} with the coordinate value on success.
    """
    return _as_mcp_result(await robot.robot_getcoordinate(num))


@mcp.tool()
async def robot_getpump_tool() -> dict:
    """
    Get current vacuum pump (suction cup) state.
    Uses SDK get_pump when available; otherwise reads the status pump field.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_getpump())


@mcp.tool()
async def robot_getmode_tool() -> dict:
    """
    Get the robot's current control mode.
    Uses SDK get_mode when available; otherwise reads the status mode field.
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_getmode())


@mcp.tool()
async def robot_read_file_tool(program_id: str = "110") -> dict:
    """
    Read offline program content from the controller (raw protocol response).
    Parameter program_id: offline program slot number (default "110").
    Returns {ok, message, data} with program text on success.
    """
    return _as_mcp_result(await robot.robot_read_file(program_id))


@mcp.tool()
async def robot_close_tool() -> dict:
    """
    Close the connection and release the robot object.
    Works for UART / RS485 / WiFi / BLE. Keep the connection open during a task.
    Call this only after the last command of the session. Uses SDK robot.close().
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_serial_close())


@mcp.tool()
async def robot_serial_close_tool() -> dict:
    """
    Compatibility alias of robot_close_tool.
    Close the connection with the SDK close path (robot.close()).
    Returns {ok, message, data}.
    """
    return _as_mcp_result(await robot.robot_serial_close())


if __name__ == "__main__":
    mcp.run(transport="stdio")
