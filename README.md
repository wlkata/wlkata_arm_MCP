# Wlkata-MCP

MCP server for Wlkata robot arms. Built on **wlkatapython 1.0.0**, it controls Mirobot / E4 / MT4 / Harobot / MiroMax and exposes tools to any MCP client.

[Chinese documentation](./README.zh-CN.md)

## Features

- UART / RS485 serial control; MiroMax also supports WiFi / BLE
- Device scan via SDK USB filters, with a fallback to all serial ports
- Auto-identify robot model from `$V` / status lines
- Connection status: model, link, port, runtime state, pose, readiness
- Command serialization: reject a new motion command until the previous one finishes
- Motion commands block until `Idle`; a single offline-file run waits until the arm leaves `Idle` and returns to `Idle`
- Homing, Cartesian/joint motion, speed, gripper, pump, raw G-code, offline files
- Keep the connection open for a whole task; close only when the session ends
- Alarm is recovered by Homing; Cartesian/joint moves can omit unchanged axes
- Tools return `{ok, message, data}`; Prompt and Resources are provided

## Supported Devices

| Model | SDK class | Links |
|-------|-----------|-------|
| Mirobot | `Mirobot` | UART / RS485 |
| E4 | `E4` | UART / RS485 |
| MT4 | `MT4` | UART / RS485 |
| Harobot | `Harobot` | UART / RS485 |
| MiroMax | `MiroMax` | UART / RS485 / WiFi / BLE |

Defaults: UART **115200**, RS485 **38400** with bus address, WiFi TCP **7676**.

## Requirements

- Python >= 3.12
- [wlkatapython 1.0.0](https://pypi.org/project/wlkatapython/) from PyPI
- Robot reachable over USB serial, RS485, or (MiroMax) WiFi / BLE

## Installation

```bash
cd Wlkata-MCP
uv sync
```

With pip:

```bash
pip install -e .
```

BLE support: `uv sync --extra ble` or `pip install ".[ble]"`.

## MCP Configuration

Copy the JSON below into the MCP client config. Replace `<project-path>` with the real directory, for example `D:/path/to/Wlkata-MCP`.

```json
{
  "mcpServers": {
    "wlkata": {
      "command": "uv",
      "args": [
        "run",
        "--directory",
        "<project-path>",
        "main.py"
      ]
    }
  }
}
```

Without `uv`, install the package and start the server directly:

```bash
pip install -e .
python main.py
```

Matching config:

```json
{
  "mcpServers": {
    "wlkata": {
      "command": "python",
      "args": [
        "<project-path>/main.py"
      ]
    }
  }
}
```

Reload the MCP server after saving the config.

## Manual Run

```bash
uv run main.py
```

The server uses **stdio**. Logs go to **stderr**.

## Recommended Workflow

```
1. robot_connection_tool
2. robot_scan_tool / robot_name_tool
3. robot_connection_tool          # confirm data.ready=true
   # if data.robot_state=Alarm, call robot_homing_tool
4. Send ONE motion/control cmd    # wait for ok=true
5. robot_connection_tool
6. Next command…                  # keep the connection open
7. robot_close_tool               # only after the session ends
```

### `robot_connection_tool` fields

Tools return `{ok, message, data}`. These fields are inside `data`:

| Field | Meaning |
|-------|---------|
| `data.connected` | Link established |
| `data.model` | Robot model |
| `data.link` | `uart` / `rs485` / `wifi` / `ble` |
| `data.port` | COM name, host, or BLE name |
| `data.address` | RS485 / bus address (`-1` on UART) |
| `data.robot_state` | e.g. `Idle`, `Run`, `Alarm` |
| `data.busy` | A command is executing |
| `data.ready` | Safe to send the next command |
| `data.pose` | Current Cartesian coordinates and joint angles |
| `data.message` | Human-readable summary |

**Only send motion/control commands when `data.ready=true`.**  
If `data.robot_state=Alarm`, call `robot_homing_tool` instead of waiting for Idle.  
Keep the connection open until the whole session is finished.

## Tools

### Connection & Status

| Tool | Description |
|------|-------------|
| `robot_connection_tool` | Connection, model, state, readiness |
| `robot_scan_tool` | Scan UART / RS485; optional WiFi / BLE |
| `robot_name_tool` | Scan/connect; `port`, `model`, `link`, `address`, `force_rescan` |
| `robot_close_tool` | Close the connection after the session ends |
| `robot_serial_close_tool` | Compatibility alias of `robot_close_tool` |

**`robot_name_tool` example:**

```json
{
  "port": "COM8",
  "model": "Mirobot",
  "link": "uart"
}
```

RS485:

```json
{
  "port": "COM4",
  "model": "Mirobot",
  "link": "rs485",
  "address": 1
}
```

WiFi (MiroMax only):

```json
{
  "port": "192.168.4.1",
  "model": "MiroMax",
  "link": "wifi"
}
```

BLE (MiroMax only; install the BLE extra first):

```json
{
  "port": "ExBox-XXXX",
  "model": "MiroMax",
  "link": "ble"
}
```

### Motion & Control

| Tool | Description |
|------|-------------|
| `robot_zero_tool` | Move to joint-space zero |
| `robot_homing_tool` | Homing (`mode`, default 8); optional `restart=true` |
| `robot_writecoordinate_tool` | Cartesian move; pass only axes to change; optional `motion` / `position` |
| `robot_writeangle_tool` | Joint move; pass only joints to change; optional `d` / `position` |
| `robot_writeexpand_tool` | Linear rail / 7th axis |
| `robot_speed_tool` | Speed 0–4000; typical 4000; use below 1000 only for fine motion |
| `robot_sendMsg_tool` | Raw G-code |
| `robot_runFile_tool` | Offline program; a single run waits until Idle again; `loop=true` waits until running |
| `robot_stop_tool` | Cancel current motion |
| `robot_restart_tool` | Restart controller |

### End Effectors

| Tool | Parameters | Description |
|------|------------|-------------|
| `robot_gripper_open_tool` | optional `pin` / `speed` | Open gripper; maps the numeric code by model |
| `robot_gripper_close_tool` | optional `pin` / `speed` | Close gripper; Mirobot family=0, MiroMax=2 |
| `robot_gripper_tool` | `num`, optional `pin` / `speed` | Raw code. Mirobot family: 0=close, 1=open, 2=mid. MiroMax electric gripper: 0=off, 1=open, 2=close |
| `robot_pump_on_tool` | optional `pin` | Turn pump / suction on |
| `robot_pump_off_tool` | optional `pin` | Turn pump / suction off |
| `robot_pump_tool` | `num`, optional `pin` | Raw code. MiroMax maps to `pump_suction` |
| `robot_miromax_pump_gripper_tool` | `num`, optional `pin` | MiroMax pneumatic gripper: 0=off, 1=open, 2=close |
| `robot_miromax_soft_gripper_tool` | `num`, optional `pin` | MiroMax soft gripper: 0=off, 1=open, 2=close |
| `robot_miromax_auto_swap_tool` | `num` | MiroMax auto tool-changer: 0=open, 1=close |
| `robot_pwm_write_tool` | `num`, optional `pin` | End-effector PWM / analog output. Mirobot family 0–1000, MiroMax 0–100 |

### Queries

| Tool | Description |
|------|-------------|
| `robot_get_State_tool` | Runtime state |
| `robot_get_Status_tool` | Full status dictionary |
| `robot_getAngle_tool` | Axis angle, **1-based** (`1`=joint1) |
| `robot_getcoordinate_tool` | Coordinate, **1-based** (`1`=X … `6`=RZ) |
| `robot_getpump_tool` | Pump state; falls back to the status field when needed |
| `robot_getmode_tool` | Motion mode; falls back to the status field when needed |
| `robot_version_tool` | Firmware version (UART) |
| `robot_read_file_tool` | Read offline program |

### MCP Prompt

| Prompt | Description |
|--------|-------------|
| `robot_workflow_prompt` | Safe operation guide for the AI |

### MCP Resources

| Resource | Description |
|----------|-------------|
| `robot://status` | Current connection, readiness, and pose |
| `robot://capabilities` | Supported models, links, and end-effector semantics |
| `robot://workflow` | Safe operation workflow |

## Response Format

All tools return a structured result:

```json
{"ok": true, "message": "✅ OK", "data": {}}
```

```json
{"ok": false, "error": "Not connected. ..."}
```

- Success: `ok=true`
- Failure: `ok=false`, with the reason in `error`
- Query payloads are placed in `data`

SDK faults (`TimeoutError`, `StatusError`, `TransportError`, `ParameterError`) are returned in this failure shape.

## Troubleshooting

1. **Scan finds no UART port** — SDK UART filter is VID `303A` / PID `1001`. If empty, the server falls back to all COM ports. You can also pass `port` explicitly.
2. **Wrong model** — force `model` in `robot_name_tool`.
3. **RS485** — set `link="rs485"` and `address`. Default address is `1`.
4. **Code changes not applied** — reload the MCP server, or restart the MCP client.
5. **Overlapping commands** — wait for `ok=true` and `data.ready=true`.
6. **Alarm after power-on or USB reopen** — call `robot_homing_tool`. Do not drop the port with a process kill; use `robot_close_tool`.
7. **Duplicate MCP processes** — keep only one `wlkata` entry in the same client so two server processes are not started together.

## Project Structure

```
Wlkata-MCP/
├── main.py
├── pyproject.toml
├── uv.lock
├── README.md
└── README.zh-CN.md
```

## Dependencies

- [FastMCP](https://github.com/jlowin/fastmcp)
- [pyserial](https://pythonhosted.org/pyserial/)
- [wlkatapython](https://pypi.org/project/wlkatapython/) 1.0.0

## Safety

- Clear the workspace before motion
- Use `robot_stop_tool` on faults
- Recover Alarm with `robot_homing_tool`
- Keep the connection open during a session; close with `robot_close_tool`
- `robot_sendMsg_tool` accepts arbitrary G-code
- Start with small moves
- Speed range is 0–4000; typical value is 4000. Avoid values below 1000 unless fine motion is required
