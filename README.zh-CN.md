# Wlkata-MCP

Wlkata 机械臂 MCP 服务器。基于 **wlkatapython 1.0.0**，控制 Mirobot / E4 / MT4 / Harobot / MiroMax，并向支持 MCP 的客户端提供工具接口。

[English README](./README.md)

## 功能概览

- UART / RS485 串口控制；MiroMax 额外支持 WiFi / BLE
- 使用 SDK 的 USB 过滤扫描设备，扫不到时回退到全部串口
- 根据 `$V` / 状态行自动识别机型
- 连接状态查询（型号、链路、端口、运行状态、当前位姿、是否可执行下一条指令）
- 指令串行化：上一条未完成前拒绝新的运动/控制指令
- 运动指令阻塞到 `Idle`；离线文件单次执行会等到离开 `Idle` 再回到 `Idle`
- 支持回零、Homing、笛卡尔/关节运动、速度、夹爪、吸盘、G 代码、离线程序
- 一次任务过程中保持连接，会话结束再关闭
- `Alarm` 时先 Homing；笛卡尔/关节运动可只传需要改的轴
- 工具统一返回 `{ok, message, data}`；提供 Prompt 与 Resources

## 支持的设备

| 型号 | SDK 类 | 通信方式 |
|------|--------|----------|
| Mirobot | `Mirobot` | UART / RS485 |
| E4 | `E4` | UART / RS485 |
| MT4 | `MT4` | UART / RS485 |
| Harobot | `Harobot` | UART / RS485 |
| MiroMax | `MiroMax` | UART / RS485 / WiFi / BLE |

默认参数：UART **115200**，RS485 **38400** 且需要总线地址，WiFi TCP **7676**。

## 环境要求

- Python >= 3.12
- PyPI 上的 [wlkatapython 1.0.0](https://pypi.org/project/wlkatapython/)
- 机械臂可通过 USB 串口、RS485，或 MiroMax 的 WiFi / BLE 访问

## 安装

```bash
cd Wlkata-MCP
uv sync
```

若使用 pip：

```bash
pip install -e .
```

蓝牙：`uv sync --extra ble` 或 `pip install ".[ble]"`。

## MCP 配置

把下面的 JSON 复制到 MCP 客户端配置中。将 `<项目路径>` 换成实际目录，例如 `D:/path/to/Wlkata-MCP`。

```json
{
  "mcpServers": {
    "wlkata": {
      "command": "uv",
      "args": [
        "run",
        "--directory",
        "<项目路径>",
        "main.py"
      ]
    }
  }
}
```

如果不用 `uv`，也可以先安装依赖，再直接启动：

```bash
pip install -e .
python main.py
```

对应配置：

```json
{
  "mcpServers": {
    "wlkata": {
      "command": "python",
      "args": [
        "<项目路径>/main.py"
      ]
    }
  }
}
```

保存配置后，重新加载 MCP 服务器。

## 手动运行

```bash
uv run main.py
```

服务通过 **stdio** 通信，日志输出到 **stderr**。

## 推荐操作流程

```
1. robot_connection_tool
2. robot_scan_tool / robot_name_tool
3. robot_connection_tool          # 确认 data.ready=true
   # 若 data.robot_state=Alarm，先调用 robot_homing_tool
4. 发送一条运动/控制指令           # 等待 ok=true
5. robot_connection_tool
6. 下一条指令…                     # 过程中保持连接
7. robot_close_tool               # 整个会话结束后再关闭
```

### `robot_connection_tool` 返回字段

工具统一返回 `{ok, message, data}`。下面这些字段在 `data` 中：

| 字段 | 含义 |
|------|------|
| `data.connected` | 链路是否建立 |
| `data.model` | 机械臂型号 |
| `data.link` | `uart` / `rs485` / `wifi` / `ble` |
| `data.port` | 串口、主机或 BLE 名称 |
| `data.address` | RS485 / 总线地址（UART 为 `-1`） |
| `data.robot_state` | 如 `Idle`、`Run`、`Alarm` |
| `data.busy` | 是否有指令正在执行 |
| `data.ready` | 是否可发送下一条指令 |
| `data.pose` | 当前笛卡尔坐标和关节角 |
| `data.message` | 可读说明 |

**只有 `data.ready=true` 时，才应发送运动/控制指令。**  
若 `data.robot_state=Alarm`，应调用 `robot_homing_tool`，不必等待变成 Idle。  
一次任务过程中保持连接，整个会话结束再关闭。

## 工具列表

### 连接与状态

| 工具 | 说明 |
|------|------|
| `robot_connection_tool` | 查询连接、型号、状态、是否就绪 |
| `robot_scan_tool` | 扫描 UART / RS485；可选 WiFi / BLE |
| `robot_name_tool` | 扫描并连接；支持 `port`、`model`、`link`、`address`、`force_rescan` |
| `robot_close_tool` | 会话结束后关闭连接（UART / RS485 / WiFi / BLE） |
| `robot_serial_close_tool` | `robot_close_tool` 的兼容别名 |

**UART 示例：**

```json
{
  "port": "COM8",
  "model": "Mirobot",
  "link": "uart"
}
```

**RS485 示例：**

```json
{
  "port": "COM4",
  "model": "Mirobot",
  "link": "rs485",
  "address": 1
}
```

**WiFi 示例（仅 MiroMax）：**

```json
{
  "port": "192.168.4.1",
  "model": "MiroMax",
  "link": "wifi"
}
```

**BLE 示例（仅 MiroMax，需先安装蓝牙依赖）：**

```json
{
  "port": "ExBox-XXXX",
  "model": "MiroMax",
  "link": "ble"
}
```

### 运动与控制

| 工具 | 说明 |
|------|------|
| `robot_zero_tool` | 回到关节零位 |
| `robot_homing_tool` | Homing（`mode` 默认 8）；可选 `restart=true` |
| `robot_writecoordinate_tool` | 笛卡尔运动；可只传要改的轴；可选 `motion` / `position` |
| `robot_writeangle_tool` | 关节运动；可只传要改的关节；可选 `d` / `position` |
| `robot_writeexpand_tool` | 滑台 / 第 7 轴 |
| `robot_speed_tool` | 速度 0–4000；一般用 4000；非精细运动尽量不要低于 1000 |
| `robot_sendMsg_tool` | 原始 G 代码 |
| `robot_runFile_tool` | 离线程序；单次执行会等到机械臂重新 Idle；`loop=true` 等到开始运行 |
| `robot_stop_tool` | 取消当前运动 |
| `robot_restart_tool` | 重启控制器 |

### 末端执行器

| 工具 | 参数 | 说明 |
|------|------|------|
| `robot_gripper_open_tool` | 可选 `pin` / `speed` | 张开夹爪；按机型映射数值 |
| `robot_gripper_close_tool` | 可选 `pin` / `speed` | 闭合夹爪；Mirobot 系列=0，MiroMax=2 |
| `robot_gripper_tool` | `num`，可选 `pin` / `speed` | 原始数值。Mirobot 系列：0=闭合，1=张开，2=半开。MiroMax 电动夹爪：0=断电，1=张开，2=闭合 |
| `robot_pump_on_tool` | 可选 `pin` | 打开气泵/吸盘 |
| `robot_pump_off_tool` | 可选 `pin` | 关闭气泵/吸盘 |
| `robot_pump_tool` | `num`，可选 `pin` | 原始数值。MiroMax 映射到 `pump_suction` |
| `robot_miromax_pump_gripper_tool` | `num`，可选 `pin` | MiroMax 气动夹爪：0=断电，1=张开，2=闭合 |
| `robot_miromax_soft_gripper_tool` | `num`，可选 `pin` | MiroMax 软夹爪：0=断电，1=张开，2=闭合 |
| `robot_miromax_auto_swap_tool` | `num` | MiroMax 自动换头：0=打开，1=闭合 |
| `robot_pwm_write_tool` | `num`，可选 `pin` | 末端 PWM/模拟量输出。Mirobot 系列 0–1000，MiroMax 0–100 |

### 查询

| 工具 | 说明 |
|------|------|
| `robot_get_State_tool` | 运行状态 |
| `robot_get_Status_tool` | 完整状态字典 |
| `robot_getAngle_tool` | 轴角度，**从 1 开始**（`1`=第 1 轴） |
| `robot_getcoordinate_tool` | 坐标分量，**从 1 开始**（`1`=X … `6`=RZ） |
| `robot_getpump_tool` | 吸盘状态；无专用接口时回读状态字段 |
| `robot_getmode_tool` | 运动模式；无专用接口时回读状态字段 |
| `robot_version_tool` | 固件版本（UART） |
| `robot_read_file_tool` | 读取离线程序 |

### MCP Prompt

| Prompt | 说明 |
|--------|------|
| `robot_workflow_prompt` | 引导 AI 按安全流程操作 |

### MCP Resources

| Resource | 说明 |
|----------|------|
| `robot://status` | 当前连接、就绪状态和位姿 |
| `robot://capabilities` | 支持的机型、链路和末端语义 |
| `robot://workflow` | 安全操作流程说明 |

## 返回格式

所有工具统一返回结构化结果：

```json
{"ok": true, "message": "✅ OK", "data": {}}
```

```json
{"ok": false, "error": "Not connected. ..."}
```

- 成功：`ok=true`
- 失败：`ok=false`，原因在 `error`
- 查询类结果放在 `data`

SDK 异常（超时、状态错误、链路错误、参数错误）会转成上述失败结果。

## 故障排查

1. **扫不到 UART 口**：SDK UART 过滤为 VID `303A` / PID `1001`。若为空，会回退扫描全部 COM 口，也可直接指定 `port`。
2. **型号识别错误**：在 `robot_name_tool` 中强制指定 `model`。
3. **RS485**：设置 `link="rs485"` 和 `address`，默认地址为 `1`。
4. **修改代码后未生效**：重新加载 MCP 服务器，或重启 MCP 客户端。
5. **多指令冲突**：等待 `ok=true` 且 `data.ready=true` 后再发下一条。
6. **上电或重新打开 USB 后出现 Alarm**：调用 `robot_homing_tool`。关闭连接请用 `robot_close_tool`，不要直接杀掉进程断开端口。
7. **MCP 重复启动**：同一客户端里只保留一份 `wlkata` 配置，避免同时启动多个服务进程。

## 项目结构

```
Wlkata-MCP/
├── main.py
├── pyproject.toml
├── uv.lock
├── README.md
└── README.zh-CN.md
```

## 依赖

- [FastMCP](https://github.com/jlowin/fastmcp)
- [pyserial](https://pythonhosted.org/pyserial/)
- [wlkatapython](https://pypi.org/project/wlkatapython/) 1.0.0

## 安全提示

- 发送运动指令前确认工作空间无障碍
- 异常时优先使用 `robot_stop_tool`
- `Alarm` 时先调用 `robot_homing_tool`
- 一次会话中保持连接，结束时用 `robot_close_tool` 关闭
- `robot_sendMsg_tool` 可发送任意 G 代码，请谨慎使用
- 测试时先小幅度移动
- 速度取值 0–4000，一般用 4000；除非精细运动，尽量不要小于 1000
