# STM_G431_V0 - No-RTOS FOC Motion Controller + Python GUI

This project now contains:

- Firmware architecture with explicit stages (`IDLE -> ALIGN -> RUN -> FAULT`)
- FOC current loop (`d/q` PI), motion loop (torque/speed/position)
- Current/voltage protections (`overcurrent`, `over/under-voltage`, `I2T`)
- UART text protocol for command + telemetry
- Python GUI for live current/position visualization and motion commands
- Event stream (`EVT`) for explicit stage transitions during runtime

## Firmware flow

- `Src/main.c` runs a simple super-loop (no RTOS)
- `Src/app.c` orchestrates each control step:
  1. Read measurements
  2. Parse serial commands
  3. Update motion references
  4. Run FOC
  5. Apply protections
  6. Send telemetry

## Serial protocol

Controller accepts lines ending with `\n`:

- `ENABLE 1` / `ENABLE 0`
- `MODE TORQUE|SPEED|POSITION`
- `TORQUE <value>`
- `SPEED <value>`
- `POSITION <value>`
- `LIMIT_SPEED <value>`
- `LIMIT_ACCEL <value>`
- `STOP`
- `CLEAR_FAULT`

Telemetry line format:

- `TEL state=<n> state_name=<IDLE|ALIGN|RUN|FAULT> fault=<mask> pos=<rad> spd=<rad_s> ia=<A> ib=<A> ic=<A> id=<A> iq=<A> id_ref=<A> iq_ref=<A> vbus=<V>`

Event line format:

- `EVT boot=1 state=IDLE`
- `EVT state=<IDLE|ALIGN|RUN|FAULT> fault=<mask>`

## Build / flash

1. Configure and build the CMake preset (`Debug` or `Release`) from VS Code CMake Tools.
2. Flash `STM_G431_V0.elf` using your preferred ST-LINK workflow.

Quick flash command (PowerShell):

```powershell
./scripts/flash_stlink.ps1
```

## Python GUI

From `gui` folder:

```powershell
pip install -r requirements.txt
python controller_gui.py
```

Or from project root:

```powershell
./scripts/open_uart_gui.ps1
```

Then:

1. Select COM port and connect (`115200` baud)
2. Click `Enable`
3. Choose mode and target
4. Click `Apply`
5. Watch `Iq` and `Position` live plots

## Important hardware note

The project includes a communication-ready no-RTOS control stack and a register-level UART implementation in `Src/board_if.c` on PA2/PA3 (`USART2`, 115200, 8N1).

Current sensing + PWM power-stage mapping is still intentionally simplified and must be finalized in `Src/board_if.c` (TIM1 + ADC injected + protection break) to match your exact motor and sensing topology.
