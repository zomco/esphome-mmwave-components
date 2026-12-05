# LD2411S 1-D mmWave Radar

The LD2411S is a 24GHz 1-D ranging radar module designed for detecting human movement and micro-movement.

## Features
- **Moving Target Detection**: up to 6.0m
- **Micro-moving Target Detection**: up to 3.5m
- **FOV**: Horizontal 45°, Vertical 20°
- **Interface**: UART 256000 bps

## Example ESPHome configuration

```yaml
uart:
  id: uart_ld2411s
  tx_pin: GPIO21
  rx_pin: GPIO20
  baud_rate: 256000

ld2411s:
  id: radar
  uart_id: uart_ld2411s
  distance:
    name: "distance"
  presence:
    name: "presence"
  moving_target:
    name: "moving target"
  micro_target:
    name: "micro target"
```

## Both sides must use the same baud rate

The ESP UART and the radar module's own baud rate must match. This project's configuration uses 256000 8N1, which equals the module's factory default.

Flashing the ESP firmware alone does not guarantee that the module's own stored communication settings are restored. The module baud rate can be changed separately, and the change survives power loss. Source: *LD2411-S Serial Communication Protocol* V1.01, pages 8–9 — set-baud-rate command `0x00A1`, selectable 9600, 19200, 38400, 57600, 115200, 230400, 256000, 460800, factory default 256000, effective after a module restart and retained without power.

Troubleshooting: if bytes reach the serial port but no valid frame appears for a long time, check that both sides agree on the communication settings before concluding the radar is faulty.

Change module settings with the official tools and documentation. This project does not scan baud rates automatically and does not rewrite the module baud rate automatically.
