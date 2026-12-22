# modbus-rtu-crc16-sim

A lightweight Modbus RTU frame parser, CRC-16 engine and virtual VFD slave
in C++17, with no external dependencies.

## Features
- Bitwise CRC-16/MODBUS (`0xA001`, init `0xFFFF`)
- Function codes `0x03` (Read Holding Registers) and `0x06` (Write Single Register)
- Exception responses `0x01`, `0x02`, `0x03`
- CRC, length and slave ID validation, plus broadcast handling

## Frame Format

| Frame | Slave ID | Function | Data | CRC (lo, hi) |
|---|---|---|---|---|
| Read request | 1 B | `03` | Address (2), Quantity (2) | 2 B |
| Read response | 1 B | `03` | Byte count (1), Values (2×N) | 2 B |
| Write request/echo | 1 B | `06` | Address (2), Value (2) | 2 B |
| Exception | 1 B | Function \| `0x80` | Exception code (1) | 2 B |

Data fields are big-endian. The CRC is sent low byte first.

## Register Map

| Address | Register | Access | Unit |
|---|---|---|---|
| `0x0000` | Drive status | R | 0 stopped, 1 running |
| `0x0001` | Motor frequency | R | 0.01 Hz |
| `0x0002` | Fault code | R | 0 = none |
| `0x0003` | Frequency setpoint | R/W | 0.01 Hz (max 5000) |

Writes to read-only registers return `0x02` (a design choice of this simulator).

## Build and Run

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
./build/modbus_sim
```

With Visual Studio generators, add `--config Debug` to the build command,
`-C Debug` to `ctest`, and run `build\Debug\modbus_sim.exe`.

## Sample Output

```text
[1] Write setpoint = 45.00 Hz (0x06)
  TX: 01 06 00 03 11 94 74 35
  RX: 01 06 00 03 11 94 74 35
  Status: OK
[2] Read 4 holding registers (0x03)
  TX: 01 03 00 00 00 04 44 09
  RX: 01 03 08 00 01 11 94 00 00 11 94 BA 74
  Status: OK
  Decoded: status=1, freq=45.00 Hz, fault=0, setpoint=45.00 Hz
[3] Corrupted write frame
  TX: 01 06 00 03 11 95 74 35
  RX: (no response)
  Status: REJECTED (bad CRC)
[4] Read out-of-range address 0x0010
  TX: 01 03 00 10 00 01 85 CF
  RX: 01 83 02 C0 F1
  Status: EXCEPTION
[5] Write out-of-range address 0x0010
  TX: 01 06 00 10 00 01 49 CF
  RX: 01 86 02 C3 A1
  Status: EXCEPTION
```

## Key Engineering Concepts Demonstrated
- **Bitwise math:** the CRC loop is a software model of a linear feedback
  shift register (shift and XOR), directly relevant to digital logic design.
- **Endianness:** explicit byte packing, independent of the host CPU.
- **Protocol parsing:** validate length, CRC and address before acting.
- **Defensive embedded design:** overflow-safe bounds checks, read-only
  registers and silent rejection of bad frames.
- **Testing:** known CRC vectors and exhaustive single-bit error injection.

## Scope
This is a byte-level simulator. It does not model UART transport or the
3.5-character inter-frame timing of Modbus RTU.