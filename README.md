# Three-phase power meter on FPGA

Real-time three-phase power measurement and overload protection, with all the signal processing done in VHDL on an Intel Cyclone IV. A custom PCB conditions the sensors, the FPGA computes RMS values and active power, drives an LCD and a protection relay, and streams telemetry to a desktop HMI.

Tested on a real three-phase motor (229 V line-to-line, direct-on-line contactor starter).

| PCB | Enclosure |
|---|---|
| ![PCB](docs/img/pcb.jpg) | ![Enclosure](docs/img/enclosure.jpg) |

## Signal chain

```
ZMPT101B (V) ─┐                     ┌─ DC bias removal ─ phase delay ─┐
SCT-013 (I1) ─┼─ MCP3204 ── SPI ────┤                                 ├─ MAC engine ─ scaler ─┬─ LCD 1602
SCT-013 (I2) ─┘  12-bit ADC         └─ acquisition sequencer ─────────┘   (RMS, P)            ├─ supervisor ─ relay + LEDs
                                                                                              └─ UART ── PC HMI
```

- **Sampling:** 5039.8 S/s per channel, 84 samples per 60 Hz cycle. Each result integrates 4032 samples, exactly 48 line cycles (0.8 s), so the RMS readings have no ripple from partial cycles.
- **Power:** two-wattmeter method, P = (V<sub>A</sub> − V<sub>B</sub>)·I<sub>1</sub> + (V<sub>C</sub> − V<sub>B</sub>)·I<sub>2</sub>, accumulated with sign in a multiply-accumulate state machine. With one voltage transformer, the other phases are rebuilt with a 120° delay line; the transformer can go phase-to-neutral or phase-to-phase (`V_LINEA` generic).
- **Units in hardware:** the FPGA outputs watts, tenths of a volt and hundredths of an ampere, scaled with fixed-point constants from the board design.
- **Protection:** when |P| exceeds the limit, the relay opens the contactor and latches until RESET. The limit is set from the PC.
- **Telemetry:** a 24-byte frame every 0.8 s at 115200 8N1 with a checksum.

## RTL

| Module | |
|---|---|
| `MCP3204_SPI` | SPI master for the ADC |
| `Acquisition_Sequencer` | Cycles through the channels at a fixed rate |
| `DC_Bias_Removal` | Tracks and removes the DC offset of each channel |
| `Phase_Delay` | Rebuilds V<sub>B</sub> and V<sub>C</sub> from V<sub>A</sub> |
| `Power_MAC_Engine` | Sums of squares and active power over the window |
| `Measurement_Scaler` | Fixed-point conversion to physical units |
| `Power_Supervisor` | Overload trip, latch, relay and status LEDs |
| `LCD_Controller` | HD44780 driver, two alternating screens |
| `UART_RS232`, `Telemetry_TX`, `Limit_RX` | Serial link to the PC |

Six self-checking testbenches cover the ADC chain, a full three-phase line (including reversed sequence and an inverted transformer), the scaler, the supervisor, the UART link and the LCD:

```
make test       # GHDL
make compile    # Quartus, needs quartus_* in PATH
make flash      # USB-Blaster
```

## Desktop HMI

![HMI](docs/img/gui.png)

`gui/power_monitor.py` (Python, Tkinter, pyserial). Live values, load gauge against the limit, power trend, alarm log with acknowledge, CSV export and fine calibration against a multimeter. The layout follows ISA-101 high-performance HMI guidelines: grey background, color only for abnormal states. It has a demo mode that simulates the board, so it runs without hardware.

```
pip install pyserial
python gui/power_monitor.py
```

## Hardware

PowerMeter v3, the board that sits on top of the FPGA dev kit (RZ-EasyFPGA, EP4CE6E22C8):

- 84 × 52 mm, 2 layers, SMD assembled by JLCPCB, through-hole parts by hand
- Burden resistors and BAT54S clamps keep the ADC inputs inside the rails even with 100 A on a 30 A CT
- 3 mm clearance and a milled slot between the relay contacts and the low-voltage side (IEC 60664-1, basic insulation at 250 V)
- Gate pull-down so the relay can't close while the FPGA is configuring
- Printed enclosure with front labels and light guides for the LEDs

`hardware/` has the KiCad 10 project, Gerbers, BOM, CPL, schematic and assembly drawings, and the enclosure STLs. Wiring to the FPGA header is in [docs/wiring_es.txt](docs/wiring_es.txt) (Spanish).

## Next steps

This board is the measurement front end of [FaultLine](https://github.com/RolandoRdzC/faultline), which moves the processing to an STM32 and adds FFT-based fault detection.

## License

MIT
