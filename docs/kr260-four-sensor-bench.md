# KR260 four-sensor bench test

Use the carrier silkscreen labels J2, J18, J19 and J20. These are physical
header numbers, not Vivado GPIO indices or Digilent logical pin numbers.
Viewed by pin number, the two rows are 1/3/5/7/9/11 and 2/4/6/8/10/12.
Locate the pin 1 marking before wiring.

| KR260 pin | J2: BNO085 | J18: ADXL375 | J19: BMP581 | J20: ZED-F9P |
| --- | --- | --- | --- | --- |
| 1 | CSN | CS | CSB | SPI_CS_N |
| 2 | H_INTN | INT1 | INT / DRDY | TIMEPULSE / PPS |
| 3 | MOSI / DI / SA0 | SDI / SDA | SDI / SDA | SPI_SDI / RXD |
| 4 | PS0 / WAKE | NC | NC | NC |
| 5 | MISO / SDA | SDO | SDO | SPI_SDO / TXD |
| 6 | RESETN | NC | NC | NC |
| 7 | SCLK / SCL | SCLK / SCL | SCK / SCL | SPI_CLK |
| 8 | NC | NC | NC | NC |
| 9 or 10 | GND | GND | GND | GND |
| 11 or 12 | 3.3 V if compatible | 3.3 V if compatible | 3.3 V if compatible | Leave open with external power |

MOSI is FPGA out, MISO is FPGA in. Breakout labels can differ; use the
breakout schematic to identify the module signals and its correct supply pin.
Wire with power off. Remove the old J2 pin 1 LED and resistor. Do not load the
old LED image with the sensor harness connected. All signals
must be 3.3 V compatible. The KR260 Pmod specification is 3.3 V, 100 mA
per port. Use a separate regulated supply sized for the ZED-F9P breakout and
antenna, with common ground to J20; do not tie two power outputs together.

- BNO085: strap PS1 and BOOTN high for SPI and normal boot; route PS0/WAKE and
  RESETN to the FPGA. Do not strap PS0 to a supply as well as driving it from J2.
- ADXL375 and BMP581: use four-wire SPI and wire the interrupt even if the
  breakout also exposes a second interrupt or uses I2C by default.
- ZED-F9P: select SPI with D_SEL low before power-up. The bench polls in SPI
  mode 0 at 1 MHz and does not configure the receiver. Preconfigure and save
  UBX output (at least NAV-PVT) on the **SPI port**, using a separate
  supported configuration interface, before expecting UBX frames here.
  Connect a suitable antenna for fix and TIMEPULSE testing. RESET_N,
  SAFEBOOT_N and TX_READY are not wired for this bench.

Pin routing references: [AMD carrier board definition](https://github.com/Xilinx/XilinxBoardStore/blob/2022.2/boards/Xilinx/kr260_carrier/1.0/board.xml),
[AMD SOM pin file](https://github.com/Xilinx/XilinxBoardStore/blob/2022.2/boards/Xilinx/kr260_som/1.1/part0_pins.xml),
[AMD connector numbering example](https://xilinx.github.io/kria-apps-docs/kr260/build/html/docs/gps_1588_ptp/src/app_deployment.html),
[AMD Pmod power limits](https://docs.amd.com/r/en-US/ug1092-kr260-starter-kit/Powering-the-Starter-Kit-and-Power-Budgets),
[CEVA BNO08x SPI wiring](https://www.ceva-ip.com/wp-content/uploads/2019/09/BNO080-BNO085-Migration-Guide.pdf),
and [u-blox integration manual](https://content.u-blox.com/sites/default/files/ZED-F9P_IntegrationManual_UBX-18010802.pdf).

## Build and verify

From the repository root:

```sh
vivado -mode batch -source build.tcl -tclargs --sensor-bench
vivado -mode batch -source tools/vivado_build.tcl -tclargs --sensor-bench
```

Use the reported bitstream and matching `.ltx` in Vivado Hardware Manager.
Run with an initialized PS and active 100 MHz PL clock. Make sure Linux's
FPGA Manager is not replacing the bench bitstream with the normal image.
No flight hardware is needed or should be attached.

ILA fields are listed from most to least significant in each probe:

| Probe | Fields |
| --- | --- |
| 0 | Health (8 bits), then events (8 bits) |
| 1 | BNO accel, BNO gyro, ADXL counters (each 32 bits) |
| 2 | BMP, good UBX, PPS counters (each 32 bits) |
| 3 | BNO accel XYZ, BNO gyro XYZ (each axis 16 bits) |
| 4 | ADXL XYZ (16 bits each), BMP pressure (24), temperature (24), last good UBX class (8), ID (8), payload length (16) |

Health bits 0–2 mean BNO/ADXL/BMP initialized and bits 3–5 mean their
respective faults. Event bits 0–7 are BNO accel, BNO gyro, ADXL, BMP,
good UBX, PPS, bad UBX, and NAV-PVT. Compare two captures taken several
seconds apart to confirm that all six counters advance concurrently.

Bring up one sensor at a time, then connect all four with power off and repeat.
Check roughly 500 Hz BNO accel, 400 Hz BNO gyro, 3200 Hz ADXL,
50 Hz BMP, and the configured GNSS and PPS rates. Check that tilting the
accelerometers changes their axes, that the BMP reports plausible ambient
pressure and temperature, that good UBX frames arrive, and that PPS keeps
advancing. Arm an ILA trigger on event bit 6 to catch a bad UBX frame.
On the existing Linux control path,
the bench also drives the ABI PPS capture registers. This is an acquisition
test; it does not test packetization, DMA logging, or the estimator.
