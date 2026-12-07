# Physical numbers on the KR260 2x6 headers. Signal rows are 1/3/5/7 and 2/4/6/8.
# J2: BNO085
set_property -dict {PACKAGE_PIN H12 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports bno_cs_n]
set_property -dict {PACKAGE_PIN E10 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports bno_mosi]
set_property -dict {PACKAGE_PIN D10 IOSTANDARD LVCMOS33} [get_ports bno_miso]
set_property -dict {PACKAGE_PIN C11 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports bno_sclk]
set_property -dict {PACKAGE_PIN B10 IOSTANDARD LVCMOS33 PULLTYPE PULLUP} [get_ports bno_intn]
set_property -dict {PACKAGE_PIN E12 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports bno_wake_n]
set_property -dict {PACKAGE_PIN D11 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports bno_rst_n]
# J18: ADXL375
set_property -dict {PACKAGE_PIN J11 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports adxl_cs_n]
set_property -dict {PACKAGE_PIN J10 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports adxl_mosi]
set_property -dict {PACKAGE_PIN K13 IOSTANDARD LVCMOS33} [get_ports adxl_miso]
set_property -dict {PACKAGE_PIN K12 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports adxl_sclk]
set_property -dict {PACKAGE_PIN H11 IOSTANDARD LVCMOS33 PULLTYPE PULLDOWN} [get_ports adxl_int1]
# J19: BMP581
set_property -dict {PACKAGE_PIN AE12 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports bmp_cs_n]
set_property -dict {PACKAGE_PIN AF12 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports bmp_mosi]
set_property -dict {PACKAGE_PIN AG10 IOSTANDARD LVCMOS33} [get_ports bmp_miso]
set_property -dict {PACKAGE_PIN AH10 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports bmp_sclk]
set_property -dict {PACKAGE_PIN AF11 IOSTANDARD LVCMOS33 PULLTYPE PULLDOWN} [get_ports bmp_int]
# J20: ZED-F9P
set_property -dict {PACKAGE_PIN AC12 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports gnss_cs_n]
set_property -dict {PACKAGE_PIN AD12 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports gnss_mosi]
set_property -dict {PACKAGE_PIN AE10 IOSTANDARD LVCMOS33 PULLTYPE PULLUP} [get_ports gnss_miso]
set_property -dict {PACKAGE_PIN AF10 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports gnss_sclk]
set_property -dict {PACKAGE_PIN AD11 IOSTANDARD LVCMOS33 PULLTYPE PULLDOWN} [get_ports gnss_timepulse]
