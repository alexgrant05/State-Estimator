# Sourced inside the KR260 block design when --sensor-bench is selected.
create_bd_cell -type module -reference kr260_sensor_bench sensor_bench
set clk [get_bd_pins zynq_ultra_ps_e_0/pl_clk0]
connect_bd_net $clk [get_bd_pins sensor_bench/clk]
connect_bd_net [get_bd_pins pl_reset_sync/peripheral_aresetn] [get_bd_pins sensor_bench/rst_n]
connect_bd_net [get_bd_pins sensor_bench/pps_pulse] [get_bd_pins state_estimator_registers_0/pps_pulse]

foreach {direction names} {
    O {bno_cs_n bno_mosi bno_sclk bno_wake_n bno_rst_n adxl_cs_n adxl_mosi adxl_sclk
       bmp_cs_n bmp_mosi bmp_sclk gnss_cs_n gnss_mosi gnss_sclk}
    I {bno_miso bno_intn adxl_miso adxl_int1 bmp_miso bmp_int gnss_miso gnss_timepulse}
} {
    foreach name $names {
        connect_bd_net [create_bd_port -dir $direction $name] [get_bd_pins sensor_bench/$name]
    }
}

create_bd_cell -type ip -vlnv xilinx.com:ip:ila:6.2 sensor_ila
# Vivado BASIC permits at most five probes. Pack signals in documented MSB-first groups.
set probes {
    {health 8 events 8}
    {bno_accel_count 32 bno_gyro_count 32 adxl_count 32}
    {bmp_count 32 gnss_count 32 pps_count 32}
    {bno_sample 96}
    {adxl_sample 48 bmp_sample 48 gnss_sample 32}
}
set_property CONFIG.C_MONITOR_TYPE Native [get_bd_cells sensor_ila]
set_property CONFIG.C_NUM_OF_PROBES [llength $probes] [get_bd_cells sensor_ila]
set props [list CONFIG.C_DATA_DEPTH 1024]
set i 0
foreach group $probes {
    set fields {}
    foreach {name width} $group {
        set fields [linsert $fields 0 [list $name $width]]
    }
    if {[llength $fields] == 1} {
        lassign [lindex $fields 0] name width
        lappend props CONFIG.C_PROBE${i}_WIDTH $width
        lappend probe_sources [get_bd_pins sensor_bench/$name]
        incr i
        continue
    }
    set packer [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 ila_pack_$i]
    set_property CONFIG.NUM_PORTS [llength $fields] $packer
    set j 0
    set total 0
    foreach field $fields {
        lassign $field name width
        set_property CONFIG.IN${j}_WIDTH $width $packer
        connect_bd_net [get_bd_pins sensor_bench/$name] [get_bd_pins ila_pack_$i/In$j]
        incr total $width
        incr j
    }
    lappend props CONFIG.C_PROBE${i}_WIDTH $total
    lappend probe_sources [get_bd_pins ila_pack_$i/dout]
    incr i
}
set_property -dict $props [get_bd_cells sensor_ila]
connect_bd_net $clk [get_bd_pins sensor_ila/clk]
set i 0
foreach probe_source $probe_sources {
    connect_bd_net $probe_source [get_bd_pins sensor_ila/probe$i]
    incr i
}
