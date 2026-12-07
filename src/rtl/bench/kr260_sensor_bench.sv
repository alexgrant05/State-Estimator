`timescale 1ns/1ps
`default_nettype none

// Standalone acquisition and ILA probes; not the flight transport.
/* verilator lint_off PINCONNECTEMPTY */
module kr260_sensor_bench (
    input  wire clk, rst_n,
    output wire bno_cs_n, bno_mosi, bno_sclk, bno_wake_n, bno_rst_n,
    input  wire bno_miso, bno_intn,
    output wire adxl_cs_n, adxl_mosi, adxl_sclk,
    input  wire adxl_miso, adxl_int1,
    output wire bmp_cs_n, bmp_mosi, bmp_sclk,
    input  wire bmp_miso, bmp_int,
    output wire gnss_cs_n, gnss_mosi, gnss_sclk,
    input  wire gnss_miso, gnss_timepulse,
    output wire pps_pulse,
    output wire [7:0] health,
    output wire [7:0] events,
    output logic [31:0] bno_accel_count, bno_gyro_count, adxl_count, bmp_count, gnss_count, pps_count,
    output wire [95:0] bno_sample,
    output wire [47:0] adxl_sample, bmp_sample,
    output logic [31:0] gnss_sample
);
    wire [63:0] ticks;
    timebase_counter u_time (.clk(clk), .rst_n(rst_n), .time_ticks(ticks));

    wire bno_a, bno_g, bno_init, bno_fault;
    bno085_ctrl u_bno (
        .clk(clk), .rst(!rst_n), .cs_n(bno_cs_n), .sclk(bno_sclk),
        .mosi(bno_mosi), .miso(bno_miso), .intn(bno_intn),
        .ps0_wake_n(bno_wake_n), .rst_n(bno_rst_n),
        .accel_valid(bno_a), .accel_x(bno_sample[95:80]), .accel_y(bno_sample[79:64]),
        .accel_z(bno_sample[63:48]), .accel_ts(), .accel_status(), .accel_seq(),
        .gyro_valid(bno_g), .gyro_x(bno_sample[47:32]), .gyro_y(bno_sample[31:16]),
        .gyro_z(bno_sample[15:0]), .gyro_temp(), .gyro_ts(), .gyro_status(), .gyro_seq(),
        .mag_valid(), .mag_x(), .mag_y(), .mag_z(), .mag_ts(), .mag_status(), .mag_seq(),
        .init_done(bno_init), .fault(bno_fault), .fault_cause(), .fault_pc(),
        .reinit_count(), .reset_complete_count(), .unknown_id_count(), .cont_drop_count(),
        .trunc_count(), .last_chan(), .last_len(), .granted_accel_us(), .granted_gyro_us(),
        .granted_mag_us()
    );

    wire adxl_v, adxl_init, adxl_fault;
    adxl375_ctrl #(
        .BW_RATE(8'h0f), .CLK_DIV(40), .REARM_CYCLES(10_000), .INT_TIMEOUT_CYCLES(1_000_000)
    ) u_adxl (
        .clk(clk), .rst(!rst_n), .cs_n(adxl_cs_n), .sclk(adxl_sclk),
        .mosi(adxl_mosi), .miso(adxl_miso), .int1(adxl_int1), .sample_valid(adxl_v),
        .accel_x(adxl_sample[47:32]), .accel_y(adxl_sample[31:16]), .accel_z(adxl_sample[15:0]),
        .init_done(adxl_init), .fault(adxl_fault), .fault_cause(), .fault_pc(),
        .fault_rdata(), .reinit_count()
    );

    wire bmp_v, bmp_init, bmp_fault, bmp_start, bmp_hold, bmp_busy, bmp_rx_v;
    wire [7:0] bmp_tx, bmp_rx;
    spimaster #(.CLOCK_DIVIDE(100), .CPOL(1), .CPHA(1)) u_bmp_spi (
        .sys_clk(clk), .rst(!rst_n), .start(bmp_start), .tx_data(bmp_tx), .hold_cs(bmp_hold),
        .busy(bmp_busy), .rx_data(bmp_rx), .rx_valid(bmp_rx_v),
        .cs_n(bmp_cs_n), .sclk(bmp_sclk), .mosi(bmp_mosi), .miso(bmp_miso)
    );
    bmp581_controller #(.SENSOR_ID(8'd3)) u_bmp (
        .sys_clk(clk), .rst(rst_n), .timestamp_now(ticks), .bmp_int(bmp_int),
        .bus_req(), .bus_gnt(1'b1), .spi_start(bmp_start), .spi_tx_data(bmp_tx),
        .spi_hold_cs(bmp_hold), .spi_busy(bmp_busy), .spi_rx_data(bmp_rx), .spi_rx_valid(bmp_rx_v),
        .sample_valid(bmp_v), .sample_sensor_id(), .sample_seq(), .sample_timestamp(),
        .sample_press_raw(bmp_sample[47:24]), .sample_temp_raw(bmp_sample[23:0]), .sample_flags(),
        .init_done(bmp_init), .fault(bmp_fault), .fault_code(), .fault_count(),
        .drdy_timeout_count(), .overrun_count()
    );

    wire gnss_v, gnss_bad, gnss_rx_v;
    wire [7:0] gnss_rx, gnss_class, gnss_id;
    wire [15:0] gnss_len;
    gnss_spi_engine u_gnss (
        .clk(clk), .rst_n(rst_n),
        .cs_n(gnss_cs_n), .sclk(gnss_sclk), .mosi(gnss_mosi), .miso(gnss_miso),
        .cfg_cmd_data(8'h00), .cfg_cmd_valid(1'b0), .cfg_cmd_ready(), .cfg_cmd_last(1'b0),
        .poll_enable(1'b1), .rx_byte(gnss_rx), .rx_byte_valid(gnss_rx_v), .engine_busy()
    );
    ubx_frame_sync u_ubx (
        .clk(clk), .rst_n(rst_n), .byte_in(gnss_rx), .byte_in_valid(gnss_rx_v),
        .payload_byte(), .payload_byte_valid(), .payload_byte_last(),
        .msg_class(gnss_class), .msg_id(gnss_id), .msg_length(gnss_len),
        .frame_sof(), .frame_done(gnss_v), .checksum_fail(gnss_bad)
    );
    async_event_capture u_pps (
        .clk(clk), .rst_n(rst_n), .async_event(gnss_timepulse), .time_ticks(ticks),
        .event_valid(pps_pulse), .event_ready(1'b1), .event_timestamp(),
        .overflow_sticky(), .overflow_count()
    );

    wire gnss_good = gnss_v && !gnss_bad;
    wire nav_pvt = gnss_good && gnss_class == 8'h01 && gnss_id == 8'h07;
    assign health = {2'b0, bmp_fault, adxl_fault, bno_fault, bmp_init, adxl_init, bno_init};
    assign events = {nav_pvt, gnss_v && gnss_bad, pps_pulse, gnss_good,
                     bmp_v, adxl_v, bno_g, bno_a};

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            bno_accel_count <= '0;
            bno_gyro_count <= '0;
            adxl_count <= '0;
            bmp_count <= '0;
            gnss_count <= '0;
            pps_count <= '0;
            gnss_sample <= '0;
        end else begin
            if (bno_a) bno_accel_count <= bno_accel_count + 1'b1;
            if (bno_g) bno_gyro_count <= bno_gyro_count + 1'b1;
            if (adxl_v) adxl_count <= adxl_count + 1'b1;
            if (bmp_v) bmp_count <= bmp_count + 1'b1;
            if (gnss_good) begin
                gnss_count <= gnss_count + 1'b1;
                gnss_sample <= {gnss_class, gnss_id, gnss_len};
            end
            if (pps_pulse) pps_count <= pps_count + 1'b1;
        end
    end
endmodule
/* verilator lint_on PINCONNECTEMPTY */
`default_nettype wire
