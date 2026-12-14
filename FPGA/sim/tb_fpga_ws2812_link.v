`timescale 1ns/1ps

module tb_fpga_ws2812_link;
    localparam realtime SPI_HALF_PERIOD = 11.765;
    localparam integer RESET_CYCLES = 20000;
    localparam integer CELL_CYCLES = 80;
    localparam integer FRAME_BITS = 24;
    localparam integer EXPECTED_FRAMES = 8;
    localparam [23:0] COLOR_A = 24'hD2_6B_A5;
    localparam [23:0] COLOR_B = 24'h58_B1_C6;
    localparam [23:0] COLOR_C = 24'hA7_E2_39;
    localparam [23:0] COLOR_D = 24'hE1_58_7B;

    reg clk64 = 1'b0;
    reg fpga_cs_n = 1'b1;
    reg spi1_sck = 1'b0;
    reg spi1_mosi = 1'b0;
    wire [83:0] us_tx;
    wire rgb_data;

    reg [23:0] expected_grb [0:EXPECTED_FRAMES-1];
    realtime frame_start [0:EXPECTED_FRAMES-1];
    realtime last_spi_sample;
    integer cycles = 0;
    integer frame_count = 0;
    integer pulse_count = 0;
    integer last_rise = 0;
    integer last_fall = 0;
    integer gap_cycles, wanted_high;
    reg previous_rgb = 1'b0;

    always #7.8125 clk64 = ~clk64;

    umh_fpga_top dut (
        .fpga_clk_8m(clk64), .fpga_cs_n(fpga_cs_n),
        .spi1_sck(spi1_sck), .spi1_mosi(spi1_mosi), .spi1_miso(),
        .us_tx(us_tx), .rgb_data(rgb_data), .mic_clk(),
        .mic_data_0(1'b0), .mic_data_1(1'b0),
        .spi_mic_cs_n(1'b1), .spi_mic_sck(1'b0), .spi_mic_miso()
    );

    always @(negedge clk64) begin
        cycles = cycles + 1;
        if (us_tx !== 84'd0) $fatal(1, "LED-only traffic changed us_tx to %h", us_tx);
        if (rgb_data !== 1'b0 && rgb_data !== 1'b1) $fatal(1, "RGB_DATA is unknown");

        if (rgb_data && !previous_rgb) begin
            if (pulse_count >= EXPECTED_FRAMES * FRAME_BITS)
                $fatal(1, "unexpected WS2812 pulse after all expected frames");
            if (pulse_count % FRAME_BITS == 0) begin
                gap_cycles = cycles - last_fall;
                if (gap_cycles < RESET_CYCLES)
                    $fatal(1, "frame %0d reset low was %0d clocks", frame_count + 1, gap_cycles);
                if ((frame_count % 2) == 1 && gap_cycles > RESET_CYCLES + CELL_CYCLES + 4)
                    $fatal(1, "frame %0d repeat took %0d low clocks", frame_count + 1, gap_cycles);
                frame_start[frame_count] = $realtime;
                frame_count = frame_count + 1;
            end else if (cycles - last_rise != CELL_CYCLES) begin
                $fatal(1, "frame %0d bit %0d started after %0d clocks, expected %0d",
                       frame_count, pulse_count % FRAME_BITS, cycles - last_rise, CELL_CYCLES);
            end
            last_rise = cycles;
        end else if (!rgb_data && previous_rgb) begin
            wanted_high = expected_grb[frame_count-1][FRAME_BITS-1-(pulse_count % FRAME_BITS)] ? 40 : 20;
            if (cycles - last_rise != wanted_high)
                $fatal(1, "frame %0d GRB %06h bit %0d: high for %0d clocks, expected %0d",
                       frame_count, expected_grb[frame_count-1], pulse_count % FRAME_BITS,
                       cycles - last_rise, wanted_high);
            pulse_count = pulse_count + 1;
            last_fall = cycles;
        end
        previous_rgb = rgb_data;
    end

    task spi_byte(input [7:0] value);
        integer bit_index;
        begin
            for (bit_index = 7; bit_index >= 0; bit_index = bit_index - 1) begin
                spi1_mosi = value[bit_index];
                #(SPI_HALF_PERIOD) spi1_sck = 1'b1;
                last_spi_sample = $realtime;
                #(SPI_HALF_PERIOD) spi1_sck = 1'b0;
            end
        end
    endtask

    task send_rgb(input [7:0] command, input [23:0] grb);
        integer n;
        begin
            fpga_cs_n = 1'b0;
            #(SPI_HALF_PERIOD);
            for (n = 0; n < 36; n = n + 1) begin
                case (n)
                    0:      spi_byte(command);
                    1:      spi_byte(8'h01);
                    18:     spi_byte(8'h02);
                    31:     spi_byte(8'h0f);
                    default: spi_byte(8'd0);
                endcase
            end
            repeat (4) begin
                spi_byte(grb[15:8]);
                spi_byte(grb[23:16]);
                spi_byte(grb[7:0]);
            end
            #(SPI_HALF_PERIOD) fpga_cs_n = 1'b1;
        end
    endtask

    task check_fast_start(input integer index, input realtime command_end);
        realtime latency;
        begin
            fork : await_first_pulse
                begin
                    wait (frame_count > index);
                end
                begin
                    #1000;
                    $fatal(1, "frame %0d did not start within 1 us after qualified idle", index + 1);
                end
            join_any
            disable await_first_pulse;
            latency = frame_start[index] - command_end;
            if (latency < 0.0 || latency >= 1000.0)
                $fatal(1, "frame %0d first-pulse latency was %0.3f ns", index + 1, latency);
            $display("frame %0d first-pulse latency: %0.3f ns", index + 1, latency);
        end
    endtask

    task check_quiet_after(input integer frames);
        begin
            wait (pulse_count >= frames * FRAME_BITS);
            #330000;
            if (frame_count != frames || pulse_count != frames * FRAME_BITS || rgb_data !== 1'b0)
                $fatal(1, "expected silence after %0d frames, got %0d starts and %0d pulses",
                       frames, frame_count, pulse_count);
        end
    endtask

    initial begin
        expected_grb[0] = COLOR_A;
        expected_grb[1] = COLOR_A;
        expected_grb[2] = COLOR_B;
        expected_grb[3] = COLOR_B;
        expected_grb[4] = COLOR_C;
        expected_grb[5] = COLOR_D;
        expected_grb[6] = 24'd0;
        expected_grb[7] = 24'd0;

        check_quiet_after(0);
        send_rgb(8'h13, COLOR_A);
        check_fast_start(0, last_spi_sample);
        check_quiet_after(2);

        send_rgb(8'h10, COLOR_B);
        check_fast_start(2, last_spi_sample);
        check_quiet_after(4);

        send_rgb(8'h13, COLOR_C);
        check_fast_start(4, last_spi_sample);
        #4000;
        send_rgb(8'h10, COLOR_D);
        if (pulse_count <= 4 * FRAME_BITS || pulse_count >= 5 * FRAME_BITS)
            $fatal(1, "replacement command did not finish during frame 5");
        check_quiet_after(6);

        send_rgb(8'h13, 24'd0);
        check_fast_start(6, last_spi_sample);
        check_quiet_after(EXPECTED_FRAMES);

        $display("PASS: 42.5 MHz SPI RGB commands, eight complete GRB frames, reset gaps, in-flight update, and quiet us_tx");
        $finish;
    end

    initial begin
        #4000000;
        $fatal(1, "simulation timed out after %0d frames and %0d pulses", frame_count, pulse_count);
    end
endmodule
