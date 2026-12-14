`timescale 1ns/1ps

module tb_spi_status;
    localparam real SPI_HALF_PERIOD = 11.765;
    localparam [63:0] MIC_META = 64'hd721_9c35_624f_e8b0;
    localparam [15:0] ACCEPTED_SEQUENCE = 16'h5aa5;

    reg fpga_clk_8m = 1'b0;
    reg fpga_cs_n = 1'b1;
    reg spi1_sck = 1'b0;
    reg spi1_mosi = 1'b0;
    wire spi1_miso;
    reg [127:0] status_pattern;
    integer bit_position, layout;

    always #7.8125 fpga_clk_8m = ~fpga_clk_8m;

    umh_fpga_top dut (
        .fpga_clk_8m(fpga_clk_8m), .fpga_cs_n(fpga_cs_n),
        .spi1_sck(spi1_sck), .spi1_mosi(spi1_mosi), .spi1_miso(spi1_miso),
        .us_tx(), .rgb_data(), .mic_clk(), .mic_data_0(1'b0), .mic_data_1(1'b0),
        .spi_mic_cs_n(1'b1), .spi_mic_sck(1'b0), .spi_mic_miso()
    );

    task spi_select;
        #80 fpga_cs_n = 1'b0;
    endtask

    task spi_deselect;
        begin
            #(SPI_HALF_PERIOD) fpga_cs_n = 1'b1;
            #1;
            if (spi1_miso !== 1'bz) $fatal(1, "SPI MISO must be high impedance outside CS");
        end
    endtask

    task spi_bit(input tx, output rx);
        begin
            spi1_mosi = tx;
            #(SPI_HALF_PERIOD) rx = spi1_miso;
            spi1_sck = 1'b1;
            #(SPI_HALF_PERIOD) spi1_sck = 1'b0;
        end
    endtask

    task spi_byte(input [7:0] tx, output [7:0] rx);
        integer n;
        begin
            for (n = 7; n >= 0; n = n - 1) spi_bit(tx[n], rx[n]);
        end
    endtask

    task check_reply(input [7:0] command, input integer bit_count);
        reg [127:0] expected_status;
        reg expected_bit, actual_bit;
        integer n;
        begin
            spi_select;
            expected_status = status_pattern;
            for (n = 0; n < bit_count; n = n + 1) begin
                if (n == 3) status_pattern = ~expected_status;
                spi_bit(n < 8 ? command[7-n] : n == 15, actual_bit);
                if (n < 128) expected_bit = expected_status[127-n];
                else if (command == 8'h16) expected_bit = 1'b0;
                else expected_bit = MIC_META[191-n];
                if (actual_bit !== expected_bit)
                    $fatal(1, "SPI command %02h bit %0d: expected %b, received %b",
                           command, n, expected_bit, actual_bit);
            end
            spi_deselect;
        end
    endtask

    task write_header(input [7:0] command, input [1:0] flags, input [15:0] extension);
        reg [7:0] tx, ignored;
        integer n;
        begin
            for (n = 0; n < 36; n = n + 1) begin
                case (n)
                    0:  tx = command;
                    1:  tx = 8'h01;
                    18: tx = {6'd0, flags};
                    34: tx = extension[7:0];
                    35: tx = extension[15:8];
                    default: tx = 8'd0;
                endcase
                spi_byte(tx, ignored);
            end
        end
    endtask

    task check_length(input phase_only, input [1:0] flags, input [15:0] extension);
        reg [8:0] expected_last;
        begin
            expected_last = (36 + (phase_only ? 84 : flags[0] ? 168 : 0) +
                             (flags[1] ? 12 : 0) + extension - 1) % 512;
            spi_select;
            write_header(phase_only ? 8'h1b : 8'h01, flags, extension);
            if (dut.expected_valid !== 1'b1 || dut.spi_expected_last !== expected_last)
                $fatal(1, "SPI length: phase=%b flags=%b ext=%04h expected last=%0d, received %0d",
                       phase_only, flags, extension, expected_last, dut.spi_expected_last);
            spi_deselect;
        end
    endtask

    task check_config_extension(input [15:0] extension, input invalid);
        reg [7:0] ignored;
        begin
            spi_select;
            write_header(8'h14, 2'b00, extension);
            repeat (6) spi_byte(8'd0, ignored);
            if (dut.invalid_frame_spi !== invalid)
                $fatal(1, "SPI extension %04h: expected invalid=%b, received %b",
                       extension, invalid, dut.invalid_frame_spi);
            spi_deselect;
        end
    endtask

    task write_feed(input integer count);
        reg [7:0] ignored;
        begin
            spi_select;
            spi_byte(8'h1a, ignored);
            spi_byte(8'h01, ignored);
            repeat (count) spi_byte(8'h6c, ignored);
            spi_deselect;
        end
    endtask

    task check_fill(input [9:0] expected_fill);
        reg [7:0] reply [0:15];
        integer n;
        begin
            spi_select;
            for (n = 0; n < 16; n = n + 1)
                spi_byte(n < 2 ? 8'h01 : 8'h00, reply[n]);
            spi_deselect;
            if (reply[0] !== 8'h01 || {reply[13], reply[12]} !== ACCEPTED_SEQUENCE || reply[15] !== 8'd0)
                $fatal(1, "SPI status version, accepted sequence, or reserved byte changed");
            if (reply[1] !== expected_fill[7:0] || reply[14] !== {6'd0, expected_fill[9:8]})
                $fatal(1, "SPI fill %0d: byte 1=%02h, byte 14=%02h", expected_fill, reply[1], reply[14]);
        end
    endtask

    initial begin
        force dut.status_word = status_pattern;
        force dut.mic_meta_word = MIC_META;
        status_pattern = 128'h01a3_0100_0000_0470_7856_3412_5aa5_c000;
        check_reply(8'h01, 192);
        check_reply(8'h01, 5);
        check_reply(8'h16, 136);
        for (bit_position = 0; bit_position < 128; bit_position = bit_position + 1) begin
            status_pattern = 128'd1 << bit_position;
            check_reply(8'h01, 128);
        end
        release dut.mic_meta_word;
        release dut.status_word;
        $display("PASS: 42.5 MHz SPI status bit order, CS snapshot, abort, and payload boundary");

        for (layout = 0; layout < 8; layout = layout + 1) begin
            check_length(layout[2], layout[1:0], 16'h0000);
            check_length(layout[2], layout[1:0], 16'h0020);
            check_length(layout[2], layout[1:0], 16'h0100);
            check_length(layout[2], layout[1:0], 16'hffff);
        end
        check_config_extension(16'h0206, 1'b1);
        check_config_extension(16'h0006, 1'b0);
        $display("PASS: SPI header layouts, wrapped length, and extension validation");

        force dut.accepted_sequence = ACCEPTED_SEQUENCE;
        write_feed(255);
        check_fill(10'd255);
        write_feed(2);
        check_fill(10'd257);
        write_feed(255);
        check_fill(10'd512);
        write_feed(171);
        check_fill(10'd683);
        write_feed(171);
        check_fill(10'd854);
        $display("PASS: SPI 10-bit FIFO fill at 255, 257, 512, 683, and 854");
        $finish;
    end
endmodule
