`timescale 1ns/1ps

module tb_ws2812_control;
    reg clk = 1'b0;
    reg enable = 1'b0;
    reg [23:0] grb = 24'hA5_3C_96;
    wire data_out;
    wire frame_done;
    integer cycle_count = 0;
    integer frame_done_count = 0;
    integer pulse_count = 0;
    integer high_cycles = 0;
    integer frame_starts = 0;
    integer first_start_cycle = -1;
    integer second_start_cycle = -1;
    integer last_rise_cycle = -1;
    integer enable_cycle;
    reg previous_data = 1'b0;

    always #7.8125 clk = ~clk;

    ws2812_stream dut (
        .clk(clk),
        .enable(enable),
        .grb(grb),
        .data_out(data_out),
        .frame_done(frame_done)
    );

    always @(posedge clk) begin
        cycle_count = cycle_count + 1;
        if (frame_done) frame_done_count = frame_done_count + 1;
    end

    always @(negedge clk) begin
        if (data_out) begin
            if (!previous_data) begin
                if ((pulse_count % 24) == 0) begin
                    frame_starts = frame_starts + 1;
                    if (frame_starts == 1) first_start_cycle = cycle_count;
                    if (frame_starts == 2) second_start_cycle = cycle_count;
                end else if (cycle_count - last_rise_cycle != 80) begin
                    $fatal(1, "bit-cell interval was %0d clocks", cycle_count - last_rise_cycle);
                end
                last_rise_cycle = cycle_count;
            end
            high_cycles = high_cycles + 1;
        end else if (high_cycles != 0) begin
            if (high_cycles != 20 && high_cycles != 40)
                $fatal(1, "invalid WS2812 high pulse: %0d clocks", high_cycles);
            if ((high_cycles == 40) !== grb[23 - (pulse_count % 24)])
                $fatal(1, "bit %0d pulse width %0d disagrees with GRB %h",
                       pulse_count % 24, high_cycles, grb);
            pulse_count = pulse_count + 1;
            high_cycles = 0;
        end
        previous_data = data_out;
    end

    initial begin
        repeat (8) @(negedge clk);
        enable_cycle = cycle_count;
        enable = 1'b1;
        wait (frame_done_count == 1);
        if (first_start_cycle < 20000 || first_start_cycle > 20003)
            $fatal(1, "first pulse started on clock %0d after power-on", first_start_cycle);

        enable = 1'b0;
        repeat (21000) @(negedge clk);
        grb = 24'h12_E4_81;
        enable_cycle = cycle_count;
        enable = 1'b1;
        wait (frame_starts == 2);
        if (second_start_cycle - enable_cycle > 2)
            $fatal(1, "qualified idle delayed refresh by %0d clocks",
                   second_start_cycle - enable_cycle);
        wait (frame_done_count == 2);
        if (pulse_count != 48)
            $fatal(1, "expected 48 data bits, observed %0d", pulse_count);

        enable = 1'b0;
        $display("PASS: WS2812 cold-start reset, immediate idle refresh, and exact GRB pulse timings");
        $finish;
    end

    initial begin
        #2000000;
        $fatal(1, "simulation timeout");
    end
endmodule
