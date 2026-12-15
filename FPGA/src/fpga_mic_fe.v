`timescale 1ns/1ps
module fpga_mic_fe(input wire clk, d0, d1, input wire [31:0] ticks,
    input wire period_start, swap_now, configure, fire, timeout, seek, advance, read_done,
    input wire [7:0] flags, input wire [47:0] args,
    output reg [31:0] origin, output reg active, output wire mic_clk, output reg awake, overflow, done,
    output wire [7:0] ready, output reg density, output reg [15:0] word_out);
    reg warm = 0, slow = 0;
    reg [7:0] divider = 0;
    reg [3:0] sub = 0;
    assign mic_clk = awake ? ~sub[3] : slow;
    always @(posedge clk) begin
        if (awake) sub <= sub + 1'b1;
        else if (warm) begin
            if (divider == 159) begin
                divider <= 0;
                slow <= ~slow;
                if (ticks[14:11] == 15 && slow) awake <= 1;
            end else divider <= divider + 1'b1;
        end else if (ticks[13:11] == 5) warm <= 1;
    end
    // Pair the two edges before time-sharing a single signed accumulator
    // across the four I and four Q words (8 out of 16 clocks per sample).
    reg [3:0] pdm;
    reg [1:0] first;
    reg [6:0] n = 0;
    reg [6:0] width, periods, remaining;
    reg [15:0] gap, delay;
    reg stream = 0, armed = 0, waiting = 0, external_gate = 0;
    reg [7:0] wr = 0, rd = 0;
    assign ready = wr - rd;
    wire full = density ? ready[7] : ready[6];
    reg [3:0] lane = 8;
    reg clear_acc, publish, store, lo_i, lo_q;
    wire [2:0] index = lane[2:0];
    wire match_bit = pdm[index[1:0]] == (density || (index[2] ? lo_q : lo_i));
    (* syn_ramstyle="distributed" *) reg [13:0] accum [0:7];
    wire [13:0] value = (clear_acc ? 14'd0 : accum[index]) + (match_bit ? 14'd1 : 14'h3fff);
    wire last = density ? lane == 3 : lane == 7;
    wire [8:0] write_addr = density ? {wr[6:0],index[1:0]} : {wr[5:0],index};
    reg [8:0] read_addr;
    (* syn_ramstyle="block_ram" *) reg [15:0] ram [0:511];
    reg [15:0] fetched;
    always @(posedge clk) begin
        if (!lane[3]) accum[index] <= value;
        if (!lane[3] && publish && store) ram[write_addr] <= {{2{value[13]}},value};
        fetched <= ram[read_addr];
        word_out <= fetched;
    end
    wire [7:0] base = stream ? rd : flags;
    always @(posedge clk) begin
        if (seek) read_addr <= density ? {base[6:0],2'b0} : {base[5:0],3'b0};
        else if (advance) read_addr <= read_addr + 1'b1;
        if (read_done && stream && args[7:0] <= ready) rd <= rd + args[7:0];
        if (sub == 4) first <= {d1,d0};
        if (awake && sub == 12 && active) begin
            pdm <= {d1,first[1],d0,first[0]};
            lo_i <= n < 25 || n >= 75;
            lo_q <= n < 50;
            if (!delay) begin
                lane <= 0;
                clear_acc <= n == 0 && periods == width;
                publish <= n == 99 && periods == 1;
                store <= !full;
            end
            if (n != 99) n <= n + 1'b1;
            else begin
                n <= 0;
                if (delay != 0) delay <= delay - 1'b1;
                else if (periods != 1) periods <= periods - 1'b1;
                else begin
                    periods <= width;
                    if (!stream) begin
                        delay <= gap;
                        remaining <= remaining - 1'b1;
                        if (remaining == 1) active <= 0;
                    end
                end
            end
        end
        if (!lane[3]) begin
            lane <= last ? 4'd8 : lane + 1'b1;
            if (last && publish) begin
                if (store) wr <= wr + 1'b1;
                else overflow <= 1;
                if (!active) done <= 1;
            end
        end
        if (fire) waiting <= 0;
        if (armed && !waiting && ((stream || external_gate) ? period_start : swap_now)) begin
            armed <= 0; active <= 1; origin <= ticks;
        end
        if (configure || timeout) begin
            stream <= flags[1]; density <= flags[2];
            active <= 0;
            armed <= !timeout && flags[0];
            waiting <= flags[3]; external_gate <= flags[3]; origin <= 0;
            delay <= flags[1] ? 16'd0 : args[15:0]; gap <= args[31:16];
            width <= args[38:32]; periods <= args[38:32]; remaining <= args[46:40];
            n <= 0; wr <= 0; rd <= 0; lane <= 8; overflow <= 0; done <= 0;
        end
    end
    initial begin active = 0; origin = 0; density = 0; awake = 0; overflow = 0; done = 0; end
endmodule
