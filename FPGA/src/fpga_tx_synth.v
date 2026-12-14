`timescale 1ns/1ps
module umh_toggle_ram84 (
    input  wire        clk,
    input  wire [8:0]  addr_a,
    output reg  [83:0] rd_data_a,
    input  wire        we_b,
    input  wire [8:0]  addr_b,
    input  wire [83:0] wr_data_b
);
    (* syn_ramstyle = "block_ram" *) reg [83:0] mem [0:511];

    always @(posedge clk) begin
        rd_data_a <= mem[addr_a];
        if (we_b) mem[addr_b] <= wr_data_b;
    end
endmodule

module fpga_tx_synth(input wire clk, stop, load, set_mod, staging, push,
    input wire [7:0] address, data, flags, offset, ramp,
    output wire credit, output reg running, modulating,
    output wire [10:0] fill, output reg underrun,
    output reg period_start, swap_now, output reg [83:0] us_tx);
    localparam [23:0] CARRIER_STEP = 24'd2684355;
    reg [23:0] frac = 0;
    wire [24:0] sum = {1'b0,frac} + CARRIER_STEP;
    reg [7:0] phase = 0;
    reg step = 0, wrap = 0, bank = 0, pending = 0;
    wire flip = wrap && pending;
    // The rounded DDS increment overshoots by 704 units per 1600 clocks.
    // Discard just this residue at wrap for exactly 100 PDM samples/period.
    always @(posedge clk) begin
        frac <= sum[24] && &phase ? 24'd0 : sum[23:0];
        step <= sum[24];
        wrap <= sum[24] && &phase;
        if (sum[24]) phase <= phase + 1'b1;
    end
    (* syn_ramstyle="block_ram" *) reg [7:0] fifo [0:1023];
    reg [10:0] wr = 0, rd = 0;
    assign fill = wr - rd;
    reg fast = 0, odd = 0;
    reg [7:0] sample, level, bias, bias_hold;
    reg fading = 0;
    reg [7:0] increment = 16, ceiling = 0;
    wire [7:0] bound = ceiling >= 128 ? 8'd128 : ceiling + increment;
    wire [7:0] safe = bound[7] ? 8'd128 : bound;
    // Calculate the next ceiling between pops. Even at 40 kHz a full
    // carrier period is available before this value is consumed again.
    reg [7:0] cap, reduced;
    always @(posedge clk) begin
        cap <= safe;
        reduced <= level > increment ? level - increment : 8'd0;
    end
    wire [7:0] next_level = sample > cap ? cap : sample;
    reg sample_valid = 0;
    wire pop = wrap && modulating && (fast || !odd);
    always @(posedge clk) begin
        // A write to an empty FIFO cannot be read through the EBR on
        // the same edge. Retire the word only after its synchronous fetch.
        sample <= fifo[rd[9:0]];
        sample_valid <= !stop && fill != 0;
        if (push && !fill[10]) begin
            fifo[wr[9:0]] <= data;
            wr <= wr + 1'b1;
        end
        if (set_mod) begin
            modulating <= flags[0];
            fast <= flags[1];
            bias <= offset;
            increment <= ramp == 0 || ramp > 64 ? 8'd16 : ramp;
            fading <= flags[2];
            if (!modulating) odd <= 0;
        end
        if (wrap && modulating) odd <= !odd;
        if (pop) begin
            if (fading) begin
                level <= reduced;
                if (level == 0) modulating <= 0;
            end else begin
                if (sample_valid) rd <= rd + 1'b1;
                else underrun <= 1;
                level <= !sample_valid ? 8'd0 : next_level;
                ceiling <= !sample_valid || sample == 0 ? 8'd0 : cap;
            end
            bias_hold <= bias;
        end
        if (stop) begin
            ceiling <= 0; fading <= 0; level <= 0; modulating <= 0; wr <= 0; rd <= 0; underrun <= 0;
        end
    end
    localparam IDLE=0, CLEAR=1, FETCH=2, CENTER=3, WIDTH=4, ALIGN=5, READ=6, WRITE=7;
    reg [2:0] state = IDLE;
    reg [6:0] ev_ch = 0;
    reg [7:0] slot, width, center, q;
    reg fall, crosses;
    wire [8:0] end_sum = {1'b0,slot} + width;
    (* syn_ramstyle="block_ram" *) reg [7:0] stage [0:255];
    always @(posedge clk) begin
        if (staging) stage[address] <= data;
        q <= stage[{ev_ch,state==CENTER}];
    end
    wire [10:0] ev_ch_hi /* synthesis syn_keep=1 */;
    wire [7:0]  ev_ch_lo /* synthesis syn_keep=1 */;
    /* Combinational one-hot decode: an 84-bit shift register wrote all-zero tables on silicon. */
    wire [83:0] ev_ch_bit;
    genvar ev_bit_index;
    generate
        for (ev_bit_index = 0; ev_bit_index < 11; ev_bit_index = ev_bit_index + 1) begin : EV_HI_DECODE
            assign ev_ch_hi[ev_bit_index] = (ev_ch[6:3] == ev_bit_index);
        end
        for (ev_bit_index = 0; ev_bit_index < 8; ev_bit_index = ev_bit_index + 1) begin : EV_LO_DECODE
            assign ev_ch_lo[ev_bit_index] = (ev_ch[2:0] == ev_bit_index);
        end
        for (ev_bit_index = 0; ev_bit_index < 84; ev_bit_index = ev_bit_index + 1) begin : EV_BIT_DECODE
            assign ev_ch_bit[ev_bit_index] = ev_ch_hi[ev_bit_index / 8] & ev_ch_lo[ev_bit_index % 8];
        end
    endgenerate

    assign credit = state == IDLE && !pending && !modulating;
    wire [83:0] events;
    wire [8:0] build_addr = {~bank,slot};
    wire [8:0] play_addr = {bank ^ flip,phase};
    umh_toggle_ram84 ram(clk, step ? play_addr : build_addr, events,
        state == CLEAR || state == WRITE, build_addr,
        state == CLEAR ? 84'd0 : (events ^ ev_ch_bit));
    always @(posedge clk) begin
        if (flip) begin
            bank <= ~bank; pending <= 0; running <= 1;
        end
        case (state)
            IDLE: if (load || (pop && !(fading && level == 0))) begin
                slot <= 0; ev_ch <= 0; state <= CLEAR;
            end
            CLEAR: begin
                slot <= slot + 1'b1;
                if (&slot) state <= FETCH;
            end
            FETCH: state <= CENTER;
            CENTER: begin
                center <= q + (modulating ? bias_hold : 8'd0);
                state <= WIDTH;
            end
            WIDTH: begin
                width <= modulating ? (q != 0 ? level : 8'd0) : (q[7] ? 8'd128 : q);
                state <= ALIGN;
            end
            ALIGN: begin
                slot <= center - (width >> 1);
                fall <= 0; state <= READ;
            end
            READ: if (!step) state <= WRITE;
            WRITE: begin
                if (!fall) begin
                    slot <= end_sum[7:0]; crosses <= end_sum[8]; fall <= 1; state <= READ;
                end else if (crosses) begin
                    slot <= 0; crosses <= 0; state <= READ;
                end else if (ev_ch == 83) begin
                    pending <= 1; state <= IDLE;
                end else begin
                    ev_ch <= ev_ch + 1'b1; state <= FETCH;
                end
            end
        endcase
        if (stop) begin state <= IDLE; pending <= 0; running <= 0; end
    end
    reg take = 0, reset_phase = 0, swapped = 0, restart = 0;
    reg [83:0] mask = 0;
    always @(posedge clk) begin
        take <= step; reset_phase <= wrap; swapped <= flip;
        mask <= take && running ? events : 84'd0;
        restart <= reset_phase || !running;
        period_start <= reset_phase;
        swap_now <= swapped;
    end
    // Unconditional output registers, including while silent.
    always @(posedge clk) us_tx <= mask ^ (restart ? 84'd0 : us_tx);
    initial begin period_start = 0; running = 0; modulating = 0; underrun = 0; swap_now = 0; us_tx = 0; end
endmodule
