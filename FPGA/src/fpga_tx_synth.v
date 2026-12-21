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

module fpga_tx_synth(input wire clk, stop, fade, load, full, set_mod, guard, fire, realign, tune, input wire [15:0] hz, output wire [1:0] quadrant,
    input wire staging, push,
    input wire [7:0] address, data, flags, offset,
    output wire prepared, idle, credit, output reg running, modulating,
    output wire [10:0] fill, output reg underrun,
    output reg period_start, swap_now, output reg [83:0] us_tx);
    // 64 MHz / 256 slots. Signed residue avoids a comparator in the
    // feedback path. Keep the fractional carry even across whole turns.
    reg [15:0] frequency = 40000;
    reg [18:0] frac = -19'd250000;
    wire advance = !frac[18];
    reg [7:0] phase = 0;
    assign quadrant = phase[7:6];
    reg step = 0, wrap = 0, bank = 0, pending = 0;
    reg arm = 0, held = 0, trigger = 0;
    wire flip = wrap && pending && !held;
    assign prepared = held && pending;
    always @(posedge clk) begin
        frac <= frac + (advance ? {3'b0,frequency} - 19'd250000 : {3'b0,frequency});
        step <= advance;
        wrap <= advance && &phase;
        if (advance) phase <= phase + 1'b1;
        if (tune) frequency <= hz;
        if (realign || tune) begin
            phase <= 0; frac <= {3'b0,(tune ? hz : frequency)} - 19'd250000; step <= 1; wrap <= 1;
        end
    end
    (* syn_ramstyle="block_ram" *) reg [7:0] fifo [0:1023];
    reg [10:0] wr = 0, rd = 0;
    assign fill = wr - rd;
    // Prebuild one carrier ahead. The active pages are immutable for the
    // whole build, even while SPI writes a full frame or just new phases.
    reg phase_page = 0, width_page = 0, dirty = 0, both = 0;
    reg direct = 0, fixed_page = 0, fast = 0, odd = 0, fading = 0;
    reg [7:0] sample, level, bias, bias_hold;
    reg [7:0] increment = 16, ceiling = 0, peak = 0;
    reg [7:0] rise, descend;
    reg sample_valid = 0;
    // Once a direct target has settled the event table is reused until
    // another aperture arrives. A silent target restarts at the first step.
    wire ramping = direct && !ceiling[7] && (peak != 0);
    wire build = wrap && !held && (ramping || modulating || fading || (dirty && !fixed_page));
    assign idle = !(direct || modulating || dirty || fading);
    wire pop = build && modulating && !fading && (fast || !odd);
    wire finish = flip && fading && !peak && !ceiling;
    wire clear = stop || finish || (fade && (held || arm || !running));
    wire [7:0] next_cap = fading ? descend : (rise[7] ? 8'd128 : rise);
    always @(posedge clk) begin
        // Register both paths before the carrier event. A silent build
        // unconditionally resets the starting cap, including FIFO starvation.
        rise <= (peak == 0 ? 8'd0 : ceiling) + increment;
        descend <= peak > increment ? peak - increment : 8'd0;
        sample <= fifo[rd[9:0]];
        sample_valid <= !clear && fill != 0;
        if (push && !fill[10]) begin
            fifo[wr[9:0]] <= data;
            wr <= wr + 1'b1;
        end
        if (guard) increment <= flags < 4 || flags > 64 ? 8'd16 : flags;
        if (load) begin
            dirty <= 1; both <= full;
            if (full) fixed_page <= flags[1];
            if (flags[2]) arm <= 1;
        end
        if (set_mod) begin
            modulating <= flags[0]; fast <= flags[1]; bias <= offset;
            if (flags[2]) arm <= 1;
            if (!modulating) odd <= 0;
        end
        if (build && arm) begin held <= 1; arm <= 0; end
        if (fire) begin held <= 0; arm <= 0; end
        if (wrap && !held && dirty) begin
            phase_page <= ~phase_page;
            if (both) width_page <= ~width_page;
            if (!modulating && !fixed_page) direct <= 1;
            dirty <= 0;
        end
        if (build) begin
            ceiling <= next_cap;
            bias_hold <= bias;
            trigger <= dirty || pop;
            if (modulating) odd <= !odd;
            if (pop) begin
                if (sample_valid) rd <= rd + 1'b1;
                else underrun <= 1;
                level <= sample_valid ? sample : 8'd0;
            end
        end
        if (fade) fading <= 1;
        if (clear) begin
            ceiling <= 0; fading <= 0; level <= 0; modulating <= 0;
            wr <= 0; rd <= 0; underrun <= 0; dirty <= 0; direct <= 0; held <= 0; arm <= 0;
        end
    end
    localparam IDLE=0, CLEAR=1, FETCH=2, CENTER=3, WIDTH=4, ALIGN=5, READ=6, WRITE=7, LIMIT=8;
    reg [3:0] state = IDLE;
    reg [6:0] ev_ch = 0;
    reg [7:0] slot, width, center, q;
    reg fall, crosses;
    wire [8:0] end_sum = {1'b0,slot} + width;
    (* syn_ramstyle="block_ram" *) reg [7:0] stage [0:511];
    always @(posedge clk) begin
        if (staging) stage[{address[0] ? ~width_page : ~phase_page,address}] <= data;
        q <= stage[{state==CENTER ? width_page : phase_page,ev_ch,state==CENTER}];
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

    assign credit = !dirty && !fading && !arm && !held;
    reg [7:0] requested;
    always @(posedge clk) requested <= modulating ? (q == 0 ? 8'd0 : level) : q;
    wire [7:0] limited = requested > ceiling ? ceiling : requested;
    wire last_event = state == WRITE && fall && !crosses;
    wire silent = state == LIMIT && (requested == 0 || !ceiling);
    wire [83:0] events;
    wire [8:0] build_addr = {~bank,slot};
    wire [8:0] play_addr = {bank ^ flip,phase};
    umh_toggle_ram84 ram(clk, step ? play_addr : build_addr, events,
        state == CLEAR || state == WRITE, build_addr,
        state == CLEAR ? 84'd0 : (events ^ ev_ch_bit));
    always @(posedge clk) begin
        if (flip) begin
            bank <= ~bank; pending <= 0; running <= peak != 0;
        end
        case (state)
            IDLE: if (build) begin
                peak <= 0;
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
            WIDTH: state <= LIMIT;
            LIMIT: begin
                width <= limited;
                state <= ALIGN;
            end
            ALIGN: begin
                if (width > peak) peak <= width;
                slot <= center - (width >> 1);
                fall <= 0; state <= READ;
            end
            READ: if (!step) state <= WRITE;
            WRITE: begin
                if (!fall) begin
                    slot <= end_sum[7:0]; crosses <= end_sum[8]; fall <= 1; state <= READ;
                end else if (crosses) begin
                    slot <= 0; crosses <= 0; state <= READ;
                end
            end
        endcase
        if (last_event || silent) begin
            if (ev_ch == 83) begin pending <= 1; state <= IDLE; end
            else begin ev_ch <= ev_ch + 1'b1; state <= FETCH; end
        end
        if (clear) begin state <= IDLE; pending <= 0; running <= 0; peak <= 0; end
    end
    reg take = 0, reset_phase = 0, swapped = 0, restart = 0;
    reg [83:0] mask = 0;
    always @(posedge clk) begin
        take <= step; reset_phase <= wrap; swapped <= flip && trigger;
        mask <= take && running ? events : 84'd0;
        restart <= reset_phase || !running;
        period_start <= reset_phase;
        swap_now <= swapped;
    end
    // Unconditional output registers, including while silent.
    always @(posedge clk) us_tx <= mask ^ (restart ? 84'd0 : us_tx);
    initial begin period_start = 0; running = 0; modulating = 0; underrun = 0; swap_now = 0; us_tx = 0; end
endmodule
