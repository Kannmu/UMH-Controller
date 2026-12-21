// One clock for all memories, watermarks, and commits. The SCK domain only
// transports bytes. A byte remains stable for >=12 core clocks after toggle.
`timescale 1ns/1ps
module fpga_spi_slave(
    input wire clk, cs, sck, mosi, output wire miso,
    input wire [31:0] ticks, origin, input wire prepared, input wire [1:0] pads, input wire [7:0] status, ready,
    input wire [10:0] fill, input wire [15:0] mic_word, input wire density,
    output reg [7:0] op, flags, data, output reg [47:0] args,
    output reg [7:0] address, output reg staging, push,
    output wire commit, output reg seek, advance, output reg [23:0] grb,
    input wire timeout, tunable);
    reg [2:0] bitno;
    reg [6:0] shift;
    reg [7:0] incoming;
    reg toggle = 0;
    always @(posedge sck or posedge cs)
        if (cs) bitno <= 0; else bitno <= bitno + 1'b1;
    always @(posedge sck) begin
        shift <= {shift[5:0],mosi};
        if (!cs && &bitno) begin
            incoming <= {shift,mosi};
            toggle <= ~toggle;
        end
    end
    reg [2:0] sync = 0;
    reg [4:0] select_n = 31;
    wire start = select_n[2] && !select_n[1];
    wire finish = select_n[3] && !select_n[4];
    wire rx = sync[2] ^ sync[1];
    reg [10:0] pos = 0;
    reg [15:0] seq, accepted = 0;
    reg [73:0] reply;
    reg [7:0] next_byte;
    reg [7:0] out_shift;
    // Sample the prepared byte at the last rising edge. Change MISO only
    // on falling edges. 08 is available even before the first clock.
    reg [7:0] latched;
    always @(posedge sck) if (&bitno) latched <= next_byte;
    always @(negedge sck or posedge cs) begin
        if (cs) out_shift <= 8'h08;
        else if (!bitno) out_shift <= latched;
        else out_shift <= {out_shift[6:0],1'b0};
    end
    assign miso = cs ? 1'bz : out_shift[7];
    reg [10:0] expected;
    reg allowed, invalid = 0, aperture_valid = 0;
    wire valid = allowed && ((op == 6 && pos >= 5) ||
                 (expected != 0 && pos == expected));
    // Loss of the link revokes the whole session. Only TX_STOP may
    // re-arm it, even when SCK stalled in the middle of an old frame.
    assign commit = finish && valid && (!timeout || (op == 4 && !flags[0]));
    reg [23:0] rgb;
    always @(posedge clk) begin
        select_n <= {select_n[3:0],cs};
        sync <= {sync[1:0],toggle};
        staging <= 0;
        push <= 0;
        seek <= 0;
        advance <= 0;
        if (start) begin
            pos <= 0;
            allowed <= 0;
            reply <= {pads,ticks,accepted,ready,2'b0,prepared,timeout,invalid,fill};
            next_byte <= status;
        end
        if (rx) begin
            pos <= pos + 1'b1;
            data <= incoming;
            next_byte <= reply[7:0];
            reply <= {8'b0,reply[73:8]};
            if (pos == 0) begin
                op <= incoming;
                // After byte 0 reply has shifted once. READ_MIC returns
                // the latched acquisition origin in place of the live clock.
                if (incoming == 8) reply[63:32] <= origin;
                case (incoming)
                    1: allowed <= status[0] && !status[2];
                    2: allowed <= status[0] && aperture_valid;
                    5: allowed <= aperture_valid;
                    default: allowed <= 1;
                endcase
            end
            if (pos == 1) begin
                flags <= incoming;
                case (op)
                    0,3,4,5,7,9,10,11: expected <= 12;
                    1: expected <= incoming[0] ? 8'd175 : 8'd172;
                    2: expected <= 88;
                    default: expected <= 0;
                endcase
            end
            if (op == 11 && pos == 10)
                allowed <= tunable && args[15:0] >= 36000 && args[15:0] <= 44000;
            if (pos == 2) seq[7:0] <= incoming;
            if (pos == 3) begin seq[15:8] <= incoming; address <= 0; end
            if (pos >= 4 && pos < 10) args <= {incoming,args[47:8]};
            if ((op == 3 && pos >= 4 && pos <= 6) || (op == 1 && pos >= 172))
                rgb <= {rgb[15:0],incoming};
            if (pos >= 4 && pos < 172 && (op == 1 || op == 2) && allowed) begin
                staging <= 1;
                if (pos != 4) address <= address + (op == 2 ? 8'd2 : 8'd1);
            end
            if (op == 6 && pos >= 4 && (flags == 0 || pos < 4 + flags)) push <= 1;
            // The first word has six guide bytes to traverse EBR + register.
            // Prepare the following word while the previous one is shifting.
            if (op == 8) begin
                if (pos == 4) begin
                    seek <= 1;
                    // Do not pop a partial DMA read or allow a count to
                    // wrap the 512-word sensor memory.
                    allowed <= incoming != 0 && incoming <= ready;
                    expected <= 11'd12 + (density ? {incoming,3'b0} : {incoming[6:0],4'b0});
                end
                if (pos >= 10) begin
                    next_byte <= pos[0] ? mic_word[15:8] : mic_word[7:0];
                    advance <= pos[0];
                end
            end
        end
        if (finish) begin
            invalid <= !valid;
            if (op == 1 || op == 2) aperture_valid <= valid;
            if (op == 4) aperture_valid <= 0;
        end
        if (timeout) aperture_valid <= 0;
        if (commit) begin
            accepted <= seq;
            if (op == 3 || (op == 1 && flags[0])) grb <= rgb;
            if (op == 4) grb <= 0;
        end
        if (timeout) grb <= 0;
    end
    initial begin grb = 0; staging = 0; push = 0; seek = 0; advance = 0; end
endmodule
