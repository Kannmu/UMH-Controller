`timescale 1ns/1ps

/* One 12-byte MSB-first record per CS: [id, sample_hi, sample_lo] for MIC0..MIC3. */
module spi_mic_stream (
    input wire cs_n,
    input wire sck,
    input wire [63:0] sample_word,
    output wire miso
);
reg [23:0] mic0, mic1, mic2, mic3;
reg [3:0] record_index;
reg [4:0] bit_index;

wire [23:0] record = record_index == 4'd0 ? mic0 :
                     record_index == 4'd1 ? mic1 :
                     record_index == 4'd2 ? mic2 : mic3;
wire [23:0] sample_packet = {8'd0, sample_word[63:48]};

always @(negedge sck or posedge cs_n) begin
    if (cs_n) begin
        mic0 <= 24'd0; mic1 <= 24'd0; mic2 <= 24'd0; mic3 <= 24'd0;
        record_index <= 4'd0;
        bit_index <= 5'd0;
    end else begin
        if (record_index == 4'd0 && bit_index == 5'd0) begin
            mic0 <= sample_packet;
            mic1 <= {8'd1, sample_word[47:32]};
            mic2 <= {8'd2, sample_word[31:16]};
            mic3 <= {8'd3, sample_word[15:0]};
        end
        if (bit_index == 5'd23) begin
            bit_index <= 5'd0;
            if (record_index != 4'd3) record_index <= record_index + 4'd1;
        end else begin
            bit_index <= bit_index + 5'd1;
        end
    end
end

assign miso = cs_n ? 1'b0 :
              (record_index == 4'd0 && bit_index == 5'd0) ? sample_packet[23] :
              record[5'd23 - bit_index];

endmodule
