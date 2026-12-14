`timescale 1ns/1ps
module fpga_pll_clk(input wire fpga_clk_8m, input wire heartbeat,
    output wire pll_clk, output wire locked, output reg [31:0] fpga_time,
    output wire timeout);
`ifdef UMH_SIM
    wire pll_lock = 1'b1;
    assign pll_clk = fpga_clk_8m; // Testbench supplies the 64 MHz clock.
`else
    /* INT_DIVA with these ICP/LPF/FREQUENCY_PIN attributes is the only 8->64 MHz setting Map accepts. */
    wire pll_feedback, pll_lock;

    EHXPLLJ #(
        .PLLRST_ENA("DISABLED"), .INTFB_WAKE("DISABLED"), .STDBY_ENABLE("DISABLED"),
        .DPHASE_SOURCE("DISABLED"), .CLKOP_FPHASE(0), .CLKOP_CPHASE(7),
        .OUTDIVIDER_MUXA2("DIVA"), .CLKOP_ENABLE("ENABLED"), .CLKOP_DIV(8),
        .CLKFB_DIV(8), .CLKI_DIV(1), .FEEDBK_PATH("INT_DIVA"),
        .PLL_LOCK_MODE(0)
    ) fpga_pll_i (
        .CLKI(fpga_clk_8m), .CLKFB(pll_feedback), .RST(1'b0),
        .RESETM(1'b0), .RESETC(1'b0), .RESETD(1'b0),
        .PHASESEL0(1'b0), .PHASESEL1(1'b0), .PHASEDIR(1'b0), .PHASESTEP(1'b0),
        .LOADREG(1'b0), .STDBY(1'b0), .PLLWAKESYNC(1'b0), .ENCLKOP(1'b1), .ENCLKOS(1'b0), .ENCLKOS2(1'b0), .ENCLKOS3(1'b0),
        .CLKOP(pll_clk), .LOCK(pll_lock), .CLKINTFB(pll_feedback)
    )
        /* synthesis FREQUENCY_PIN_CLKOP="64.000000" */
        /* synthesis FREQUENCY_PIN_CLKI="8.000000" */
        /* synthesis ICP_CURRENT="9" */
        /* synthesis LPF_RESISTOR="72" */;

`endif
    reg [1:0] pll_lock_sync = 2'b00;
    always @(posedge pll_clk) pll_lock_sync <= {pll_lock_sync[0], pll_lock};

    assign locked = pll_lock_sync[1];
    reg [5:0] divider = 0;
    reg [3:0] idle = 0;
    initial fpga_time = 0;
    assign timeout = &idle;
    always @(posedge pll_clk) begin
        divider <= divider + 1'b1;
        if (&divider) fpga_time <= fpga_time + 1'b1;
        if (heartbeat) idle <= 0;
        else if (&divider && &fpga_time[11:0] && !timeout) idle <= idle + 1'b1;
    end
endmodule
