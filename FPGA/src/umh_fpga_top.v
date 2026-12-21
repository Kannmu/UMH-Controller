`timescale 1ns/1ps
module umh_fpga_top (
    input  wire        fpga_clk_8m,
    input  wire        fpga_cs_n,
    input  wire        spi1_sck,
    input  wire        spi1_mosi,
    output wire        spi1_miso,
    output wire [83:0] us_tx,
    output wire        rgb_data,
    output wire        mic_clk,
    input  wire        mic_data_0,
    input  wire        mic_data_1,
    input  wire        spi_mic_cs_n,
    input  wire        spi_mic_sck,
    output wire        spi_mic_miso
);
    wire pll_clk, locked, timeout, commit;
    // Read-only pad levels keep B1/D1 bound in Map. They never control logic.
    reg [1:0] pad_meta, reserved_inputs;
    always @(posedge pll_clk) begin
        pad_meta <= {spi_mic_cs_n,spi_mic_sck};
        reserved_inputs <= pad_meta;
    end
    assign spi_mic_miso = 1'b0;
    wire [31:0] ticks, origin;
    wire active, prepared, idle;
    wire [1:0] quadrant;
    wire tunable = !active && idle && !running && !prepared;
    wire [7:0] op, flags, data, address, ready;
    wire [47:0] args;
    wire [23:0] grb;
    wire [15:0] mic_word;
    wire [10:0] fill;
    wire staging, push, seek, advance, period_start, swap_now, density;
    wire underrun, done, overflow, awake, modulating, running, credit;
    wire [7:0] status = {underrun,done,overflow,awake,locked,modulating,running,credit};
    fpga_pll_clk clocks(fpga_clk_8m,commit,pll_clk,locked,ticks,timeout);
    fpga_spi_slave link(pll_clk,fpga_cs_n,spi1_sck,spi1_mosi,spi1_miso,
        ticks,origin,prepared,reserved_inputs,status,ready,fill,mic_word,density,op,flags,data,args,address,staging,push,
        commit,seek,advance,grb,timeout,tunable);
    // Register command fanout before it reaches FIFO pointers and the builder.
    reg tune = 0, fade = 0, full = 0, guard = 0, fire = 0, realign = 0;
    reg stop = 0, load = 0, set_mod = 0, configure = 0, read_done = 0;
    always @(posedge pll_clk) begin
        stop <= timeout || (commit && op == 4 && !flags[0]);
        tune <= commit && op == 11;
        fade <= commit && op == 4 && flags[0];
        full <= op == 1;
        load <= commit && (op == 2 || op == 1);
        guard <= commit && op == 9;
        fire <= commit && op == 10;
        realign <= commit && op == 10 && !active && (idle || prepared);
        set_mod <= commit && op == 5;
        configure <= commit && op == 7;
        read_done <= commit && op == 8;
    end
    fpga_tx_synth tx(pll_clk,stop,fade,load,full,set_mod,guard,fire,realign,tune,args[15:0],quadrant,
        staging,push,address,data,flags,args[7:0],prepared,idle,credit,running,modulating,
        fill,underrun,period_start,swap_now,us_tx);
    fpga_mic_fe mic(pll_clk,mic_data_0,mic_data_1,ticks,period_start,swap_now,quadrant,
        configure,fire,timeout,seek,advance,read_done,
        flags,args,origin,active,mic_clk,awake,overflow,done,ready,density,mic_word);
    fpga_ws2812 leds(pll_clk,grb,rgb_data);
endmodule
