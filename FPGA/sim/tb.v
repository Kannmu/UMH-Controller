`timescale 1ns/1ps
module tb;
    reg clk=0, cs=0, sck=0, mosi=0;
    wire miso, rgb, mic_clk, unused;
    wire [83:0] tx;
    reg density=0;
    wire lo_i = ~^dut.mic.reference;
    wire lo_q = !dut.mic.reference[1];
    wire d0 = density ? mic_clk : (mic_clk ? lo_i : !lo_i);
    wire d1 = density ? !mic_clk : (mic_clk ? lo_q : !lo_q);
    umh_fpga_top dut(clk,cs,sck,mosi,miso,tx,rgb,mic_clk,d0,d1,1'b1,1'b0,unused);
    always #7.8125 clk=~clk;
    reg [7:0] buf_tx[0:1100], buf_rx[0:1100];
    integer i, j, cycle=0, start_cycle, highs, k;
    always @(posedge clk) cycle <= cycle+1;
    task cmd(input integer code, flags, count);
        integer a,b;
        begin
            buf_tx[0]=code; buf_tx[1]=flags; buf_tx[2]=8'hc3; buf_tx[3]=8'h5a;
            #103 cs=0; #43;
            for(a=0;a<count;a=a+1) for(b=7;b>=0;b=b-1) begin
                mosi=buf_tx[a][b]; #11.765 sck=1; buf_rx[a][b]=miso; #11.765 sck=0;
            end
            #30 cs=1; #235;
            if (buf_rx[0]!==8) $fatal(1,"SPI version %h",buf_rx[0]);
        end
    endtask
    task control(input integer mode, periods, gates, delay, gap);
        begin
            buf_tx[4]=delay;buf_tx[5]=0;buf_tx[6]=gap;buf_tx[7]=0;buf_tx[8]=periods;buf_tx[9]=gates;
            cmd(7,mode,12);
        end
    endtask
    task read_frames(input integer base, frames, size);
        begin buf_tx[4]=frames;cmd(8,base,12+frames*size);end
    endtask
    task expect_word(input integer idx, expected);
        reg signed [15:0] val;
        begin
            val={buf_rx[13+2*idx],buf_rx[12+2*idx]};
            if(val!==expected) $fatal(1,"word %0d actual %0d expected %0d",idx,val,expected);
        end
    endtask
    task check_iq(input integer base, scale);
        begin
            expect_word(base,scale);expect_word(base+1,-scale);expect_word(base+2,0);expect_word(base+3,0);
            expect_word(base+4,0);expect_word(base+5,0);expect_word(base+6,scale);expect_word(base+7,-scale);
        end
    endtask
    task load;
        begin
            for(i=0;i<84;i=i+1) begin buf_tx[i*2+4]=i*7; buf_tx[i*2+5]=i*3;end
            buf_tx[172]=8'h81;buf_tx[173]=8'h45;buf_tx[174]=8'ha0;cmd(1,1,175);
        end
    endtask
    task test_rate(input integer rate, interval);
        begin
            cmd(4,0,12); load(); wait(dut.credit);
            for(i=0;i<65;i=i+1) buf_tx[4+i]=10+i;
            cmd(6,0,69); buf_tx[4]=0; cmd(5,rate,12);
            if(buf_rx[2]!==65) $fatal(1,"FIFO %d",buf_rx[2]);
            @(posedge clk);while(!dut.tx.pop)@(posedge clk);start_cycle=cycle;
            repeat(4) begin
                @(posedge clk);while(!dut.tx.pop)@(posedge clk);
                if(cycle-start_cycle!=interval || dut.tx.state != 0 || (rate==3 && !dut.tx.pending)) $fatal(1,"sample rate %d %d %d %d",rate,cycle-start_cycle,dut.tx.state,dut.tx.pending);
                start_cycle=cycle;
            end
        end
    endtask
    task test_limits;
        begin
            cmd(4,0,12);
            for(i=0;i<84;i=i+1)begin buf_tx[4+2*i]=0; buf_tx[5+2*i]=1;end
            cmd(1,2,172); // fixed aperture, no emission
            if(dut.running || tx!==0)$fatal(1,"aperture emitted on load");
            for(i=0;i<1024;i=i+1)buf_tx[i+4]=255;
            cmd(6,3,12); if(dut.fill!==3)$fatal(1,"padding leaked into FIFO");
            cmd(6,0,1025); if(dut.fill!==1024)$fatal(1,"full/empty alias");
            cmd(0,0,12); if({buf_rx[3],buf_rx[2]}!==1024)$fatal(1,"watermark");
            buf_tx[4]=0;buf_tx[5]=16;cmd(5,3,12);
            for(i=1;i<=9;i=i+1)begin
                @(posedge clk);while(!dut.tx.pop)@(posedge clk);repeat(2)@(posedge clk);
                if(dut.tx.ceiling!==(i>=8?128:i*16))$fatal(1,"FIFO ramp up");
            end
            cmd(4,1,12);
            for(i=7;i>=0;i=i-1)begin
                @(posedge dut.tx.wrap);repeat(2)@(posedge clk);
                if(dut.tx.ceiling!==i*16)$fatal(1,"FIFO ramp down");
            end
            wait(!dut.modulating);repeat(5)@(posedge clk);
            if(tx!==0)$fatal(1,"fade out");
            cmd(4,0,12);cmd(1,0,20);cmd(0,0,12);
            if(!buf_rx[3][3] || dut.running)$fatal(1,"short frame accepted");
            $display("PASS 1024-level FIFO, padded feed, ramp up/down and truncated frame");
        end
    endtask
    reg [23:0] expected_rgb;
    initial begin
        #1 cs=1; for(i=0;i<1101;i=i+1)buf_tx[i]=0;
        #500; cmd(0,0,12);cmd(0,0,12);
        if({buf_rx[6],buf_rx[5]}!==16'h5ac3 || buf_rx[1]!==9 || unused!==0) $fatal(1,"status");
        load(); if(tx!==0) $fatal(1,"non-atomic");
        @(posedge dut.swap_now);
        for(i=1;i<=7;i=i+1)begin
            if(dut.tx.ceiling!==(i+1)*16)$fatal(1,"direct cap %d",i);
            @(posedge dut.period_start);
        end
        @(posedge clk); #1;start_cycle=cycle;
        for(j=0;j<256;j=j+1)begin
            for(i=0;i<84;i=i+1)begin
                k=i*3>128 ? 128 : i*3;
                if(tx[i]!==(((j-i*7+(k>>1))&255)<k)) $fatal(1,"channel %d slot %d tx=%b",i,j,tx[i]);
            end
            @(posedge dut.tx.take);repeat(2) @(posedge clk); #1;
        end
        if(cycle-start_cycle!=1600) $fatal(1,"DDS period");
        for(i=0;i<84;i=i+1)buf_tx[i+4]=90;
        cmd(2,0,88); @(posedge dut.swap_now); repeat(3) @(posedge clk);
        if(tx!==0) $fatal(1,"phase only");
        $display("PASS SPI 42.5 MHz, 84 x 256 slots, clamp, wrap and bank swap");
        wait(dut.leds.state==0);expected_rgb=24'h8145a0;
        for(i=23;i>=0;i=i-1)begin
            @(posedge rgb);start_cycle=cycle;@(negedge rgb);
            if(cycle-start_cycle!=(expected_rgb[i]?40:20)) $fatal(1,"GRB timing");
        end
        start_cycle=cycle;@(posedge rgb);if(cycle-start_cycle<20000)$fatal(1,"reset");
        test_rate(1,3200);test_rate(3,1600);
        $display("PASS WS2812 reset/GRB and 20/40 kHz FIFO");
        cmd(4,0,12);if(tx!==0 || dut.grb!==0 || dut.fill!==0)$fatal(1,"stop");
        test_limits();
        cmd(9,4,12);
        for(i=0;i<84;i=i+1)begin buf_tx[4+2*i]=0;buf_tx[5+2*i]=128;end
        cmd(1,4,172); wait(dut.prepared); repeat(3500)@(posedge clk);
        if(tx!==0 || dut.running || dut.tx.ceiling!=4)$fatal(1,"armed emission");
        cmd(10,0,12); if(!dut.running)$fatal(1,"arm release");
        for(i=0;i<84;i=i+1)buf_tx[4+i]=1;
        cmd(2,0,88);@(posedge dut.swap_now);
        if(dut.tx.ceiling>=128 || dut.tx.ceiling<=4)$fatal(1,"ramp phase update");
        while(dut.tx.ceiling<128)begin
            @(posedge dut.tx.wrap);if(!dut.tx.pending)$fatal(1,"build overrun");
            repeat(2)@(posedge clk);
        end
        repeat(2)@(posedge dut.period_start);
        if(dut.tx.pending || dut.tx.state!=0)$fatal(1,"static target rebuilt");
        cmd(4,1,12); wait(dut.credit); if(dut.running)$fatal(1,"direct fade");
        cmd(9,16,12);
        for(i=0;i<84;i=i+1)begin buf_tx[4+2*i]=0;buf_tx[5+2*i]=i==0;end
        cmd(1,2,172);wait(dut.credit);
        for(i=0;i<80;i=i+1)buf_tx[4+i]=64;
        cmd(6,80,84);buf_tx[4]=0;cmd(5,7,12);wait(dut.prepared);
        if(dut.fill!=79 || dut.running)$fatal(1,"envelope arm");
        cmd(10,0,12);
        for(i=0;i<84;i=i+1)buf_tx[4+i]=128;
        cmd(2,0,88);wait(dut.credit);repeat(2)@(posedge dut.period_start);repeat(4)@(posedge clk);
        if(tx!==0 || dut.underrun || !dut.modulating)$fatal(1,"phase steering");
        repeat(800)@(posedge clk);if(tx!==1)$fatal(1,"steering lost mask");
        cmd(4,0,12);
        $display("PASS prebuilt sync, 32-step direct ramp, deadline, envelope steering");
        // Advance only the free-running timebase across long idle periods.
        @(negedge clk); dut.clocks.fpga_time=10239;
        if(mic_clk!==0)$fatal(1,"boot");
        @(posedge mic_clk);start_cycle=cycle;@(posedge mic_clk);
        if(cycle-start_cycle!=320)$fatal(1,"warm");
        @(negedge clk);dut.clocks.fpga_time=30720;
        wait(dut.awake);@(posedge mic_clk);start_cycle=cycle;@(posedge mic_clk);
        if(cycle-start_cycle!=16)$fatal(1,"PDM");
        control(1,2,3,1,1);load();if(dut.ready!==0)$fatal(1,"trigger");
        @(posedge dut.swap_now);start_cycle=cycle;wait(dut.done);
        if(cycle-start_cycle<14380 || cycle-start_cycle>14430)$fatal(1,"gate timing");
        read_frames(1,2,16);check_iq(0,200);check_iq(8,200);
        if({buf_rx[10],buf_rx[9],buf_rx[8],buf_rx[7]} !== dut.origin)$fatal(1,"gate origin");
        if(buf_rx[4]!==3 || dut.ready!==3)$fatal(1,"indexed read");
        cmd(4,0,12);control(11,1,1,0,0);repeat(4000)@(posedge clk);
        if(dut.active || dut.ready || dut.origin)$fatal(1,"early mic");
        cmd(10,0,12);if(!dut.active || dut.ticks-dut.origin>1)$fatal(1,"fire origin");
        control(3,1,1,0,0);
        @(posedge dut.period_start);start_cycle=cycle;
        wait(dut.ready==1);
        if(cycle-start_cycle<1580 || cycle-start_cycle>1630)$fatal(1,"stream carrier alignment");
        wait(dut.ready==8);read_frames(0,8,16);
        if({buf_rx[10],buf_rx[9],buf_rx[8],buf_rx[7]}!==dut.origin || dut.ticks-dut.origin<200)$fatal(1,"stream origin");
        for(i=0;i<8;i=i+1)check_iq(8*i,100);
        wait(dut.overflow); if(dut.ready!==64)$fatal(1,"iq overflow");
        buf_tx[4]=8;cmd(8,0,12+7*16);cmd(0,0,12);
        if(!buf_rx[3][3] || dut.ready!==64)$fatal(1,"truncated MIC_READ popped samples");
        $display("PASS carrier-aligned stream and atomic MIC_READ");
        density=1;control(7,1,1,0,0);if(dut.overflow)$fatal(1,"reset");
        wait(dut.overflow);if(dut.ready!==128)$fatal(1,"density overflow");
        read_frames(0,128,8);
        for(i=0;i<512;i=i+1)expect_word(i,(i%4==0||i%4==3)?100:-100);
        if(dut.ready!==0)$fatal(1,"pop");
        control(5,64,1,0,0);load();wait(dut.done);read_frames(0,1,8);expect_word(0,6400);
        control(0,1,1,0,0);
        $display("PASS PDM clocks, gated IQ/baseband, continuous IQ/baseband, 512-word read, overflow/reset");
        cmd(4,0,12);
        {buf_tx[5],buf_tx[4]}=16'd38000;cmd(11,0,12);
        @(posedge dut.period_start);start_cycle=cycle;
        repeat(19)@(posedge dut.period_start);
        if(cycle-start_cycle!=32000)$fatal(1,"38 kHz DDS");
        control(7,19,1,0,0);wait(dut.ready==1);
        read_frames(0,1,8);expect_word(0,2000);
        {buf_tx[5],buf_tx[4]}=16'd44000;cmd(11,0,12);cmd(0,0,12);
        if(!buf_rx[3][3] || dut.tx.frequency!=38000)$fatal(1,"live retune");
        control(0,1,1,0,0);
        {buf_tx[5],buf_tx[4]}=16'd45000;cmd(11,0,12);cmd(0,0,12);
        if(!buf_rx[3][3] || dut.tx.frequency!=38000)$fatal(1,"invalid frequency");
        {buf_tx[5],buf_tx[4]}=16'd44000;cmd(11,0,12);
        test_limits();
        cmd(4,0,12);
        for(i=0;i<84;i=i+1)begin buf_tx[4+2*i]=0; buf_tx[5+2*i]=128;end
        cmd(1,0,172);wait(dut.running);
        repeat(7)begin
            @(posedge dut.tx.wrap);
            if(!dut.tx.pending || dut.tx.state!=0)$fatal(1,"all 84 crossing zero: builder deadline");
        end
        $display("PASS tunable carrier, fractional PDM, retune guards and 44 kHz builder");
        @(negedge clk);dut.clocks.idle=14;dut.clocks.fpga_time=4095;
        wait(dut.timeout);repeat(8)@(posedge clk);
        if(tx!==0 || dut.grb!==0 || dut.running || dut.ready!==0)$fatal(1,"watchdog");
        load();
        if(!buf_rx[3][4] || !dut.timeout || dut.running || dut.grb!==0)$fatal(1,"stale TX after timeout");
        cmd(0,0,12);
        if(!buf_rx[3][4] || !dut.timeout)$fatal(1,"heartbeat rearmed stale session");
        cmd(4,1,12);if(!dut.timeout)$fatal(1,"fade rearmed stale session");
        cmd(4,0,12);cmd(0,0,12);
        if(buf_rx[3][4] || dut.timeout)$fatal(1,"stop did not clear timeout");
        load();wait(dut.running);
        $display("PASS watchdog, stale command rejection and explicit re-arm");$finish;
    end
    initial begin #20000000; $fatal(1,"timeout");end
endmodule
