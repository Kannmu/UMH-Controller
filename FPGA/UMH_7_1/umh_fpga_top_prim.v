// Verilog netlist produced by program LSE :  version Diamond (64-bit) 3.13.0.56.2
// Netlist written on Thu Oct 29 14:18:30 2026
//
// Verilog Description of module umh_fpga_top
//

module umh_fpga_top (fpga_clk_8m, fpga_cs_n, spi1_sck, spi1_mosi, spi1_miso, 
            us_tx, rgb_data, mic_clk, mic_data_0, mic_data_1, spi_mic_cs_n, 
            spi_mic_sck, spi_mic_miso) /* synthesis syn_module_defined=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(73[8:20])
    input fpga_clk_8m;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(74[24:35])
    input fpga_cs_n;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(75[24:33])
    input spi1_sck;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(76[24:32])
    input spi1_mosi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(77[24:33])
    output spi1_miso;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(78[24:33])
    output [83:0]us_tx;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    output rgb_data;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(80[24:32])
    output mic_clk;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(81[24:31])
    input mic_data_0;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(82[24:34])
    input mic_data_1;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(83[24:34])
    input spi_mic_cs_n;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(84[24:36])
    input spi_mic_sck;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(85[24:35])
    output spi_mic_miso;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(86[24:36])
    
    wire fpga_clk_8m_c /* synthesis is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(74[24:35])
    wire spi1_sck_c /* synthesis SET_AS_NETWORK=spi1_sck_c, is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(76[24:32])
    wire spi_mic_sck_c /* synthesis is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(85[24:35])
    wire pll_clk /* synthesis SET_AS_NETWORK=pll_clk, is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(98[10:17])
    wire spi1_sck_N_161 /* synthesis is_inv_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(138[17:33])
    wire sck_N_3068 /* synthesis is_inv_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(10[12:16])
    
    wire GND_net, VCC_net, fpga_cs_n_c, spi1_mosi_c_0, us_tx_c_83, 
        us_tx_c_82, us_tx_c_81, us_tx_c_80, us_tx_c_79, us_tx_c_78, 
        us_tx_c_77, us_tx_c_76, us_tx_c_75, us_tx_c_74, us_tx_c_73, 
        us_tx_c_72, us_tx_c_71, us_tx_c_70, us_tx_c_69, us_tx_c_68, 
        us_tx_c_67, us_tx_c_66, us_tx_c_65, us_tx_c_64, us_tx_c_63, 
        us_tx_c_62, us_tx_c_61, us_tx_c_60, us_tx_c_59, us_tx_c_58, 
        us_tx_c_57, us_tx_c_56, us_tx_c_55, us_tx_c_54, us_tx_c_53, 
        us_tx_c_52, us_tx_c_51, us_tx_c_50, us_tx_c_49, us_tx_c_48, 
        us_tx_c_47, us_tx_c_46, us_tx_c_45, us_tx_c_44, us_tx_c_43, 
        us_tx_c_42, us_tx_c_41, us_tx_c_40, us_tx_c_39, us_tx_c_38, 
        us_tx_c_37, us_tx_c_36, us_tx_c_35, us_tx_c_34, us_tx_c_33, 
        us_tx_c_32, us_tx_c_31, us_tx_c_30, us_tx_c_29, us_tx_c_28, 
        us_tx_c_27, us_tx_c_26, us_tx_c_25, us_tx_c_24, us_tx_c_23, 
        us_tx_c_22, us_tx_c_21, us_tx_c_20, us_tx_c_19, us_tx_c_18, 
        us_tx_c_17, us_tx_c_16, us_tx_c_15, us_tx_c_14, us_tx_c_13, 
        us_tx_c_12, us_tx_c_11, us_tx_c_10, us_tx_c_9, us_tx_c_8, 
        us_tx_c_7, us_tx_c_6, us_tx_c_5, us_tx_c_4, us_tx_c_3, us_tx_c_2, 
        us_tx_c_1, us_tx_c_0, rgb_data_c, mic_clk_c, mic_data_0_c, 
        mic_data_1_c, spi_mic_cs_n_c, spi_mic_miso_c, pll_feedback, 
        pll_lock;
    wire [1:0]pll_lock_sync;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(118[15:28])
    wire [7:0]spi_rx_shift;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(121[17:29])
    wire [7:0]spi_command;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(121[31:42])
    wire [7:0]spi_version;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(121[44:55])
    wire [2:0]spi_bit_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(122[17:30])
    wire [8:0]spi_byte_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(123[17:31])
    wire [8:0]spi_expected_last;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(123[33:50])
    
    wire expected_valid, n15097, n16;
    wire [15:0]spi_extension_length;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(125[35:55])
    wire [15:0]spi_frame_sequence;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(126[17:35])
    wire [15:0]accepted_sequence_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(126[37:58])
    wire [1:0]accepted_update_flags_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(127[17:42])
    wire [6:0]spi_channel_index;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(128[17:34])
    
    wire spi_channel_page;
    wire [1:0]spi_compact_data;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(130[17:33])
    wire [1:0]mod_level_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(131[17:30])
    
    wire mod_toggle_spi;
    wire [9:0]feed_wr_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(133[17:28])
    
    wire frame_toggle_spi, stop_toggle_spi, invalid_frame_spi, ws2812_toggle_spi;
    wire [23:0]rgb_values;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(135[17:27])
    wire [1:0]spi_rgb_captured;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(136[17:33])
    
    wire rgb_values_complete_spi;
    wire [8:0]status_bit_index;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(138[17:33])
    
    wire spi_payload_byte, staging_wr_page, n16_adj_3221;
    wire [8:0]spi_rgb_start;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(149[17:30])
    
    wire n22167, spi_audio_read_cmd, feed_we, ws2812_enable, ws2812_frame_done;
    wire [1:0]ws2812_frames_left;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(171[17:35])
    wire [23:0]phase_frac;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(174[17:27])
    
    wire phase_step_s1;
    wire [7:0]global_phase_s2;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(176[17:32])
    
    wire phase_step_s2, wrap_s2, wrap_s3, wrap_s4, wrap_s5;
    wire [8:0]run_addr_s3;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(179[17:28])
    
    wire phase_step_s3, swap_now_s3, phase_step_s4;
    wire [83:0]ev_run_hold_s5;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(183[17:31])
    wire [24:0]phase_frac_sum;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[17:31])
    wire [31:0]fpga_time;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(187[17:26])
    wire [5:0]time_divider;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(188[17:29])
    wire [3:0]link_idle;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(191[17:26])
    
    wire link_tick_d, mic_warm, mic_ultrasonic;
    wire [7:0]mic_warm_half;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(200[17:30])
    wire [3:0]mic_phase;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(201[17:26])
    wire [15:0]mic_shift_0_l;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(203[17:30])
    
    wire n143;
    wire [15:0]mic_shift_0_r;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(203[32:45])
    wire [15:0]mic_shift_1_l;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(204[17:30])
    
    wire n142;
    wire [15:0]mic_shift_1_r;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(204[32:45])
    wire [3:0]mic_sample_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(205[17:33])
    wire [63:0]mic_latest;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(206[17:27])
    wire [7:0]pcm_decim_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(208[17:32])
    wire [9:0]pcm_acc;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(209[17:24])
    wire [5:0]pcm_wr_ptr;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(211[17:27])
    wire [5:0]pcm_rd_ptr_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(212[17:31])
    wire [5:0]pcm_rd_sync1;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(213[17:29])
    wire [5:0]pcm_rd_sync2;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(213[31:43])
    wire [5:0]pcm_wr_sync1_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(214[17:33])
    wire [5:0]pcm_wr_sync2_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(214[35:51])
    wire [4:0]pcm_read_count_latched_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(215[17:43])
    wire [5:0]pcm_count_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(216[17:30])
    wire [9:0]pcm_acc_next;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(219[16:28])
    wire [6:0]mic_lo_n;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(221[17:25])
    wire [6:0]mic_window_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(222[17:33])
    wire [7:0]\mic_acc_i[0] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(223[23:32])
    wire [7:0]\mic_acc_i[1] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(223[23:32])
    wire [7:0]\mic_acc_i[2] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(223[23:32])
    wire [7:0]\mic_acc_i[3] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(223[23:32])
    wire [7:0]\mic_acc_q[0] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(224[23:32])
    wire [7:0]\mic_acc_q[1] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(224[23:32])
    wire [7:0]\mic_acc_q[2] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(224[23:32])
    wire [7:0]\mic_acc_q[3] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(224[23:32])
    wire [7:0]\mic_win_i[0] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(225[23:32])
    wire [7:0]\mic_win_i[1] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(225[23:32])
    wire [7:0]\mic_win_i[2] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(225[23:32])
    wire [7:0]\mic_win_i[3] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(225[23:32])
    wire [7:0]\mic_win_q[0] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(226[23:32])
    wire [7:0]\mic_win_q[1] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(226[23:32])
    wire [7:0]\mic_win_q[2] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(226[23:32])
    wire [7:0]\mic_win_q[3] ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(226[23:32])
    
    wire mic_bc_valid, mic_lo_i_r, mic_lo_q_r;
    wire [6:0]mic_lo_n_next;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(230[17:30])
    
    wire mic_lo_q_next;
    wire [6:0]mic_cfg_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(234[17:30])
    wire [15:0]mic_cfg_start;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(235[17:30])
    wire [15:0]mic_cfg_gap;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(236[17:28])
    wire [6:0]mic_cfg_width;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(237[17:30])
    wire [1:0]mic_run_state;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(238[17:30])
    
    wire mic_done;
    wire [15:0]mic_block_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(241[17:32])
    wire [6:0]mic_gate_index;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(242[17:31])
    wire [6:0]mic_gate_fill;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(243[17:30])
    wire [15:0]mic_gate_wait;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(244[17:30])
    
    wire mic_gate_active, mic_acc_busy;
    wire [2:0]mic_acc_state;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(248[17:30])
    wire [2:0]mic_acc_word;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(249[17:29])
    
    wire n141;
    wire [6:0]mic_acc_gate;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(250[17:29])
    
    wire mic_acc_last, mic_ram_we;
    wire [8:0]mic_ram_wr_addr;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(253[17:32])
    wire [15:0]mic_ram_wr_data;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(254[17:32])
    wire [15:0]mic_ram_rd_data;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(255[17:32])
    wire [8:0]mic_ram_rd_addr;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(259[17:32])
    
    wire n6;
    wire [7:0]mic_acc_win;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(269[23:34])
    wire [47:0]mic_cfg_hold_spi;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(273[17:33])
    
    wire mic_cfg_toggle_spi, mic_cfg_toggle_meta, mic_cfg_toggle_sync, 
        mic_cfg_toggle_seen;
    wire [3:0]mic_cfg_settle;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(275[17:31])
    wire [6:0]mic_cfg_width_w;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(278[17:32])
    wire [16:0]mic_cfg_gap_w;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[17:30])
    wire [6:0]ev_ch;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(287[17:22])
    wire [7:0]rmw_slot;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(288[17:25])
    wire [7:0]build_level_eff;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(289[17:32])
    
    wire ev_fall, ev_wrap, frame_req, swap_pending, running, active_bank;
    wire [8:0]ev_sum;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(292[17:23])
    
    wire ev_ch_hi_9, ev_ch_hi_8, ev_ch_hi_7, ev_ch_hi_6, ev_ch_hi_5, 
        ev_ch_hi_4, ev_ch_hi_3, ev_ch_hi_2, ev_ch_hi_1, ev_ch_hi_0, 
        ev_ch_lo_7, ev_ch_lo_6, ev_ch_lo_5, ev_ch_lo_4, ev_ch_lo_3, 
        ev_ch_lo_2, ev_ch_lo_1, ev_ch_lo_0, n27586, pll_clk_enable_227, 
        n28503, staging_rd_page;
    wire [7:0]staging_q;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(314[17:26])
    
    wire ev_in_clear, ev_rd_grant, active_bank_N_898;
    wire [8:0]event_rd_addr;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[17:30])
    
    wire ev_we;
    wire [83:0]ev_rd_data;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(326[17:27])
    wire [83:0]ev_wr_data;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[17:27])
    
    wire frame_toggle_meta, frame_toggle_sync, frame_toggle_seen, stop_toggle_meta, 
        stop_toggle_sync, stop_toggle_seen, ws2812_toggle_meta, ws2812_toggle_sync, 
        ws2812_toggle_seen, invalid_frame_meta, invalid_frame_sync;
    wire [15:0]pending_sequence;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(344[17:33])
    wire [15:0]accepted_sequence;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(344[35:52])
    wire [3:0]frame_settle;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(345[17:29])
    wire [3:0]ws2812_settle;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(346[17:30])
    wire [23:0]rgb_hold;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(348[17:25])
    
    wire mod_active, mod_fast;
    wire [7:0]pending_mod_level;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(352[17:34])
    wire [7:0]build_level;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(353[17:28])
    
    wire build_mod, frame_req_mod, mod_toggle_meta, mod_toggle_sync, 
        mod_toggle_seen;
    wire [3:0]mod_settle;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(357[17:27])
    wire [9:0]feed_wr;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(359[17:24])
    wire [9:0]feed_rd;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(359[26:33])
    wire [7:0]feed_q;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(360[17:23])
    wire [9:0]feed_fill;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(361[17:26])
    
    wire feed_pop;
    wire [7:0]event_level;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(380[17:28])
    
    wire stop_event, link_timeout, cs_meta, cs_sync, cs_sync_d, n25788;
    wire [127:0]status_hold;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(387[18:29])
    
    wire n10134, n10131, n15319, n25401, n25163, status_miso_q, 
        cs_fall, cs_rise, n10824, n24449, n25157, n24448;
    wire [15:0]fifo_credit_wire;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(397[17:33])
    
    wire n24447, pll_clk_enable_18;
    wire [15:0]fifo_depth_wire;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(398[17:32])
    wire [8:0]status_next_index;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(417[17:34])
    
    wire status_next_bit, status_miso_bit;
    wire [8:0]pcm_payload_bit;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(427[16:31])
    
    wire pll_clk_enable_188, pcm_audio_miso, n51, n50, n49, n48, 
        n47, n24327, n23635, payload_end, compact_end, frame_end, 
        audio_reset_end;
    wire [83:0]us_tx_next;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1019[17:27])
    
    wire n23663, n10838, n27514, n27263, n24340, n27513;
    wire [6:0]mic_lo_n_next_6__N_648;
    
    wire n25221, n16173;
    wire [6:0]mic_cfg_count_w_6__N_856;
    
    wire ev_ch_hi_10, build_idle_N_2724, staging_rd_page_N_2728, staging_rd_page_N_2729, 
        n25363, n23627, n24121, n24229, pll_clk_enable_290, pll_clk_enable_179;
    wire [15:0]status_flags_wire_15__N_1365;
    
    wire n15303, n10847, n24335, n24445;
    wire [6:0]status_next_bit_N_2770;
    
    wire n24444, n24224;
    wire [5:0]pcm_spi_sample_15__N_1381;
    
    wire n140, n139, n138, n24334, n24443, n6_adj_3222, n21171;
    wire [4:0]pcm_audio_miso_N_2783;
    
    wire n24333;
    wire [8:0]spi1_miso_N_2463;
    
    wire spi1_miso_N_2462, spi1_miso_N_2456, spi1_miso_N_2454, spi1_miso_N_2453, 
        spi1_miso_N_2452, fpga_cs_n_N_2472;
    wire [8:0]status_bit_index_8__N_1387;
    
    wire n137, n136, n135, n134, n24441, n24440, n13128, n17016, 
        n24326, n24325, n24324, n24323, n24322, n24321, spi1_sck_c_enable_35, 
        n24439, n24438, n24331;
    wire [15:0]expected_next_8__N_1406;
    
    wire n46, spi_phase_only_N_2792, n24436, n24435, n24434, spi_bit_count_2__N_1425, 
        n24433, spi_mod_feed_N_2490, n24432, n24431, n55, n54, n53, 
        n52, n25532, n25780, n25526, n18060, n24213, n17892, n17912, 
        n17985, n17914, n23623, n25522, n13537, spi_channel_page_N_2499, 
        n24343, n36, pll_clk_enable_585, n15618, n15620, n24603, 
        n13657, n27260, n23621, n20, n19, n18, n28580, n20980, 
        n24430, n20978, n27885, n24318, n24317, n24316, n25516, 
        n24315, n25776, n24429, spi1_sck_c_enable_164, invalid_frame_spi_N_2556, 
        n21157, mic_cfg_toggle_spi_N_2691, ws2812_toggle_spi_N_2565, stop_toggle_spi_N_2529, 
        frame_toggle_spi_N_2518, mod_toggle_spi_N_2510, invalid_frame_spi_N_2536, 
        n25319, n15520, spi1_sck_c_enable_147, n25775, n24428, n22299, 
        n20963, n22308, n73, n74, n17, n75, n76, n22321, n21149, 
        n25482, n27257, n60, n13, n24427, n23953, n17023, n8, 
        n70, n71, n21143, n17662;
    wire [5:0]pcm_rd_ptr_spi_5__N_1626;
    
    wire n23608, n23606, n4, n24426, wrap_s2_N_2608, n69, active_bank_N_900, 
        active_bank_N_899, n17992, n17910, n17660, n24475, n12, 
        n18006, ev_run_hold_s5_83__N_1649, n46_adj_3223, n20452, n15, 
        n17978, n13_adj_3224, n14325, n14324, n14322, n14321, n14320, 
        n14319, n14318, n14317, n14316, n14315, n14314, n14313, 
        n14312, n14311, n14310, n14309, n14308, n14307, n14306, 
        n14305, n14304, n14303, n14302, n14301, n14300, n14299, 
        n14298, n14297, n14296, n14295, n14294, n14293, n14292, 
        n14291, n14287, n14286, n14285, n14284, n14283, n14282, 
        n14281, n14280, n14279, n14278, n14277, n14276, n14275, 
        n14274, n14273, n14272, n14271, n14270, n14268, n72, n24425, 
        n24424, n27251, n17119, n21121, n24423, n14, n17981, n13_adj_3225, 
        n20429, n24215, n3217, n3218, n3219, n14267, n14266, n14265, 
        n14264, n109, pll_clk_enable_522, n6_adj_3226, n10097, n21099, 
        n10, spi1_sck_c_enable_161, n17960, n27808, n24422, n18028, 
        n21097, n6_adj_3227, pll_clk_enable_86, pll_clk_enable_87, n24421, 
        n24311, n24420, n14250, n11, n3369, ws2812_enable_N_2602, 
        ws2812_enable_N_2601, n24419, n3424, n3425, n26588, n38, 
        n14263, n14262, n14261, n14260, n14259, n14258, n14257, 
        n14256, feed_rd_9__N_1712, frame_req_N_2710, n3639, n24417, 
        n24416, frame_req_mod_N_2752, ws2812_settle_3__N_1717, ws2812_enable_N_2606, 
        n10_adj_3228, n27793, n27794;
    wire [15:0]accepted_sequence_15__N_1001;
    
    wire n14255, n14254, n14253, n14252, n14251, n25923, n27926, 
        n100, pll_clk_enable_252, n5, n25131, ws2812_enable_N_2588, 
        n24415, spi1_sck_c_enable_34, spi1_sck_c_enable_148, n124, n17902, 
        pll_clk_enable_88, n27925, n28145, n28144, n28143, n20403, 
        spi1_sck_c_enable_16, n24414, n31, n4_adj_3229, n13_adj_3230, 
        n28142, ev_fall_N_2693, swap_pending_N_2717, n17894, n25404, 
        n25436, pll_clk_enable_232, n27239, n27236, n17896, n17898, 
        n17488, n27923, n28141, n13_adj_3231, n17900, n23, n25320, 
        n27233, n27287, n27230, n27922, n24413, n23629, n28140, 
        n25450, n27227, n17181, n14_adj_3232, n25765, n27224, n27888, 
        n38_adj_3233, n39, n40, n41, n42, n43, n44, n45, n109_adj_3234, 
        n20_adj_3235, n27221, n24409, n27866, n19_adj_3236, n18_adj_3237, 
        n14_adj_3238, n71_adj_3239, n28139, mic_lo_i_r_N_2639, pll_clk_enable_577, 
        n27212, n15621, n27906, n17882, n24408, n27209, n25764, 
        n144, n28235, n17885, n24407, n17886, n24406, n24405, 
        n4541, n30, n31_adj_3240, n32, n33, n34, n35, n15627, 
        n15625, n15623, n15619, n4570, n24404, n24, n23_adj_3241, 
        n24403, pll_clk_enable_129, n24402, n4599, n22, n27921, 
        n17888, n145, pll_clk_enable_185, n4628, n24310, n24400, 
        n24330;
    wire [5:0]pcm_fifo_N_2617;
    
    wire n27191, n27188, n27919, n27284, n15_adj_3242, n29, n23625, 
        n14_adj_3243, n27185, n27, n12_adj_3244, spi1_sck_c_enable_109, 
        n25762, n27179, n16_adj_3245, n26825, n24399, n27176, n92, 
        n24309, n24307, n24306, n24305, n24303, n32_adj_3246, n6_adj_3247, 
        n27173, n24302, n86, n24398, n27164, n27917, n24223, n23664, 
        n26905, n24220, n24397, n27916, n27161, n24329, n27158, 
        n24535, spi1_sck_c_enable_64, n24301, n25209, n26901, n8_adj_3248, 
        n24300, spi1_sck_c_enable_79, n4_adj_3249, n4_adj_3250, spi1_sck_c_enable_124, 
        n27155, n26897, n27353, n25488, n35_adj_3251, n27909, n23614, 
        n23612, n27352, n23610, n25758, n17956, n17916, n153, 
        n154, n155, n156, n157, n158, n159, n160, n161, n162, 
        n163, n164, n165, n25441, n17908, n27140, n18052, n4_adj_3252, 
        n25678, n24392, n148, n152, n151, n150, n149, n147, 
        n146, n27914, n25447, n10_adj_3253, n27137, spi1_sck_c_enable_159, 
        pll_clk_enable_25, n25431, n16697, n27134, n24391, n15732, 
        n24212, n24216, n27913, n27131, n24390, n5433, n24389, 
        n5439, n5440, n40_adj_3254, n39_adj_3255, n38_adj_3256, n37, 
        n36_adj_3257, n35_adj_3258, n34_adj_3259, n15318, spi1_sck_c_enable_153, 
        pll_clk_enable_102, spi1_sck_c_enable_139, spi1_sck_c_enable_117, 
        spi1_sck_c_enable_101, n20469, pll_clk_enable_236, n25929, n15304, 
        n15320, n15_adj_3260, n14_adj_3261, n16375, pll_clk_enable_165, 
        spi1_sck_c_enable_171, spi1_sck_c_enable_45, pll_clk_enable_169, 
        n20439, pll_clk_enable_528, n17206, pll_clk_enable_74, n16386, 
        n4_adj_3262, n27870, n50_adj_3263, n49_adj_3264, n48_adj_3265, 
        n47_adj_3266, n46_adj_3267, n45_adj_3268, n44_adj_3269, n43_adj_3270, 
        n42_adj_3271, mic_clk_N_2474, mic_warm_N_1918, n28576, spi1_sck_c_enable_46, 
        pll_clk_enable_260, mic_bc_valid_N_2628, n5710, n5711, n5712, 
        n5713, n5714, n5715, n5716, n5717, n5718, n5719, n5720, 
        n5721, n5722, n5723, n5724, n5725, n5726, n5727, n5728, 
        n5729, n5730, n5731, n5732, n5733, n5734, n5735, n5736, 
        n5737, n5738, n5739, n5740, n5741, n5743, n5744, n5745, 
        n5746, n5747, n5748, n5749, n5750, n5751, n5752, n5753, 
        n5754, n5755, n5756, n5757, n5758, n5759, n5760, n5761, 
        n5762, n5763, n5764, n5765, n5766, n5767, n5768, n5769, 
        n5770, n5771, n5772, n5773, n5774, pll_clk_enable_587, pll_clk_enable_521, 
        n40_adj_3272, n39_adj_3273, n38_adj_3274, n37_adj_3275, n36_adj_3276, 
        n35_adj_3277, n34_adj_3278, n18950, n18958, n27873, n45_adj_3279, 
        n44_adj_3280, n43_adj_3281, n42_adj_3282, n41_adj_3283, n40_adj_3284, 
        n39_adj_3285, n38_adj_3286, n25407, pll_clk_enable_523, n24506, 
        pll_clk_enable_524, n10_adj_3287, n8_adj_3288, n6_adj_3289, 
        n4_adj_3290, n27281, n12_adj_3291, n10_adj_3292, n8_adj_3293, 
        n6_adj_3294, n4_adj_3295, n18965, n93, n35_adj_3296, n34_adj_3297, 
        n33_adj_3298, n32_adj_3299, n31_adj_3300, n30_adj_3301, n78, 
        pll_clk_enable_526, n45_adj_3302, n44_adj_3303, n43_adj_3304, 
        n42_adj_3305, n41_adj_3306, n40_adj_3307, n39_adj_3308, n38_adj_3309, 
        pll_clk_enable_503, n13_adj_3310, n24376, n24375, n13809, 
        pll_clk_enable_14, n9, n24374, n24373, n13789, n15067, pll_clk_enable_22, 
        n10_adj_3311, n4_adj_3312, n17018, n14_adj_3313, n9_adj_3314, 
        n17014, n27110, pll_clk_enable_267, n27908, n26573, n12_adj_3315, 
        n24296, n25388, n26821, n27107, n27278, pll_clk_enable_234, 
        n15337, n27882, n28, n5_adj_3316, n24342, n25748, n24368, 
        pll_clk_enable_12, n25444, n25337, spi1_sck_c_enable_131, spi1_sck_c_enable_85, 
        spi1_sck_c_enable_71, spi1_sck_c_enable_56, n27907, n24367, 
        n24366, n24211, n27_adj_3317, n24365, n17020, n8_adj_3318, 
        n24364, n24363, n27905, n1, mic_cfg_settle_3__N_2146, mic_acc_busy_N_2299, 
        n24362, n24361, n24360, n27086, n26689, n25925, n24518, 
        n18737, n27083, n24359, n24358, n27912, n85, n84, n83, 
        n82, n20467, n25492, n27915, n81, n80, n79, n78_adj_3319, 
        n77, n76_adj_3320, n75_adj_3321, n74_adj_3322, n73_adj_3323, 
        n72_adj_3324, n71_adj_3325, n70_adj_3326, n23658, n24357;
    wire [3:0]mic_cfg_settle_3__N_2142;
    
    wire n24733, n24356, n25675, n27275, n21845, n17873, n17198, 
        n27904, spi1_sck_c_enable_20, n18757, n62, n24355, n53_adj_3327, 
        n27068, n23659, n24341, n18760, n27065, n27062, n27903, 
        n7, n21141, n25730, n27901, n24354, n24353, n17128, n18035, 
        n17906, n27059, n17904, n13663, n27056, n24295, n24294;
    wire [1:0]mic_run_state_1__N_2410;
    
    wire n27272, n24293, n17934, n28579, n23660, n13795, n24352, 
        n25725, n13791, n25724, n27053, n27050, n27896, n24696, 
        n27895, n28566, n25720, n7_adj_3328, n28565, n28564, n28562, 
        n24351, n27047, n27918, mic_acc_gate_6__N_2283, mic_acc_busy_N_2302, 
        n6864, n6865, n6866, n6867, n6868, n6869, n6870, n6871, 
        n6872, n6873, n6874, n6875, n6876, n6877, n6878, n6879, 
        n28368, pll_clk_enable_77, n28367, n28366, n28090, n24350, 
        n12102, n12094, n12100, n12092, mic_acc_last_N_2674, n24287, 
        n24286, n12090, n24285, n15622, n15624, n15626, pll_clk_enable_101, 
        mic_acc_last_N_2673, n17901, n17903, n17905, n17907, n17909, 
        n17911, n17913, n17915, n12098, n24284, n12096, n17921, 
        mic_gate_active_N_2306, n23631;
    wire [2:0]mic_acc_state_2__N_2347;
    
    wire mic_acc_busy_N_2293, mic_acc_last_N_2669, n7025, n7026;
    wire [2:0]mic_acc_word_2__N_2332;
    wire [15:0]mic_ram_wr_data_15__N_2316;
    wire [6:0]mic_acc_last_N_2675;
    wire [6:0]mic_done_N_2657;
    
    wire n12_adj_3329, n25712, n77_adj_3330, n25706, spi1_sck_c_enable_163, 
        n24349, n25484, n12_adj_3331, n24280, n24279, n24278, n24276, 
        n24275, n24274, n10_adj_3332, n27826, n24269, n24268, n24267, 
        n24265, n27825, mic_acc_busy_N_2292, n24264, mic_ram_we_N_2683, 
        n17232, n25705, n27038, n10_adj_3333, n25329, n25449;
    wire [2:0]mic_acc_state_2__N_750;
    
    wire n24348, n17225, n24568, n17216, mic_done_N_2650, n24347, 
        n27035, n27748, n27893, n24346, n17219, spi1_sck_c_enable_160, 
        n21020, n28340, n27892, n27811, n27810, n28339, n28338, 
        n27801, n27800, n27799, n27798, pll_clk_enable_171, n27795, 
        n27791, n28337, n28336, n28335, n28334, n27763, n27762, 
        n27879, n27751, n27890, n27889, n27032, n4_adj_3334, spi1_sck_c_enable_162, 
        n17194, n14249, n24345, n17183, n4_adj_3335, n10868;
    wire [7:0]rd_data_7__N_2913;
    
    wire n17166, n18_adj_3336, n27864, n11_adj_3337, n27806, n25796, 
        n17_adj_3338, n17148, n25794, n23661;
    wire [14:0]reset_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(19[16:27])
    
    wire enable_N_2977, n24263, n24262, n24261, n24260, n24259, 
        n24258, n24256, n24255, n24254, n24253, n24252, n24251, 
        n24250, n24249, n24491, n24248, n24247, n25792, spi1_sck_c_enable_48, 
        n27029, n27026, n27884, n23662, n25790, n27408, n25381, 
        n24246, n17144, n27797, n25352, n27883, n24245, n24244, 
        n8_adj_3339, n17132, n27023, n27020, pll_clk_enable_7, n24243, 
        n24242, n24239, n24238, n24237, n24236, n24235, n24234, 
        n24233, n24232, n24231, n24230, n24228, n24219, n24218, 
        n27407, n8_adj_3340, n21005, spi1_sck_c_enable_93, n24217, 
        n24226, n24221, n24222, n24225, n24210, n27017, n23633, 
        n25616, n17106, n12_adj_3341, n7_adj_3342, n27014, n27406, 
        n25604, n27269, n11_adj_3343, n27011, n27924, n12_adj_3344, 
        n25679, n10_adj_3345, n18_adj_3346, n25594, n28023, n27405, 
        n25677, n25676, n85_adj_3347, n27002, n28245, n27404, n27897, 
        n28022, n28244, n28243, n28021, n28242, n28241, n28240, 
        n28239, n28237, n25582, n26999, n27894, n28236, n25576, 
        n6_adj_3348, n26996, n23793, n16_adj_3349, n27875, n8_adj_3350, 
        n25574, n21198, n25570, n27891, n25568, spi1_sck_N_161_enable_9, 
        n25564, n17887, n23619, n97, n17889, n17891, n17893, n17895, 
        n17897, n17890, n10892, n10893, n10894, n17899, n10903, 
        n10904, n10906, n10907, n10908, n10909, n26993, n16482, 
        n26990, n16476, n16474, n27874, pll_clk_enable_166, n26, 
        n26987, pll_clk_enable_42, n25665, n26984, n25664, pll_clk_enable_335, 
        n27872, pll_clk_enable_363, pll_clk_enable_8, pll_clk_enable_426, 
        pll_clk_enable_488, n27871, pll_clk_enable_589, n16462, n10975, 
        n16460, n27868, n25663, n10989, n25480, n4_adj_3351, n2, 
        n16454, n16452, n27863, spi1_sck_c_enable_47, n27867, n26981, 
        n13601, n26978, n28577, n24615, n13597, n6_adj_3352, n78_adj_3353, 
        n17044, n23617, n4_adj_3354, pll_clk_enable_84, n11116, n25, 
        n18_adj_3355, n26975, n17_adj_3356, pll_clk_enable_510, n17_adj_3357, 
        n27865;
    
    VHI i2 (.Z(VCC_net));
    INV i16599 (.A(spi1_sck_c), .Z(spi1_sck_N_161));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(76[24:32])
    FD1S3AY cs_meta_1212 (.D(fpga_cs_n_c), .CK(pll_clk), .Q(cs_meta)) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(391[12] 395[8])
    defparam cs_meta_1212.GSR = "DISABLED";
    FD1S3AX mem_3378 (.D(n71), .CK(pll_clk), .Q(n14264));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3378.GSR = "DISABLED";
    LUT4 i9532_2_lut (.A(spi_bit_count[2]), .B(spi_bit_count[1]), .Z(n20452)) /* synthesis lut_function=(A (B)) */ ;
    defparam i9532_2_lut.init = 16'h8888;
    CCU2D sub_836_add_2_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(pcm_wr_ptr[0]), .B1(pcm_rd_sync2[0]), .C1(GND_net), .D1(GND_net), 
          .COUT(n24419));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(858[25:52])
    defparam sub_836_add_2_1.INIT0 = 16'h0000;
    defparam sub_836_add_2_1.INIT1 = 16'h5999;
    defparam sub_836_add_2_1.INJECT1_0 = "NO";
    defparam sub_836_add_2_1.INJECT1_1 = "NO";
    FD1P3AX spi_update_flags__i2 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_20), 
            .CK(spi1_sck_c), .Q(expected_next_8__N_1406[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_update_flags__i2.GSR = "ENABLED";
    LUT4 n10847_bdd_2_lut (.A(mic_run_state_1__N_2410[1]), .B(n28566), .Z(n17488)) /* synthesis lut_function=(A+(B)) */ ;
    defparam n10847_bdd_2_lut.init = 16'heeee;
    FD1S3AY cs_sync_1213 (.D(cs_meta), .CK(pll_clk), .Q(cs_sync)) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(391[12] 395[8])
    defparam cs_sync_1213.GSR = "DISABLED";
    PFUMX i16390 (.BLUT(n27897), .ALUT(n28242), .C0(pcm_spi_sample_15__N_1381[4]), 
          .Z(n28243));
    OB us_tx_pad_68 (.I(us_tx_c_68), .O(us_tx[68]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    FD1S3AY cs_sync_d_1214 (.D(cs_sync), .CK(pll_clk), .Q(cs_sync_d)) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(391[12] 395[8])
    defparam cs_sync_d_1214.GSR = "DISABLED";
    FD1S3AX status_miso_q_1215 (.D(status_next_bit), .CK(spi1_sck_N_161), 
            .Q(status_miso_q)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(424[24:57])
    defparam status_miso_q_1215.GSR = "ENABLED";
    FD1P3AX pcm_wr_ptr_3126__i5 (.D(n30_adj_3301), .SP(pll_clk_enable_8), 
            .CK(pll_clk), .Q(pcm_wr_ptr[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126__i5.GSR = "DISABLED";
    FD1P3AX pcm_wr_ptr_3126__i4 (.D(n31_adj_3300), .SP(pll_clk_enable_8), 
            .CK(pll_clk), .Q(pcm_wr_ptr[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126__i4.GSR = "DISABLED";
    LUT4 i6731_1_lut (.A(mic_run_state_1__N_2410[1]), .Z(mic_run_state_1__N_2410[0])) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(929[9] 950[12])
    defparam i6731_1_lut.init = 16'h5555;
    LUT4 ev_run_hold_s5_83__I_0_i26_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_25), .D(ev_run_hold_s5[25]), .Z(us_tx_next[25])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i26_3_lut_4_lut.init = 16'hbf40;
    FD1S3AX feed_wr_spi_3119__i0 (.D(n55), .CK(spi1_sck_c), .Q(feed_wr_spi[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i0.GSR = "DISABLED";
    FD1P3AX pcm_wr_ptr_3126__i3 (.D(n32_adj_3299), .SP(pll_clk_enable_8), 
            .CK(pll_clk), .Q(pcm_wr_ptr[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126__i3.GSR = "DISABLED";
    LUT4 i9781_4_lut (.A(ev_rd_data[12]), .B(ev_in_clear), .C(ev_ch_hi_1), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[12])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9781_4_lut.init = 16'h1222;
    FD1P3AX pcm_wr_ptr_3126__i2 (.D(n33_adj_3298), .SP(pll_clk_enable_8), 
            .CK(pll_clk), .Q(pcm_wr_ptr[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126__i2.GSR = "DISABLED";
    FD1P3AX pcm_wr_ptr_3126__i1 (.D(n34_adj_3297), .SP(pll_clk_enable_8), 
            .CK(pll_clk), .Q(pcm_wr_ptr[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126__i1.GSR = "DISABLED";
    FD1S3AX spi_rx_shift_i1 (.D(spi1_mosi_c_0), .CK(spi1_sck_c), .Q(spi_rx_shift[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_rx_shift_i1.GSR = "ENABLED";
    LUT4 ev_run_hold_s5_83__I_0_i25_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_24), .D(ev_run_hold_s5[24]), .Z(us_tx_next[24])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i25_3_lut_4_lut.init = 16'hbf40;
    LUT4 i9721_4_lut (.A(ev_rd_data[72]), .B(ev_in_clear), .C(ev_ch_hi_9), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[72])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9721_4_lut.init = 16'h1222;
    FD1P3AX spi_version_i0_i7 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_16), 
            .CK(spi1_sck_c), .Q(spi_version[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_version_i0_i7.GSR = "ENABLED";
    L6MUX21 i16388 (.D0(n28240), .D1(n27905), .SD(status_bit_index[2]), 
            .Z(n28241));
    LUT4 i14785_2_lut (.A(status_hold[76]), .B(status_next_index[1]), .Z(n25776)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam i14785_2_lut.init = 16'h8888;
    FD1P3AX spi_version_i0_i6 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_16), 
            .CK(spi1_sck_c), .Q(spi_version[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_version_i0_i6.GSR = "ENABLED";
    FD1P3AX spi_version_i0_i5 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_16), 
            .CK(spi1_sck_c), .Q(spi_version[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_version_i0_i5.GSR = "ENABLED";
    PFUMX i16386 (.BLUT(n27885), .ALUT(n28239), .C0(pcm_spi_sample_15__N_1381[4]), 
          .Z(n28240));
    LUT4 i1_3_lut (.A(n12092), .B(n12094), .C(n12_adj_3329), .Z(n16452)) /* synthesis lut_function=(!(A (B+(C))+!A !(B+(C)))) */ ;
    defparam i1_3_lut.init = 16'h5656;
    FD1P3AX spi_version_i0_i4 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_16), 
            .CK(spi1_sck_c), .Q(spi_version[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_version_i0_i4.GSR = "ENABLED";
    LUT4 i4383_3_lut (.A(ev_in_clear), .B(pll_clk_enable_510), .C(ev_sum[8]), 
         .Z(n15318)) /* synthesis lut_function=(A (B+!(C))+!A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i4383_3_lut.init = 16'hcece;
    LUT4 ev_run_hold_s5_83__I_0_i24_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_23), .D(ev_run_hold_s5[23]), .Z(us_tx_next[23])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i24_3_lut_4_lut.init = 16'hbf40;
    CCU2D pcm_decim_count_3127_add_4_9 (.A0(pcm_decim_count[7]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24296), .S0(n38_adj_3309));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127_add_4_9.INIT0 = 16'hfaaa;
    defparam pcm_decim_count_3127_add_4_9.INIT1 = 16'h0000;
    defparam pcm_decim_count_3127_add_4_9.INJECT1_0 = "NO";
    defparam pcm_decim_count_3127_add_4_9.INJECT1_1 = "NO";
    LUT4 reduce_or_1682_i1_3_lut (.A(n10097), .B(ev_sum[8]), .C(ev_in_clear), 
         .Z(n10131)) /* synthesis lut_function=(A+(B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam reduce_or_1682_i1_3_lut.init = 16'heaea;
    FD1P3AX spi_version_i0_i3 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_16), 
            .CK(spi1_sck_c), .Q(spi_version[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_version_i0_i3.GSR = "ENABLED";
    FD1P3AX spi_version_i0_i2 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_16), 
            .CK(spi1_sck_c), .Q(spi_version[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_version_i0_i2.GSR = "ENABLED";
    LUT4 i9720_4_lut (.A(ev_rd_data[73]), .B(ev_in_clear), .C(ev_ch_hi_9), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[73])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9720_4_lut.init = 16'h1222;
    FD1S3AX global_phase_s2_3120__i0 (.D(n45), .CK(pll_clk), .Q(global_phase_s2[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120__i0.GSR = "DISABLED";
    FD1P3AX spi_version_i0_i1 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_16), 
            .CK(spi1_sck_c), .Q(spi_version[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_version_i0_i1.GSR = "ENABLED";
    PFUMX i16384 (.BLUT(n28236), .ALUT(n10847), .C0(mic_warm), .Z(n28237));
    FD1P3IX mod_active_1295 (.D(mod_level_spi[0]), .SP(pll_clk_enable_18), 
            .CD(n10838), .CK(pll_clk), .Q(mod_active)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mod_active_1295.GSR = "DISABLED";
    FD1P3AX spi_compact_data_i0_i0 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_35), 
            .CK(spi1_sck_c), .Q(spi_compact_data[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_compact_data_i0_i0.GSR = "DISABLED";
    FD1P3IX frame_req_1287 (.D(n28580), .SP(pll_clk_enable_7), .CD(n16386), 
            .CK(pll_clk), .Q(frame_req)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam frame_req_1287.GSR = "DISABLED";
    LUT4 i2_3_lut (.A(n8_adj_3340), .B(n12096), .C(n12098), .Z(n12_adj_3329)) /* synthesis lut_function=(A+(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(494[50:75])
    defparam i2_3_lut.init = 16'hfefe;
    FD1P3AX accepted_sequence_spi_i0_i0 (.D(spi_frame_sequence[0]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i0.GSR = "DISABLED";
    CCU2D pcm_decim_count_3127_add_4_7 (.A0(pcm_decim_count[5]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(pcm_decim_count[6]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24295), .COUT(n24296), .S0(n40_adj_3307), 
          .S1(n39_adj_3308));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127_add_4_7.INIT0 = 16'hfaaa;
    defparam pcm_decim_count_3127_add_4_7.INIT1 = 16'hfaaa;
    defparam pcm_decim_count_3127_add_4_7.INJECT1_0 = "NO";
    defparam pcm_decim_count_3127_add_4_7.INJECT1_1 = "NO";
    OB us_tx_pad_69 (.I(us_tx_c_69), .O(us_tx[69]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    CCU2D feed_rd_3123_add_4_11 (.A0(n23619), .B0(frame_req_N_2710), .C0(feed_rd[8]), 
          .D0(n21020), .A1(n23617), .B1(frame_req_N_2710), .C1(feed_rd[9]), 
          .D1(n21020), .CIN(n24417), .S0(n70), .S1(n69));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123_add_4_11.INIT0 = 16'h5a9a;
    defparam feed_rd_3123_add_4_11.INIT1 = 16'h5a9a;
    defparam feed_rd_3123_add_4_11.INJECT1_0 = "NO";
    defparam feed_rd_3123_add_4_11.INJECT1_1 = "NO";
    FD1P3AX accepted_sequence_spi_i0_i15 (.D(spi_frame_sequence[15]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[15]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i15.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i14 (.D(spi_frame_sequence[14]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[14]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i14.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i13 (.D(spi_frame_sequence[13]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[13]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i13.GSR = "DISABLED";
    CCU2D pcm_decim_count_3127_add_4_5 (.A0(pcm_decim_count[3]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(pcm_decim_count[4]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24294), .COUT(n24295), .S0(n42_adj_3305), 
          .S1(n41_adj_3306));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127_add_4_5.INIT0 = 16'hfaaa;
    defparam pcm_decim_count_3127_add_4_5.INIT1 = 16'hfaaa;
    defparam pcm_decim_count_3127_add_4_5.INJECT1_0 = "NO";
    defparam pcm_decim_count_3127_add_4_5.INJECT1_1 = "NO";
    OB us_tx_pad_70 (.I(us_tx_c_70), .O(us_tx[70]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    LUT4 n14309_bdd_3_lut (.A(n14309), .B(n14310), .C(status_bit_index[0]), 
         .Z(n28242)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n14309_bdd_3_lut.init = 16'hacac;
    OB us_tx_pad_71 (.I(us_tx_c_71), .O(us_tx[71]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_72 (.I(us_tx_c_72), .O(us_tx[72]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_73 (.I(us_tx_c_73), .O(us_tx[73]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_74 (.I(us_tx_c_74), .O(us_tx[74]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_75 (.I(us_tx_c_75), .O(us_tx[75]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_76 (.I(us_tx_c_76), .O(us_tx[76]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    LUT4 i15_3_lut_4_lut (.A(ev_wrap), .B(ev_fall), .C(ev_fall_N_2693), 
         .D(pll_clk_enable_510), .Z(pll_clk_enable_165)) /* synthesis lut_function=(!(A (C+!(D))+!A !(B (C+(D))+!B !(C+!(D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(766[26] 774[20])
    defparam i15_3_lut_4_lut.init = 16'h4f40;
    LUT4 i9719_4_lut (.A(ev_rd_data[74]), .B(ev_in_clear), .C(ev_ch_hi_9), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[74])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9719_4_lut.init = 16'h1222;
    LUT4 i4_4_lut (.A(n86), .B(pcm_decim_count[2]), .C(n27), .D(n6_adj_3348), 
         .Z(pll_clk_enable_8)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;
    defparam i4_4_lut.init = 16'h2000;
    LUT4 i1_4_lut (.A(staging_rd_page_N_2728), .B(staging_rd_page_N_2729), 
         .C(n10134), .D(phase_step_s3), .Z(n25337)) /* synthesis lut_function=(A+(B (C+(D))+!B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i1_4_lut.init = 16'hfefa;
    FD1P3AX accepted_sequence_spi_i0_i12 (.D(spi_frame_sequence[12]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[12]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i12.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i11 (.D(spi_frame_sequence[11]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[11]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i11.GSR = "DISABLED";
    LUT4 i9718_4_lut (.A(ev_rd_data[75]), .B(ev_in_clear), .C(ev_ch_hi_9), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[75])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9718_4_lut.init = 16'h1222;
    FD1P3AX spi_version_i0_i0 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_16), 
            .CK(spi1_sck_c), .Q(spi_version[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_version_i0_i0.GSR = "ENABLED";
    FD1P3AX pcm_wr_ptr_3126__i0 (.D(n35_adj_3296), .SP(pll_clk_enable_8), 
            .CK(pll_clk), .Q(pcm_wr_ptr[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126__i0.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i10 (.D(spi_frame_sequence[10]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[10]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i10.GSR = "DISABLED";
    CCU2D pcm_decim_count_3127_add_4_3 (.A0(pcm_decim_count[1]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(pcm_decim_count[2]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24293), .COUT(n24294), .S0(n44_adj_3303), 
          .S1(n43_adj_3304));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127_add_4_3.INIT0 = 16'hfaaa;
    defparam pcm_decim_count_3127_add_4_3.INIT1 = 16'hfaaa;
    defparam pcm_decim_count_3127_add_4_3.INJECT1_0 = "NO";
    defparam pcm_decim_count_3127_add_4_3.INJECT1_1 = "NO";
    FD1P3AX accepted_sequence_spi_i0_i9 (.D(spi_frame_sequence[9]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[9]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i9.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i8 (.D(spi_frame_sequence[8]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[8]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i8.GSR = "DISABLED";
    LUT4 i9717_4_lut (.A(ev_rd_data[76]), .B(ev_in_clear), .C(ev_ch_hi_9), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[76])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9717_4_lut.init = 16'h1222;
    FD1P3AX spi_update_flags__i1 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_20), 
            .CK(spi1_sck_c), .Q(spi_rgb_start[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_update_flags__i1.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i0 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_56), 
            .CK(spi1_sck_c), .Q(spi_extension_length[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i0.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i0 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_71), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i0.GSR = "ENABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i0 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_85), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i0.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i0 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_131), 
            .CK(spi1_sck_c), .Q(rgb_values[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i0.GSR = "DISABLED";
    FD1P3AX mod_level_spi_i0_i0 (.D(spi_compact_data[0]), .SP(spi1_sck_c_enable_148), 
            .CK(spi1_sck_c), .Q(mod_level_spi[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mod_level_spi_i0_i0.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i7 (.D(spi_frame_sequence[7]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[7]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i7.GSR = "DISABLED";
    FD1P3IX mic_window_count__i0 (.D(n10903), .SP(pll_clk_enable_101), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_window_count[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_window_count__i0.GSR = "DISABLED";
    FD1S3IX mod_settle__i0 (.D(n17660), .CK(pll_clk), .CD(n15732), .Q(mod_settle[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mod_settle__i0.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync1_i0 (.D(pcm_rd_ptr_spi[0]), .CK(pll_clk), .Q(pcm_rd_sync1[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync1_i0.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync2_i0 (.D(pcm_rd_sync1[0]), .CK(pll_clk), .Q(pcm_rd_sync2[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync2_i0.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync1_spi_i0 (.D(pcm_wr_ptr[0]), .CK(spi1_sck_c), .Q(pcm_wr_sync1_spi[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync1_spi_i0.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync2_spi_i0 (.D(pcm_wr_sync1_spi[0]), .CK(spi1_sck_c), 
            .Q(pcm_wr_sync2_spi[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync2_spi_i0.GSR = "DISABLED";
    FD1P3AX pcm_rd_ptr_spi_i0 (.D(pcm_rd_ptr_spi_5__N_1626[0]), .SP(spi1_sck_c_enable_153), 
            .CK(spi1_sck_c), .Q(pcm_rd_ptr_spi[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_rd_ptr_spi_i0.GSR = "DISABLED";
    FD1S3AX phase_frac_i0 (.D(phase_frac_sum[0]), .CK(pll_clk), .Q(phase_frac[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i0.GSR = "DISABLED";
    LUT4 ev_run_hold_s5_83__I_0_i17_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_16), .D(ev_run_hold_s5[16]), .Z(us_tx_next[16])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i17_3_lut_4_lut.init = 16'hbf40;
    FD1P3IX pending_mod_level__i0 (.D(feed_q[0]), .SP(pll_clk_enable_129), 
            .CD(n13791), .CK(pll_clk), .Q(pending_mod_level[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_mod_level__i0.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i6 (.D(spi_frame_sequence[6]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i6.GSR = "DISABLED";
    PFUMX i16116 (.BLUT(n27799), .ALUT(n27797), .C0(spi_byte_count[4]), 
          .Z(n27800));
    LUT4 i9716_4_lut (.A(ev_rd_data[77]), .B(ev_in_clear), .C(ev_ch_hi_9), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[77])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9716_4_lut.init = 16'h1222;
    FD1P3AX accepted_sequence_spi_i0_i5 (.D(spi_frame_sequence[5]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[5]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i5.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i4 (.D(spi_frame_sequence[4]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i4.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i3 (.D(spi_frame_sequence[3]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[3]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i3.GSR = "DISABLED";
    FD1P3AX accepted_sequence_spi_i0_i2 (.D(spi_frame_sequence[2]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i2.GSR = "DISABLED";
    FD1P3IX mic_bc_valid_1318 (.D(mic_bc_valid_N_2628), .SP(pll_clk_enable_12), 
            .CD(mic_run_state_1__N_2410[1]), .CK(pll_clk), .Q(mic_bc_valid)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_bc_valid_1318.GSR = "DISABLED";
    FD1P3AX accepted_update_flags_spi_i0_i0 (.D(spi_rgb_start[7]), .SP(spi1_sck_c_enable_161), 
            .CK(spi1_sck_c), .Q(accepted_update_flags_spi[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_update_flags_spi_i0_i0.GSR = "DISABLED";
    LUT4 i1_2_lut (.A(spi_payload_byte), .B(n17166), .Z(spi1_sck_c_enable_48)) /* synthesis lut_function=(A (B)) */ ;
    defparam i1_2_lut.init = 16'h8888;
    FD1P3AX accepted_sequence_spi_i0_i1 (.D(spi_frame_sequence[1]), .SP(spi1_sck_c_enable_34), 
            .CK(spi1_sck_c), .Q(accepted_sequence_spi[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_sequence_spi_i0_i1.GSR = "DISABLED";
    CCU2D feed_wr_spi_3119_add_4_11 (.A0(feed_wr_spi[9]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24265), .S0(n46));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119_add_4_11.INIT0 = 16'hfaaa;
    defparam feed_wr_spi_3119_add_4_11.INIT1 = 16'h0000;
    defparam feed_wr_spi_3119_add_4_11.INJECT1_0 = "NO";
    defparam feed_wr_spi_3119_add_4_11.INJECT1_1 = "NO";
    FD1P3AX mic_cfg_start_i0_i0 (.D(mic_cfg_hold_spi[8]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i0.GSR = "DISABLED";
    LUT4 i1_2_lut_adj_144 (.A(mic_window_count[3]), .B(mic_window_count[0]), 
         .Z(n5)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i1_2_lut_adj_144.init = 16'heeee;
    LUT4 i9715_4_lut (.A(ev_rd_data[78]), .B(ev_in_clear), .C(ev_ch_hi_9), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[78])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9715_4_lut.init = 16'h1222;
    LUT4 i9780_4_lut (.A(ev_rd_data[13]), .B(ev_in_clear), .C(ev_ch_hi_1), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[13])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9780_4_lut.init = 16'h1222;
    LUT4 i9779_4_lut (.A(ev_rd_data[14]), .B(ev_in_clear), .C(ev_ch_hi_1), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[14])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9779_4_lut.init = 16'h1222;
    LUT4 i9714_4_lut (.A(ev_rd_data[79]), .B(ev_in_clear), .C(ev_ch_hi_9), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[79])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9714_4_lut.init = 16'h1222;
    LUT4 i2_4_lut (.A(mic_window_count[6]), .B(mic_window_count[1]), .C(n25582), 
         .D(mic_window_count[4]), .Z(n6_adj_3227)) /* synthesis lut_function=((B+((D)+!C))+!A) */ ;
    defparam i2_4_lut.init = 16'hffdf;
    LUT4 i9713_4_lut (.A(ev_rd_data[80]), .B(ev_in_clear), .C(ev_ch_hi_10), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[80])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9713_4_lut.init = 16'h1222;
    DPR16X4C pcm_fifo7 (.DI0(GND_net), .DI1(GND_net), .DI2(GND_net), .DI3(GND_net), 
            .WAD0(pcm_wr_ptr[0]), .WAD1(pcm_wr_ptr[1]), .WAD2(pcm_wr_ptr[2]), 
            .WAD3(pcm_wr_ptr[3]), .WCK(pll_clk), .WRE(n14325), .RAD0(pcm_spi_sample_15__N_1381[0]), 
            .RAD1(pcm_spi_sample_15__N_1381[1]), .RAD2(pcm_spi_sample_15__N_1381[2]), 
            .RAD3(pcm_spi_sample_15__N_1381[3]), .DO0(n14307), .DO1(n14308), 
            .DO2(n14309), .DO3(n14310));
    defparam pcm_fifo7.initval = "0x0000000000000000";
    FD1S3IX mic_acc_last_1350 (.D(mic_acc_last_N_2669), .CK(pll_clk), .CD(mic_acc_busy_N_2292), 
            .Q(mic_acc_last)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_last_1350.GSR = "DISABLED";
    CCU2D feed_wr_spi_3119_add_4_9 (.A0(feed_wr_spi[7]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(feed_wr_spi[8]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24264), .COUT(n24265), .S0(n48), .S1(n47));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119_add_4_9.INIT0 = 16'hfaaa;
    defparam feed_wr_spi_3119_add_4_9.INIT1 = 16'hfaaa;
    defparam feed_wr_spi_3119_add_4_9.INJECT1_0 = "NO";
    defparam feed_wr_spi_3119_add_4_9.INJECT1_1 = "NO";
    OB us_tx_pad_67 (.I(us_tx_c_67), .O(us_tx[67]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    FD1P3AX spi_compact_data_i0_i1 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_35), 
            .CK(spi1_sck_c), .Q(spi_compact_data[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_compact_data_i0_i1.GSR = "DISABLED";
    CCU2D feed_rd_3123_add_4_9 (.A0(n23623), .B0(frame_req_N_2710), .C0(feed_rd[6]), 
          .D0(n21020), .A1(n23621), .B1(frame_req_N_2710), .C1(feed_rd[7]), 
          .D1(n21020), .CIN(n24416), .COUT(n24417), .S0(n72), .S1(n71));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123_add_4_9.INIT0 = 16'h5a9a;
    defparam feed_rd_3123_add_4_9.INIT1 = 16'h5a9a;
    defparam feed_rd_3123_add_4_9.INJECT1_0 = "NO";
    defparam feed_rd_3123_add_4_9.INJECT1_1 = "NO";
    FD1S3AX time_divider_3121__i0 (.D(n35), .CK(pll_clk), .Q(time_divider[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121__i0.GSR = "DISABLED";
    FD1P3JX mic_warm_1310 (.D(mic_warm_N_1918), .SP(pll_clk_enable_14), 
            .PD(n17934), .CK(pll_clk), .Q(mic_warm)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_warm_1310.GSR = "DISABLED";
    CCU2D feed_wr_spi_3119_add_4_7 (.A0(feed_wr_spi[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(feed_wr_spi[6]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24263), .COUT(n24264), .S0(n50), .S1(n49));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119_add_4_7.INIT0 = 16'hfaaa;
    defparam feed_wr_spi_3119_add_4_7.INIT1 = 16'hfaaa;
    defparam feed_wr_spi_3119_add_4_7.INJECT1_0 = "NO";
    defparam feed_wr_spi_3119_add_4_7.INJECT1_1 = "NO";
    FD1S3AX spi_bit_count_3118__i0 (.D(n20), .CK(spi1_sck_c), .Q(spi_bit_count[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(576[34:54])
    defparam spi_bit_count_3118__i0.GSR = "ENABLED";
    OB us_tx_pad_77 (.I(us_tx_c_77), .O(us_tx[77]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    FD1P3IX ev_wrap_1301 (.D(ev_sum[8]), .SP(ev_fall_N_2693), .CD(n13809), 
            .CK(pll_clk), .Q(ev_wrap)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_wrap_1301.GSR = "DISABLED";
    DPR16X4C pcm_fifo6 (.DI0(GND_net), .DI1(GND_net), .DI2(pcm_acc_next[0]), 
            .DI3(pcm_acc_next[1]), .WAD0(pcm_wr_ptr[0]), .WAD1(pcm_wr_ptr[1]), 
            .WAD2(pcm_wr_ptr[2]), .WAD3(pcm_wr_ptr[3]), .WCK(pll_clk), 
            .WRE(n14325), .RAD0(pcm_spi_sample_15__N_1381[0]), .RAD1(pcm_spi_sample_15__N_1381[1]), 
            .RAD2(pcm_spi_sample_15__N_1381[2]), .RAD3(pcm_spi_sample_15__N_1381[3]), 
            .DO0(n14311), .DO1(n14312), .DO2(n14313), .DO3(n14314));
    defparam pcm_fifo6.initval = "0x0000000000000000";
    CCU2D pcm_decim_count_3127_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_decim_count[0]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .COUT(n24293), .S1(n45_adj_3302));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127_add_4_1.INIT0 = 16'hF000;
    defparam pcm_decim_count_3127_add_4_1.INIT1 = 16'h0555;
    defparam pcm_decim_count_3127_add_4_1.INJECT1_0 = "NO";
    defparam pcm_decim_count_3127_add_4_1.INJECT1_1 = "NO";
    OB us_tx_pad_78 (.I(us_tx_c_78), .O(us_tx[78]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_79 (.I(us_tx_c_79), .O(us_tx[79]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    LUT4 i13310_2_lut (.A(spi_extension_length[2]), .B(expected_next_8__N_1406[3]), 
         .Z(n12102)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;
    defparam i13310_2_lut.init = 16'h6666;
    OB us_tx_pad_80 (.I(us_tx_c_80), .O(us_tx[80]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    LUT4 ev_run_hold_s5_83__I_0_i23_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_22), .D(ev_run_hold_s5[22]), .Z(us_tx_next[22])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i23_3_lut_4_lut.init = 16'hbf40;
    FD1P3AX status_hold__i1 (.D(feed_fill[8]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i1.GSR = "DISABLED";
    FD1S3IX link_idle__i0 (.D(n11_adj_3343), .CK(pll_clk), .CD(cs_fall), 
            .Q(link_idle[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam link_idle__i0.GSR = "DISABLED";
    CCU2D add_2566_9 (.A0(\mic_acc_q[2] [6]), .B0(n71_adj_3239), .C0(n4628), 
          .D0(GND_net), .A1(\mic_acc_q[2] [7]), .B1(n71_adj_3239), .C1(n4628), 
          .D1(GND_net), .CIN(n24213), .S0(n5760), .S1(n5759));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2566_9.INIT0 = 16'hd212;
    defparam add_2566_9.INIT1 = 16'hd212;
    defparam add_2566_9.INJECT1_0 = "NO";
    defparam add_2566_9.INJECT1_1 = "NO";
    LUT4 i5751_2_lut_4_lut (.A(n10_adj_3228), .B(spi_command[0]), .C(n28368), 
         .D(spi_bit_count_2__N_1425), .Z(feed_we)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i5751_2_lut_4_lut.init = 16'h2000;
    LUT4 i3690_2_lut (.A(spi_extension_length[1]), .B(spi_extension_length[0]), 
         .Z(n4_adj_3334)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(494[50:75])
    defparam i3690_2_lut.init = 16'heeee;
    LUT4 i14457_2_lut (.A(mic_window_count[2]), .B(mic_window_count[5]), 
         .Z(n25582)) /* synthesis lut_function=(A (B)) */ ;
    defparam i14457_2_lut.init = 16'h8888;
    FD1P3IX mic_gate_index__i0 (.D(mic_done_N_2657[0]), .SP(pll_clk_enable_185), 
            .CD(n13795), .CK(pll_clk), .Q(mic_gate_index[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_index__i0.GSR = "DISABLED";
    LUT4 i9778_4_lut (.A(ev_rd_data[15]), .B(ev_in_clear), .C(ev_ch_hi_1), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[15])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9778_4_lut.init = 16'h1222;
    DPR16X4C pcm_fifo5 (.DI0(pcm_acc_next[2]), .DI1(pcm_acc_next[3]), .DI2(pcm_acc_next[4]), 
            .DI3(pcm_acc_next[5]), .WAD0(pcm_wr_ptr[0]), .WAD1(pcm_wr_ptr[1]), 
            .WAD2(pcm_wr_ptr[2]), .WAD3(pcm_wr_ptr[3]), .WCK(pll_clk), 
            .WRE(n14325), .RAD0(pcm_spi_sample_15__N_1381[0]), .RAD1(pcm_spi_sample_15__N_1381[1]), 
            .RAD2(pcm_spi_sample_15__N_1381[2]), .RAD3(pcm_spi_sample_15__N_1381[3]), 
            .DO0(n14315), .DO1(n14316), .DO2(n14317), .DO3(n14318));
    defparam pcm_fifo5.initval = "0x0000000000000000";
    LUT4 spi_channel_index_6__bdd_4_lut (.A(spi_channel_index[6]), .B(spi_channel_index[5]), 
         .C(spi_channel_index[0]), .D(n27513), .Z(n27514)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;
    defparam spi_channel_index_6__bdd_4_lut.init = 16'h2000;
    FD1P3IX mic_phase__i0 (.D(n25516), .SP(pll_clk_enable_188), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_phase[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_phase__i0.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i1 (.D(n5774), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[3] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i1.GSR = "DISABLED";
    FD1P3IX mod_fast_1296 (.D(mod_level_spi[1]), .SP(pll_clk_enable_18), 
            .CD(n10838), .CK(pll_clk), .Q(mod_fast)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mod_fast_1296.GSR = "DISABLED";
    LUT4 i9777_4_lut (.A(ev_rd_data[16]), .B(ev_in_clear), .C(ev_ch_hi_2), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[16])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9777_4_lut.init = 16'h1222;
    FD1S3AX global_phase_s2_3120__i7 (.D(n38_adj_3233), .CK(pll_clk), .Q(global_phase_s2[7])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120__i7.GSR = "DISABLED";
    LUT4 i1_2_lut_adj_145 (.A(n12094), .B(n12_adj_3329), .Z(n16454)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;
    defparam i1_2_lut_adj_145.init = 16'h6666;
    LUT4 i9712_4_lut (.A(ev_rd_data[81]), .B(ev_in_clear), .C(ev_ch_hi_10), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[81])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9712_4_lut.init = 16'h1222;
    LUT4 i9711_4_lut (.A(ev_rd_data[82]), .B(ev_in_clear), .C(ev_ch_hi_10), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[82])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9711_4_lut.init = 16'h1222;
    LUT4 ev_run_hold_s5_83__I_0_i16_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_15), .D(ev_run_hold_s5[15]), .Z(us_tx_next[15])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i16_3_lut_4_lut.init = 16'hbf40;
    LUT4 i6718_2_lut (.A(mod_settle[0]), .B(n17225), .Z(n17660)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(694[18] 704[12])
    defparam i6718_2_lut.init = 16'h4444;
    LUT4 i9710_4_lut (.A(ev_rd_data[83]), .B(ev_in_clear), .C(ev_ch_hi_10), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[83])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9710_4_lut.init = 16'h1222;
    FD1S3IX frame_settle__i0 (.D(n17662), .CK(pll_clk), .CD(n15067), .Q(frame_settle[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam frame_settle__i0.GSR = "DISABLED";
    CCU2D feed_rd_3123_add_4_7 (.A0(n23627), .B0(frame_req_N_2710), .C0(feed_rd[4]), 
          .D0(n21020), .A1(n23625), .B1(frame_req_N_2710), .C1(feed_rd[5]), 
          .D1(n21020), .CIN(n24415), .COUT(n24416), .S0(n74), .S1(n73));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123_add_4_7.INIT0 = 16'h5a9a;
    defparam feed_rd_3123_add_4_7.INIT1 = 16'h5a9a;
    defparam feed_rd_3123_add_4_7.INJECT1_0 = "NO";
    defparam feed_rd_3123_add_4_7.INJECT1_1 = "NO";
    CCU2D feed_wr_spi_3119_add_4_5 (.A0(feed_wr_spi[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(feed_wr_spi[4]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24262), .COUT(n24263), .S0(n52), .S1(n51));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119_add_4_5.INIT0 = 16'hfaaa;
    defparam feed_wr_spi_3119_add_4_5.INIT1 = 16'hfaaa;
    defparam feed_wr_spi_3119_add_4_5.INJECT1_0 = "NO";
    defparam feed_wr_spi_3119_add_4_5.INJECT1_1 = "NO";
    FD1S3AX global_phase_s2_3120__i6 (.D(n39), .CK(pll_clk), .Q(global_phase_s2[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120__i6.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i0 (.D(ev_rd_data[0]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i0.GSR = "DISABLED";
    FD1S3AX global_phase_s2_3120__i5 (.D(n40), .CK(pll_clk), .Q(global_phase_s2[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120__i5.GSR = "DISABLED";
    LUT4 spi_channel_index_6__bdd_4_lut_15966 (.A(spi_channel_index[4]), .B(spi_channel_index[3]), 
         .C(spi_channel_index[1]), .D(spi_channel_index[2]), .Z(n27513)) /* synthesis lut_function=(!((B+((D)+!C))+!A)) */ ;
    defparam spi_channel_index_6__bdd_4_lut_15966.init = 16'h0020;
    LUT4 i1_2_lut_3_lut (.A(mic_phase[2]), .B(mic_phase[3]), .C(mic_phase[1]), 
         .Z(n22321)) /* synthesis lut_function=(((C)+!B)+!A) */ ;
    defparam i1_2_lut_3_lut.init = 16'hf7f7;
    FD1S3AX global_phase_s2_3120__i4 (.D(n41), .CK(pll_clk), .Q(global_phase_s2[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120__i4.GSR = "DISABLED";
    LUT4 i1_2_lut_4_lut (.A(mic_phase[1]), .B(mic_phase[3]), .C(mic_phase[0]), 
         .D(mic_phase[2]), .Z(n10868)) /* synthesis lut_function=(A+(B+(C+!(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_4_lut.init = 16'hfeff;
    LUT4 i9496_4_lut (.A(ev_rd_data[0]), .B(ev_in_clear), .C(ev_ch_hi_0), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[0])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9496_4_lut.init = 16'h1222;
    FD1S3AX global_phase_s2_3120__i3 (.D(n42), .CK(pll_clk), .Q(global_phase_s2[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120__i3.GSR = "DISABLED";
    CCU2D feed_rd_3123_add_4_5 (.A0(n23631), .B0(frame_req_N_2710), .C0(feed_rd[2]), 
          .D0(n21020), .A1(n23629), .B1(frame_req_N_2710), .C1(feed_rd[3]), 
          .D1(n21020), .CIN(n24414), .COUT(n24415), .S0(n76), .S1(n75));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123_add_4_5.INIT0 = 16'h5a9a;
    defparam feed_rd_3123_add_4_5.INIT1 = 16'h5a9a;
    defparam feed_rd_3123_add_4_5.INJECT1_0 = "NO";
    defparam feed_rd_3123_add_4_5.INJECT1_1 = "NO";
    FD1S3AX global_phase_s2_3120__i2 (.D(n43), .CK(pll_clk), .Q(global_phase_s2[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120__i2.GSR = "DISABLED";
    CCU2D add_2566_7 (.A0(\mic_acc_q[2] [4]), .B0(n71_adj_3239), .C0(n4628), 
          .D0(GND_net), .A1(\mic_acc_q[2] [5]), .B1(n71_adj_3239), .C1(n4628), 
          .D1(GND_net), .CIN(n24212), .COUT(n24213), .S0(n5762), .S1(n5761));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2566_7.INIT0 = 16'hd212;
    defparam add_2566_7.INIT1 = 16'hd212;
    defparam add_2566_7.INJECT1_0 = "NO";
    defparam add_2566_7.INJECT1_1 = "NO";
    FD1S3AX fpga_time_3122__i0 (.D(n165), .CK(pll_clk), .Q(fpga_time[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i0.GSR = "DISABLED";
    LUT4 ev_run_hold_s5_83__I_0_i22_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_21), .D(ev_run_hold_s5[21]), .Z(us_tx_next[21])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i22_3_lut_4_lut.init = 16'hbf40;
    FD1S3AX global_phase_s2_3120__i1 (.D(n44), .CK(pll_clk), .Q(global_phase_s2[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120__i1.GSR = "DISABLED";
    FD1S3AX phase_step_s1_1252 (.D(phase_frac_sum[24]), .CK(pll_clk), .Q(phase_step_s1)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_step_s1_1252.GSR = "DISABLED";
    LUT4 mic_acc_state_0__bdd_3_lut_16351 (.A(mic_acc_state[0]), .B(mic_acc_state[2]), 
         .C(mic_acc_state[1]), .Z(n13597)) /* synthesis lut_function=(A (B)+!A (B (C)+!B !(C))) */ ;
    defparam mic_acc_state_0__bdd_3_lut_16351.init = 16'hc9c9;
    LUT4 i14549_3_lut (.A(mic_ram_rd_data[14]), .B(mic_ram_rd_data[12]), 
         .C(status_bit_index[1]), .Z(n25676)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14549_3_lut.init = 16'hcaca;
    FD1S3AX phase_step_s2_1253 (.D(phase_step_s1), .CK(pll_clk), .Q(phase_step_s2)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_step_s2_1253.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i0 (.D(accepted_sequence_15__N_1001[0]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i0.GSR = "DISABLED";
    FD1S3AX phase_step_s3_1256 (.D(phase_step_s2), .CK(pll_clk), .Q(phase_step_s3)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_step_s3_1256.GSR = "DISABLED";
    FD1S3AX wrap_s3_1257 (.D(wrap_s2), .CK(pll_clk), .Q(wrap_s3)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam wrap_s3_1257.GSR = "DISABLED";
    FD1S3AX swap_now_s3_1258 (.D(active_bank_N_900), .CK(pll_clk), .Q(swap_now_s3)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam swap_now_s3_1258.GSR = "DISABLED";
    FD1S3AX active_bank_1259 (.D(active_bank_N_899), .CK(pll_clk), .Q(active_bank)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam active_bank_1259.GSR = "DISABLED";
    FD1P3AX run_addr_s3_i0 (.D(global_phase_s2[0]), .SP(pll_clk_enable_260), 
            .CK(pll_clk), .Q(run_addr_s3[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam run_addr_s3_i0.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i0 (.D(feed_wr_spi[0]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i0.GSR = "DISABLED";
    FD1S3AX phase_step_s4_1264 (.D(phase_step_s3), .CK(pll_clk), .Q(phase_step_s4)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_step_s4_1264.GSR = "DISABLED";
    FD1S3AX wrap_s4_1265 (.D(wrap_s3), .CK(pll_clk), .Q(wrap_s4)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam wrap_s4_1265.GSR = "DISABLED";
    FD1S3AX wrap_s5_1266 (.D(wrap_s4), .CK(pll_clk), .Q(wrap_s5)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam wrap_s5_1266.GSR = "DISABLED";
    FD1S3AX link_tick_d_1270 (.D(fpga_time[10]), .CK(pll_clk), .Q(link_tick_d)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam link_tick_d_1270.GSR = "DISABLED";
    FD1S3IX ws2812_frames_left_i0 (.D(n3369), .CK(pll_clk), .CD(ws2812_enable_N_2588), 
            .Q(ws2812_frames_left[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_frames_left_i0.GSR = "DISABLED";
    FD1S3AX frame_toggle_meta_1273 (.D(frame_toggle_spi), .CK(pll_clk), 
            .Q(frame_toggle_meta)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam frame_toggle_meta_1273.GSR = "DISABLED";
    FD1S3AX frame_toggle_sync_1274 (.D(frame_toggle_meta), .CK(pll_clk), 
            .Q(frame_toggle_sync)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam frame_toggle_sync_1274.GSR = "DISABLED";
    FD1S3AX stop_toggle_meta_1275 (.D(stop_toggle_spi), .CK(pll_clk), .Q(stop_toggle_meta)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam stop_toggle_meta_1275.GSR = "DISABLED";
    FD1S3AX stop_toggle_sync_1276 (.D(stop_toggle_meta), .CK(pll_clk), .Q(stop_toggle_sync)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam stop_toggle_sync_1276.GSR = "DISABLED";
    FD1S3AX ws2812_toggle_meta_1277 (.D(ws2812_toggle_spi), .CK(pll_clk), 
            .Q(ws2812_toggle_meta)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_toggle_meta_1277.GSR = "DISABLED";
    FD1S3AX ws2812_toggle_sync_1278 (.D(ws2812_toggle_meta), .CK(pll_clk), 
            .Q(ws2812_toggle_sync)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_toggle_sync_1278.GSR = "DISABLED";
    FD1S3AX invalid_frame_meta_1279 (.D(invalid_frame_spi), .CK(pll_clk), 
            .Q(invalid_frame_meta)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam invalid_frame_meta_1279.GSR = "DISABLED";
    FD1S3AX invalid_frame_sync_1280 (.D(invalid_frame_meta), .CK(pll_clk), 
            .Q(invalid_frame_sync)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam invalid_frame_sync_1280.GSR = "DISABLED";
    FD1S3AX mod_toggle_meta_1281 (.D(mod_toggle_spi), .CK(pll_clk), .Q(mod_toggle_meta)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mod_toggle_meta_1281.GSR = "DISABLED";
    FD1S3AX mod_toggle_sync_1282 (.D(mod_toggle_meta), .CK(pll_clk), .Q(mod_toggle_sync)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mod_toggle_sync_1282.GSR = "DISABLED";
    FD1P3AX rmw_slot_i0_i0 (.D(n15304), .SP(pll_clk_enable_267), .CK(pll_clk), 
            .Q(rmw_slot[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rmw_slot_i0_i0.GSR = "DISABLED";
    FD1P3AX ws2812_enable_1284 (.D(ws2812_enable_N_2588), .SP(pll_clk_enable_22), 
            .CK(pll_clk), .Q(ws2812_enable)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_enable_1284.GSR = "DISABLED";
    FD1P3IX rgb_hold__i0 (.D(rgb_values[0]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i0.GSR = "DISABLED";
    LUT4 i9776_4_lut (.A(ev_rd_data[17]), .B(ev_in_clear), .C(ev_ch_hi_2), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[17])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9776_4_lut.init = 16'h1222;
    FD1P3AX pending_sequence_i0_i0 (.D(accepted_sequence_spi[0]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i0.GSR = "DISABLED";
    LUT4 i3433_2_lut_3_lut (.A(link_idle[0]), .B(link_idle[1]), .C(link_idle[2]), 
         .Z(n3218)) /* synthesis lut_function=(!(A (B (C)+!B !(C))+!A !(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(384[25:35])
    defparam i3433_2_lut_3_lut.init = 16'h7878;
    FD1P3AX ev_fall_1302 (.D(ev_fall_N_2693), .SP(pll_clk_enable_25), .CK(pll_clk), 
            .Q(ev_fall)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_fall_1302.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i0 (.D(mic_data_0_c), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i0.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i0 (.D(mic_data_1_c), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i0.GSR = "DISABLED";
    LUT4 i14408_4_lut (.A(n21157), .B(n21005), .C(n19_adj_3236), .D(n20_adj_3235), 
         .Z(n25532)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i14408_4_lut.init = 16'hfffe;
    FD1P3AX mic_shift_0_r__i1 (.D(mic_data_0_c), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i1.GSR = "DISABLED";
    LUT4 n27233_bdd_4_lut (.A(n27233), .B(\mic_win_q[2] [5]), .C(\mic_win_i[2] [5]), 
         .D(mic_acc_word[0]), .Z(n27236)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27233_bdd_4_lut.init = 16'haad8;
    FD1P3AX mic_shift_1_r__i1 (.D(mic_data_1_c), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i1.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i0 (.D(mic_data_1_c), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i0.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i1 (.D(\mic_acc_i[3] [0]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[3] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i1.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i1 (.D(\mic_acc_q[3] [0]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[3] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i1.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i0 (.D(n17886), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i0.GSR = "DISABLED";
    FD1S3IX mic_cfg_settle_i0 (.D(mic_cfg_settle_3__N_2142[0]), .CK(pll_clk), 
            .CD(mic_cfg_settle_3__N_2146), .Q(mic_cfg_settle[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_settle_i0.GSR = "DISABLED";
    FD1S3AX mic_cfg_toggle_meta_1332 (.D(mic_cfg_toggle_spi), .CK(pll_clk), 
            .Q(mic_cfg_toggle_meta)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_toggle_meta_1332.GSR = "DISABLED";
    FD1S3AX mic_cfg_toggle_sync_1333 (.D(mic_cfg_toggle_meta), .CK(pll_clk), 
            .Q(mic_cfg_toggle_sync)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_toggle_sync_1333.GSR = "DISABLED";
    FD1P3AX mic_cfg_width_i0 (.D(mic_cfg_width_w[0]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_width[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_width_i0.GSR = "DISABLED";
    LUT4 i14551_3_lut_4_lut (.A(n10_adj_3287), .B(mic_cfg_count[5]), .C(mic_cfg_count[6]), 
         .D(mic_done_N_2657[6]), .Z(n25678)) /* synthesis lut_function=(A (B (C+!(D))+!B !((D)+!C))+!A (C+!(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i14551_3_lut_4_lut.init = 16'hd0fd;
    FD1P3AX mic_ram_wr_addr_i0_i0 (.D(mic_acc_word[0]), .SP(mic_ram_we_N_2683), 
            .CK(pll_clk), .Q(mic_ram_wr_addr[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_addr_i0_i0.GSR = "DISABLED";
    FD1P3AX mic_done_1341 (.D(mic_done_N_2650), .SP(pll_clk_enable_526), 
            .CK(pll_clk), .Q(mic_done)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_done_1341.GSR = "DISABLED";
    LUT4 i9775_4_lut (.A(ev_rd_data[18]), .B(ev_in_clear), .C(ev_ch_hi_2), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[18])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9775_4_lut.init = 16'h1222;
    LUT4 i9483_2_lut (.A(spi_command[0]), .B(spi_command[1]), .Z(n20403)) /* synthesis lut_function=(A (B)) */ ;
    defparam i9483_2_lut.init = 16'h8888;
    FD1S3AX mic_acc_state_i0 (.D(mic_acc_state_2__N_750[0]), .CK(pll_clk), 
            .Q(mic_acc_state[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_state_i0.GSR = "DISABLED";
    FD1S3AX mic_ram_we_1351 (.D(mic_ram_we_N_2683), .CK(pll_clk), .Q(mic_ram_we)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_we_1351.GSR = "DISABLED";
    CCU2D feed_rd_3123_add_4_3 (.A0(n23635), .B0(frame_req_N_2710), .C0(feed_rd[0]), 
          .D0(n21020), .A1(n23633), .B1(frame_req_N_2710), .C1(feed_rd[1]), 
          .D1(n21020), .CIN(n24413), .COUT(n24414), .S0(n78_adj_3353), 
          .S1(n77_adj_3330));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123_add_4_3.INIT0 = 16'h5a9a;
    defparam feed_rd_3123_add_4_3.INIT1 = 16'h5a9a;
    defparam feed_rd_3123_add_4_3.INJECT1_0 = "NO";
    defparam feed_rd_3123_add_4_3.INJECT1_1 = "NO";
    FD1P3AX build_level_i0_i0 (.D(pending_mod_level[0]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(build_level[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_i0_i0.GSR = "DISABLED";
    FD1S3AX us_tx_i1 (.D(us_tx_next[0]), .CK(pll_clk), .Q(us_tx_c_0)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i1.GSR = "DISABLED";
    FD1S3AX pll_lock_sync_i0 (.D(pll_lock), .CK(pll_clk), .Q(pll_lock_sync[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(119[12:77])
    defparam pll_lock_sync_i0.GSR = "DISABLED";
    CCU2D feed_rd_3123_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(frame_req_N_2710), .B1(n21020), .C1(GND_net), 
          .D1(GND_net), .COUT(n24413));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123_add_4_1.INIT0 = 16'hF000;
    defparam feed_rd_3123_add_4_1.INIT1 = 16'hffff;
    defparam feed_rd_3123_add_4_1.INJECT1_0 = "NO";
    defparam feed_rd_3123_add_4_1.INJECT1_1 = "NO";
    FD1P3AY spi_expected_last_i0 (.D(n2), .SP(spi1_sck_c_enable_47), .CK(spi1_sck_c), 
            .Q(spi_expected_last[0])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_expected_last_i0.GSR = "ENABLED";
    EHXPLLJ fpga_pll_i (.CLKI(fpga_clk_8m_c), .CLKFB(pll_feedback), .PHASESEL0(GND_net), 
            .PHASESEL1(GND_net), .PHASEDIR(GND_net), .PHASESTEP(GND_net), 
            .LOADREG(GND_net), .STDBY(GND_net), .PLLWAKESYNC(GND_net), 
            .RST(GND_net), .RESETC(GND_net), .RESETD(GND_net), .RESETM(GND_net), 
            .ENCLKOP(VCC_net), .ENCLKOS(GND_net), .ENCLKOS2(GND_net), 
            .ENCLKOS3(GND_net), .PLLCLK(GND_net), .PLLRST(GND_net), .PLLSTB(GND_net), 
            .PLLWE(GND_net), .PLLDATI0(GND_net), .PLLDATI1(GND_net), .PLLDATI2(GND_net), 
            .PLLDATI3(GND_net), .PLLDATI4(GND_net), .PLLDATI5(GND_net), 
            .PLLDATI6(GND_net), .PLLDATI7(GND_net), .PLLADDR0(GND_net), 
            .PLLADDR1(GND_net), .PLLADDR2(GND_net), .PLLADDR3(GND_net), 
            .PLLADDR4(GND_net), .CLKOP(pll_clk), .LOCK(pll_lock), .CLKINTFB(pll_feedback)) /* synthesis FREQUENCY_PIN_CLKOP="64.000000", FREQUENCY_PIN_CLKI="8.000000", ICP_CURRENT="9", LPF_RESISTOR="72", syn_instantiated=1 */ ;
    defparam fpga_pll_i.CLKI_DIV = 1;
    defparam fpga_pll_i.CLKFB_DIV = 8;
    defparam fpga_pll_i.CLKOP_DIV = 8;
    defparam fpga_pll_i.CLKOS_DIV = 8;
    defparam fpga_pll_i.CLKOS2_DIV = 8;
    defparam fpga_pll_i.CLKOS3_DIV = 8;
    defparam fpga_pll_i.CLKOP_ENABLE = "ENABLED";
    defparam fpga_pll_i.CLKOS_ENABLE = "ENABLED";
    defparam fpga_pll_i.CLKOS2_ENABLE = "ENABLED";
    defparam fpga_pll_i.CLKOS3_ENABLE = "ENABLED";
    defparam fpga_pll_i.VCO_BYPASS_A0 = "DISABLED";
    defparam fpga_pll_i.VCO_BYPASS_B0 = "DISABLED";
    defparam fpga_pll_i.VCO_BYPASS_C0 = "DISABLED";
    defparam fpga_pll_i.VCO_BYPASS_D0 = "DISABLED";
    defparam fpga_pll_i.CLKOP_CPHASE = 7;
    defparam fpga_pll_i.CLKOS_CPHASE = 0;
    defparam fpga_pll_i.CLKOS2_CPHASE = 0;
    defparam fpga_pll_i.CLKOS3_CPHASE = 0;
    defparam fpga_pll_i.CLKOP_FPHASE = 0;
    defparam fpga_pll_i.CLKOS_FPHASE = 0;
    defparam fpga_pll_i.CLKOS2_FPHASE = 0;
    defparam fpga_pll_i.CLKOS3_FPHASE = 0;
    defparam fpga_pll_i.FEEDBK_PATH = "INT_DIVA";
    defparam fpga_pll_i.FRACN_ENABLE = "DISABLED";
    defparam fpga_pll_i.FRACN_DIV = 0;
    defparam fpga_pll_i.CLKOP_TRIM_POL = "RISING";
    defparam fpga_pll_i.CLKOP_TRIM_DELAY = 0;
    defparam fpga_pll_i.CLKOS_TRIM_POL = "RISING";
    defparam fpga_pll_i.CLKOS_TRIM_DELAY = 0;
    defparam fpga_pll_i.PLL_USE_WB = "DISABLED";
    defparam fpga_pll_i.PREDIVIDER_MUXA1 = 0;
    defparam fpga_pll_i.PREDIVIDER_MUXB1 = 0;
    defparam fpga_pll_i.PREDIVIDER_MUXC1 = 0;
    defparam fpga_pll_i.PREDIVIDER_MUXD1 = 0;
    defparam fpga_pll_i.OUTDIVIDER_MUXA2 = "DIVA";
    defparam fpga_pll_i.OUTDIVIDER_MUXB2 = "DIVB";
    defparam fpga_pll_i.OUTDIVIDER_MUXC2 = "DIVC";
    defparam fpga_pll_i.OUTDIVIDER_MUXD2 = "DIVD";
    defparam fpga_pll_i.PLL_LOCK_MODE = 0;
    defparam fpga_pll_i.STDBY_ENABLE = "DISABLED";
    defparam fpga_pll_i.DPHASE_SOURCE = "DISABLED";
    defparam fpga_pll_i.PLLRST_ENA = "DISABLED";
    defparam fpga_pll_i.MRST_ENA = "DISABLED";
    defparam fpga_pll_i.DCRST_ENA = "DISABLED";
    defparam fpga_pll_i.DDRST_ENA = "DISABLED";
    defparam fpga_pll_i.INTFB_WAKE = "DISABLED";
    FD1P3AY spi_expected_last_i1 (.D(n16462), .SP(spi1_sck_c_enable_47), 
            .CK(spi1_sck_c), .Q(spi_expected_last[1])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_expected_last_i1.GSR = "ENABLED";
    FD1P3AX spi_expected_last_i2 (.D(n23664), .SP(spi1_sck_c_enable_47), 
            .CK(spi1_sck_c), .Q(spi_expected_last[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_expected_last_i2.GSR = "ENABLED";
    FD1P3AX spi_expected_last_i3 (.D(n23663), .SP(spi1_sck_c_enable_47), 
            .CK(spi1_sck_c), .Q(spi_expected_last[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_expected_last_i3.GSR = "ENABLED";
    FD1P3AX spi_expected_last_i4 (.D(n23662), .SP(spi1_sck_c_enable_47), 
            .CK(spi1_sck_c), .Q(spi_expected_last[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_expected_last_i4.GSR = "ENABLED";
    FD1P3AY spi_expected_last_i5 (.D(n23661), .SP(spi1_sck_c_enable_47), 
            .CK(spi1_sck_c), .Q(spi_expected_last[5])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_expected_last_i5.GSR = "ENABLED";
    FD1P3AX spi_expected_last_i6 (.D(n23660), .SP(spi1_sck_c_enable_47), 
            .CK(spi1_sck_c), .Q(spi_expected_last[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_expected_last_i6.GSR = "ENABLED";
    FD1P3AX spi_expected_last_i7 (.D(n23659), .SP(spi1_sck_c_enable_47), 
            .CK(spi1_sck_c), .Q(spi_expected_last[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_expected_last_i7.GSR = "ENABLED";
    FD1P3AX spi_expected_last_i8 (.D(n23658), .SP(spi1_sck_c_enable_47), 
            .CK(spi1_sck_c), .Q(spi_expected_last[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_expected_last_i8.GSR = "ENABLED";
    FD1P3AY pcm_acc_i2 (.D(n5440), .SP(pll_clk_enable_521), .CK(pll_clk), 
            .Q(pcm_acc[2])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i2.GSR = "DISABLED";
    FD1P3AY pcm_acc_i3 (.D(n5439), .SP(pll_clk_enable_521), .CK(pll_clk), 
            .Q(pcm_acc[3])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i3.GSR = "DISABLED";
    FD1P3AY pcm_acc_i9 (.D(n5433), .SP(pll_clk_enable_521), .CK(pll_clk), 
            .Q(pcm_acc[9])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i9.GSR = "DISABLED";
    FD1P3IX mic_lo_n_i2 (.D(n10892), .SP(pll_clk_enable_42), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_lo_n[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_lo_n_i2.GSR = "DISABLED";
    FD1P3IX mic_lo_n_i3 (.D(n10893), .SP(pll_clk_enable_42), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_lo_n[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_lo_n_i3.GSR = "DISABLED";
    FD1P3IX mic_lo_n_i4 (.D(n10894), .SP(pll_clk_enable_42), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_lo_n[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_lo_n_i4.GSR = "DISABLED";
    LUT4 n28144_bdd_3_lut (.A(n28144), .B(n28141), .C(status_bit_index[1]), 
         .Z(n28145)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam n28144_bdd_3_lut.init = 16'hcaca;
    FD1P3AY mic_cfg_count_i6 (.D(mic_cfg_hold_spi[6]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_count[6])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_count_i6.GSR = "DISABLED";
    LUT4 i9792_4_lut (.A(ev_rd_data[1]), .B(ev_in_clear), .C(ev_ch_hi_0), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[1])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9792_4_lut.init = 16'h1222;
    FD1P3AX mic_cfg_width_i1 (.D(mic_cfg_width_w[1]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_width[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_width_i1.GSR = "DISABLED";
    FD1P3AX mic_cfg_width_i2 (.D(mic_cfg_width_w[2]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_width[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_width_i2.GSR = "DISABLED";
    FD1P3AY mic_cfg_width_i3 (.D(mic_cfg_width_w[3]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_width[3])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_width_i3.GSR = "DISABLED";
    FD1P3AX mic_cfg_width_i4 (.D(mic_cfg_width_w[4]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_width[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_width_i4.GSR = "DISABLED";
    FD1P3AX mic_cfg_width_i5 (.D(mic_cfg_width_w[5]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_width[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_width_i5.GSR = "DISABLED";
    FD1P3AX mic_cfg_width_i6 (.D(mic_cfg_hold_spi[46]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_width[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_width_i6.GSR = "DISABLED";
    FD1S3AX mem_3364 (.D(n78_adj_3353), .CK(pll_clk), .Q(n14250));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3364.GSR = "DISABLED";
    FD1P3IX mic_cfg_count_i1 (.D(mic_cfg_hold_spi[1]), .SP(pll_clk_enable_589), 
            .CD(n17956), .CK(pll_clk), .Q(mic_cfg_count[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_count_i1.GSR = "DISABLED";
    FD1S3AX mem_3366 (.D(n77_adj_3330), .CK(pll_clk), .Q(n14252));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3366.GSR = "DISABLED";
    \umh_dual_clock_ram(ADDR_BITS=10)  level_fifo (.n14251(n14251), .spi1_sck_c(spi1_sck_c), 
            .feed_wr_spi({feed_wr_spi}), .n14263(n14263), .n14253(n14253), 
            .feed_q({feed_q}), .pll_clk(pll_clk), .rd_data_7__N_2913({rd_data_7__N_2913}), 
            .n14249(n14249), .n68({n69, n70, n71, n72, n73, n74, 
            n75, n76, n77_adj_3330, n78_adj_3353}), .spi1_mosi_c_0(spi1_mosi_c_0), 
            .\spi_rx_shift[0] (spi_rx_shift[0]), .\spi_rx_shift[1] (spi_rx_shift[1]), 
            .\spi_rx_shift[2] (spi_rx_shift[2]), .\spi_rx_shift[3] (spi_rx_shift[3]), 
            .\spi_rx_shift[4] (spi_rx_shift[4]), .\spi_rx_shift[5] (spi_rx_shift[5]), 
            .\spi_rx_shift[6] (spi_rx_shift[6]), .n14272(n14272), .n14274(n14274), 
            .n14276(n14276), .n14278(n14278), .n14280(n14280), .n14282(n14282), 
            .n14284(n14284), .n14286(n14286), .feed_we(feed_we), .VCC_net(VCC_net), 
            .GND_net(GND_net), .n14267(n14267), .n14265(n14265), .n14255(n14255), 
            .n14257(n14257), .n14259(n14259), .n14261(n14261)) /* synthesis syn_module_defined=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(375[42] 378[6])
    DPR16X4C pcm_fifo1 (.DI0(pcm_acc_next[6]), .DI1(pcm_acc_next[7]), .DI2(pcm_acc_next[8]), 
            .DI3(pcm_acc_next[9]), .WAD0(pcm_wr_ptr[0]), .WAD1(pcm_wr_ptr[1]), 
            .WAD2(pcm_wr_ptr[2]), .WAD3(pcm_wr_ptr[3]), .WCK(pll_clk), 
            .WRE(n14324), .RAD0(pcm_spi_sample_15__N_1381[0]), .RAD1(pcm_spi_sample_15__N_1381[1]), 
            .RAD2(pcm_spi_sample_15__N_1381[2]), .RAD3(pcm_spi_sample_15__N_1381[3]), 
            .DO0(n14303), .DO1(n14304), .DO2(n14305), .DO3(n14306));
    defparam pcm_fifo1.initval = "0x0000000000000000";
    CCU2D feed_wr_9__I_0_1385_add_2_11 (.A0(feed_wr[9]), .B0(feed_rd[9]), 
          .C0(GND_net), .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24409), .S0(feed_fill[9]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(361[29:46])
    defparam feed_wr_9__I_0_1385_add_2_11.INIT0 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_11.INIT1 = 16'h0000;
    defparam feed_wr_9__I_0_1385_add_2_11.INJECT1_0 = "NO";
    defparam feed_wr_9__I_0_1385_add_2_11.INJECT1_1 = "NO";
    LUT4 i14967_4_lut_else_4_lut (.A(mic_acc_state[2]), .B(n21149), .C(mic_acc_state[1]), 
         .D(mic_acc_state[0]), .Z(n27863)) /* synthesis lut_function=(A+!(B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i14967_4_lut_else_4_lut.init = 16'hbfff;
    LUT4 i11035_1_lut (.A(ws2812_enable), .Z(enable_N_2977)) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i11035_1_lut.init = 16'h5555;
    CCU2D feed_wr_spi_3119_add_4_3 (.A0(feed_wr_spi[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(feed_wr_spi[2]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24261), .COUT(n24262), .S0(n54), .S1(n53));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119_add_4_3.INIT0 = 16'hfaaa;
    defparam feed_wr_spi_3119_add_4_3.INIT1 = 16'hfaaa;
    defparam feed_wr_spi_3119_add_4_3.INJECT1_0 = "NO";
    defparam feed_wr_spi_3119_add_4_3.INJECT1_1 = "NO";
    CCU2D feed_wr_spi_3119_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(n17119), .B1(spi_bit_count_2__N_1425), .C1(feed_wr_spi[0]), 
          .D1(GND_net), .COUT(n24261), .S1(n55));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119_add_4_1.INIT0 = 16'hF000;
    defparam feed_wr_spi_3119_add_4_1.INIT1 = 16'h7878;
    defparam feed_wr_spi_3119_add_4_1.INJECT1_0 = "NO";
    defparam feed_wr_spi_3119_add_4_1.INJECT1_1 = "NO";
    LUT4 i1_2_lut_4_lut_adj_146 (.A(mic_phase[1]), .B(mic_phase[3]), .C(mic_phase[0]), 
         .D(mic_phase[2]), .Z(n17232)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_4_lut_adj_146.init = 16'hfffe;
    LUT4 i9791_4_lut (.A(ev_rd_data[2]), .B(ev_in_clear), .C(ev_ch_hi_0), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[2])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9791_4_lut.init = 16'h1222;
    CCU2D pcm_wr_sync2_spi_5__I_0_add_2_7 (.A0(pcm_wr_sync2_spi[5]), .B0(pcm_rd_ptr_spi[5]), 
          .C0(GND_net), .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24260), .S0(pcm_count_spi[5]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(216[33:66])
    defparam pcm_wr_sync2_spi_5__I_0_add_2_7.INIT0 = 16'h5999;
    defparam pcm_wr_sync2_spi_5__I_0_add_2_7.INIT1 = 16'h0000;
    defparam pcm_wr_sync2_spi_5__I_0_add_2_7.INJECT1_0 = "NO";
    defparam pcm_wr_sync2_spi_5__I_0_add_2_7.INJECT1_1 = "NO";
    OB us_tx_pad_81 (.I(us_tx_c_81), .O(us_tx[81]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    LUT4 i4368_4_lut (.A(ev_sum[0]), .B(staging_q[0]), .C(staging_rd_page_N_2728), 
         .D(ev_in_clear), .Z(n15303)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i4368_4_lut.init = 16'hcac0;
    CCU2D feed_wr_9__I_0_1385_add_2_9 (.A0(feed_wr[7]), .B0(feed_rd[7]), 
          .C0(GND_net), .D0(GND_net), .A1(feed_wr[8]), .B1(feed_rd[8]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24408), .COUT(n24409), .S0(feed_fill[7]), 
          .S1(feed_fill[8]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(361[29:46])
    defparam feed_wr_9__I_0_1385_add_2_9.INIT0 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_9.INIT1 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_9.INJECT1_0 = "NO";
    defparam feed_wr_9__I_0_1385_add_2_9.INJECT1_1 = "NO";
    CCU2D pcm_wr_sync2_spi_5__I_0_add_2_5 (.A0(pcm_wr_sync2_spi[3]), .B0(pcm_rd_ptr_spi[3]), 
          .C0(GND_net), .D0(GND_net), .A1(pcm_wr_sync2_spi[4]), .B1(pcm_rd_ptr_spi[4]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24259), .COUT(n24260), .S0(pcm_count_spi[3]), 
          .S1(pcm_count_spi[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(216[33:66])
    defparam pcm_wr_sync2_spi_5__I_0_add_2_5.INIT0 = 16'h5999;
    defparam pcm_wr_sync2_spi_5__I_0_add_2_5.INIT1 = 16'h5999;
    defparam pcm_wr_sync2_spi_5__I_0_add_2_5.INJECT1_0 = "NO";
    defparam pcm_wr_sync2_spi_5__I_0_add_2_5.INJECT1_1 = "NO";
    OB us_tx_pad_82 (.I(us_tx_c_82), .O(us_tx[82]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    LUT4 i2_3_lut_adj_147 (.A(pcm_decim_count[5]), .B(pcm_decim_count[3]), 
         .C(pcm_decim_count[4]), .Z(n27)) /* synthesis lut_function=(A (B (C))) */ ;
    defparam i2_3_lut_adj_147.init = 16'h8080;
    CCU2D feed_wr_9__I_0_1385_add_2_7 (.A0(feed_wr[5]), .B0(feed_rd[5]), 
          .C0(GND_net), .D0(GND_net), .A1(feed_wr[6]), .B1(feed_rd[6]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24407), .COUT(n24408), .S0(feed_fill[5]), 
          .S1(feed_fill[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(361[29:46])
    defparam feed_wr_9__I_0_1385_add_2_7.INIT0 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_7.INIT1 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_7.INJECT1_0 = "NO";
    defparam feed_wr_9__I_0_1385_add_2_7.INJECT1_1 = "NO";
    CCU2D feed_wr_9__I_0_1385_add_2_5 (.A0(feed_wr[3]), .B0(feed_rd[3]), 
          .C0(GND_net), .D0(GND_net), .A1(feed_wr[4]), .B1(feed_rd[4]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24406), .COUT(n24407), .S0(feed_fill[3]), 
          .S1(feed_fill[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(361[29:46])
    defparam feed_wr_9__I_0_1385_add_2_5.INIT0 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_5.INIT1 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_5.INJECT1_0 = "NO";
    defparam feed_wr_9__I_0_1385_add_2_5.INJECT1_1 = "NO";
    LUT4 i1_4_lut_adj_148 (.A(pcm_decim_count[7]), .B(pcm_decim_count[1]), 
         .C(pcm_decim_count[0]), .D(pcm_decim_count[6]), .Z(n32_adj_3246)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;
    defparam i1_4_lut_adj_148.init = 16'h2000;
    LUT4 i9790_4_lut (.A(ev_rd_data[3]), .B(ev_in_clear), .C(ev_ch_hi_0), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[3])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9790_4_lut.init = 16'h1222;
    CCU2D add_2557_9 (.A0(\mic_acc_i[2] [6]), .B0(n71_adj_3239), .C0(n4599), 
          .D0(GND_net), .A1(\mic_acc_i[2] [7]), .B1(n71_adj_3239), .C1(n4599), 
          .D1(GND_net), .CIN(n24287), .S0(n5727), .S1(n5726));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2557_9.INIT0 = 16'hd212;
    defparam add_2557_9.INIT1 = 16'hd212;
    defparam add_2557_9.INJECT1_0 = "NO";
    defparam add_2557_9.INJECT1_1 = "NO";
    DPR16X4C pcm_fifo4 (.DI0(GND_net), .DI1(GND_net), .DI2(GND_net), .DI3(GND_net), 
            .WAD0(pcm_wr_ptr[0]), .WAD1(pcm_wr_ptr[1]), .WAD2(pcm_wr_ptr[2]), 
            .WAD3(pcm_wr_ptr[3]), .WCK(pll_clk), .WRE(n14324), .RAD0(pcm_spi_sample_15__N_1381[0]), 
            .RAD1(pcm_spi_sample_15__N_1381[1]), .RAD2(pcm_spi_sample_15__N_1381[2]), 
            .RAD3(pcm_spi_sample_15__N_1381[3]), .DO0(n14291), .DO1(n14292), 
            .DO2(n14293), .DO3(n14294));
    defparam pcm_fifo4.initval = "0x0000000000000000";
    OB us_tx_pad_83 (.I(us_tx_c_83), .O(us_tx[83]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    DPR16X4C pcm_fifo3 (.DI0(GND_net), .DI1(GND_net), .DI2(pcm_acc_next[0]), 
            .DI3(pcm_acc_next[1]), .WAD0(pcm_wr_ptr[0]), .WAD1(pcm_wr_ptr[1]), 
            .WAD2(pcm_wr_ptr[2]), .WAD3(pcm_wr_ptr[3]), .WCK(pll_clk), 
            .WRE(n14324), .RAD0(pcm_spi_sample_15__N_1381[0]), .RAD1(pcm_spi_sample_15__N_1381[1]), 
            .RAD2(pcm_spi_sample_15__N_1381[2]), .RAD3(pcm_spi_sample_15__N_1381[3]), 
            .DO0(n14295), .DO1(n14296), .DO2(n14297), .DO3(n14298));
    defparam pcm_fifo3.initval = "0x0000000000000000";
    CCU2D add_2557_7 (.A0(\mic_acc_i[2] [4]), .B0(n71_adj_3239), .C0(n4599), 
          .D0(GND_net), .A1(\mic_acc_i[2] [5]), .B1(n71_adj_3239), .C1(n4599), 
          .D1(GND_net), .CIN(n24286), .COUT(n24287), .S0(n5729), .S1(n5728));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2557_7.INIT0 = 16'hd212;
    defparam add_2557_7.INIT1 = 16'hd212;
    defparam add_2557_7.INJECT1_0 = "NO";
    defparam add_2557_7.INJECT1_1 = "NO";
    FD1P3AX build_level_eff_i0_i0 (.D(n11116), .SP(pll_clk_enable_74), .CK(pll_clk), 
            .Q(build_level_eff[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_eff_i0_i0.GSR = "DISABLED";
    PFUMX i14550 (.BLUT(n25675), .ALUT(n25676), .C0(status_bit_index[0]), 
          .Z(n25677));
    FD1P3AX mic_sample_count_3128__i0 (.D(n24615), .SP(pll_clk_enable_528), 
            .CK(pll_clk), .Q(mic_sample_count[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(869[37:60])
    defparam mic_sample_count_3128__i0.GSR = "DISABLED";
    OBZ spi1_miso_pad (.I(spi1_miso_N_2452), .T(fpga_cs_n_c), .O(spi1_miso));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(435[12:21])
    DPR16X4C pcm_fifo2 (.DI0(pcm_acc_next[2]), .DI1(pcm_acc_next[3]), .DI2(pcm_acc_next[4]), 
            .DI3(pcm_acc_next[5]), .WAD0(pcm_wr_ptr[0]), .WAD1(pcm_wr_ptr[1]), 
            .WAD2(pcm_wr_ptr[2]), .WAD3(pcm_wr_ptr[3]), .WCK(pll_clk), 
            .WRE(n14324), .RAD0(pcm_spi_sample_15__N_1381[0]), .RAD1(pcm_spi_sample_15__N_1381[1]), 
            .RAD2(pcm_spi_sample_15__N_1381[2]), .RAD3(pcm_spi_sample_15__N_1381[3]), 
            .DO0(n14299), .DO1(n14300), .DO2(n14301), .DO3(n14302));
    defparam pcm_fifo2.initval = "0x0000000000000000";
    LUT4 mux_679_i4_3_lut_4_lut (.A(pending_sequence[3]), .B(accepted_sequence_spi[3]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[3])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i4_3_lut_4_lut.init = 16'hacaa;
    LUT4 ev_run_hold_s5_83__I_0_i15_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_14), .D(ev_run_hold_s5[14]), .Z(us_tx_next[14])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i15_3_lut_4_lut.init = 16'hbf40;
    FD1P3JX mic_lo_n_i6 (.D(mic_lo_n_next[6]), .SP(pll_clk_enable_587), 
            .PD(n22167), .CK(pll_clk), .Q(mic_lo_n[6])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_lo_n_i6.GSR = "DISABLED";
    FD1S3JX ev_state_FSM_i1 (.D(n15320), .CK(pll_clk), .PD(n10838), .Q(build_idle_N_2724));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam ev_state_FSM_i1.GSR = "DISABLED";
    LUT4 ev_run_hold_s5_83__I_0_i14_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_13), .D(ev_run_hold_s5[13]), .Z(us_tx_next[13])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i14_3_lut_4_lut.init = 16'hbf40;
    LUT4 i9789_4_lut (.A(ev_rd_data[4]), .B(ev_in_clear), .C(ev_ch_hi_0), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[4])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9789_4_lut.init = 16'h1222;
    LUT4 i9774_4_lut (.A(ev_rd_data[19]), .B(ev_in_clear), .C(ev_ch_hi_2), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[19])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9774_4_lut.init = 16'h1222;
    LUT4 i14365_4_lut (.A(spi_byte_count[1]), .B(spi_byte_count[8]), .C(spi_expected_last[1]), 
         .D(spi_expected_last[8]), .Z(n25488)) /* synthesis lut_function=(!(A (B (C (D))+!B !((D)+!C))+!A !(B (C+!(D))+!B (C+(D))))) */ ;
    defparam i14365_4_lut.init = 16'h7bde;
    LUT4 i1_4_lut_adj_149 (.A(spi_bit_count_2__N_1425), .B(n97), .C(n27514), 
         .D(n4), .Z(n25381)) /* synthesis lut_function=(!((B+(C+(D)))+!A)) */ ;
    defparam i1_4_lut_adj_149.init = 16'h0002;
    PFUMX i16127 (.BLUT(n27825), .ALUT(n10847), .C0(mic_warm), .Z(n27826));
    LUT4 i10059_2_lut (.A(time_divider[2]), .B(time_divider[5]), .Z(n20980)) /* synthesis lut_function=(A (B)) */ ;
    defparam i10059_2_lut.init = 16'h8888;
    LUT4 i3_4_lut (.A(time_divider[0]), .B(time_divider[3]), .C(time_divider[1]), 
         .D(time_divider[4]), .Z(n24518)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i3_4_lut.init = 16'h8000;
    LUT4 i14548_3_lut (.A(mic_ram_rd_data[15]), .B(mic_ram_rd_data[13]), 
         .C(status_bit_index[1]), .Z(n25675)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14548_3_lut.init = 16'hcaca;
    PFUMX i16114 (.BLUT(n27795), .ALUT(n27794), .C0(mic_warm), .Z(pll_clk_enable_171));
    LUT4 i13057_2_lut (.A(reset_count[0]), .B(n20439), .Z(n23953)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(38[41:60])
    defparam i13057_2_lut.init = 16'h8888;
    LUT4 shift_right_242_i11_4_lut (.A(n20963), .B(n27890), .C(status_bit_index[2]), 
         .D(pcm_read_count_latched_spi[4]), .Z(n11_adj_3337)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(433[11:70])
    defparam shift_right_242_i11_4_lut.init = 16'hcac0;
    LUT4 mux_679_i3_3_lut_4_lut (.A(pending_sequence[2]), .B(accepted_sequence_spi[2]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[2])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i3_3_lut_4_lut.init = 16'hacaa;
    LUT4 ev_run_hold_s5_83__I_0_i72_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_71), .D(ev_run_hold_s5[71]), .Z(us_tx_next[71])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i72_3_lut_4_lut.init = 16'hbf40;
    LUT4 i10042_2_lut (.A(status_bit_index[0]), .B(status_bit_index[1]), 
         .Z(n20963)) /* synthesis lut_function=(A (B)) */ ;
    defparam i10042_2_lut.init = 16'h8888;
    LUT4 LessThan_245_i8_3_lut (.A(n6_adj_3226), .B(pcm_read_count_latched_spi[3]), 
         .C(pcm_payload_bit[7]), .Z(n8_adj_3350)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(434[10:59])
    defparam LessThan_245_i8_3_lut.init = 16'h8e8e;
    LUT4 i1_2_lut_adj_150 (.A(mic_phase[2]), .B(mic_phase[1]), .Z(n109)) /* synthesis lut_function=(!((B)+!A)) */ ;
    defparam i1_2_lut_adj_150.init = 16'h2222;
    LUT4 LessThan_245_i6_3_lut (.A(n4_adj_3229), .B(pcm_read_count_latched_spi[2]), 
         .C(pcm_payload_bit[6]), .Z(n6_adj_3226)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(434[10:59])
    defparam LessThan_245_i6_3_lut.init = 16'h8e8e;
    FD1P3AX status_bit_index_i0_i0 (.D(status_next_index[0]), .SP(spi1_sck_N_161_enable_9), 
            .CK(spi1_sck_N_161), .Q(status_bit_index[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(444[14:90])
    defparam status_bit_index_i0_i0.GSR = "ENABLED";
    FD1P3AX mic_acc_gate__i1 (.D(mic_gate_index[0]), .SP(mic_acc_busy_N_2293), 
            .CK(pll_clk), .Q(mic_acc_gate[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_gate__i1.GSR = "DISABLED";
    LUT4 i1_2_lut_4_lut_adj_151 (.A(spi_byte_count[1]), .B(spi_byte_count[0]), 
         .C(n8), .D(spi_byte_count[2]), .Z(spi1_sck_c_enable_93)) /* synthesis lut_function=(!(A+!(B (C (D))))) */ ;
    defparam i1_2_lut_4_lut_adj_151.init = 16'h4000;
    LUT4 n1_bdd_3_lut_4_lut (.A(mic_acc_state[0]), .B(n21149), .C(mic_acc_state[1]), 
         .D(mic_acc_state[2]), .Z(n27763)) /* synthesis lut_function=(!(A (B (C+(D))+!B ((D)+!C))+!A ((D)+!C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam n1_bdd_3_lut_4_lut.init = 16'h0078;
    FD1P3IX mic_acc_i_3___i1 (.D(n5741), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[3] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i1.GSR = "DISABLED";
    FD1S3AX mem (.D(spi_rx_shift[6]), .CK(spi1_sck_c), .Q(n14287));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mem.GSR = "DISABLED";
    LUT4 i1_2_lut_3_lut_4_lut (.A(fpga_time[13]), .B(fpga_time[11]), .C(mic_warm), 
         .D(mic_ultrasonic), .Z(n17934)) /* synthesis lut_function=(!(((C+(D))+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(194[33:63])
    defparam i1_2_lut_3_lut_4_lut.init = 16'h0008;
    CCU2D pcm_wr_sync2_spi_5__I_0_add_2_3 (.A0(pcm_wr_sync2_spi[1]), .B0(pcm_rd_ptr_spi[1]), 
          .C0(GND_net), .D0(GND_net), .A1(pcm_wr_sync2_spi[2]), .B1(pcm_rd_ptr_spi[2]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24258), .COUT(n24259), .S0(pcm_count_spi[1]), 
          .S1(pcm_count_spi[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(216[33:66])
    defparam pcm_wr_sync2_spi_5__I_0_add_2_3.INIT0 = 16'h5999;
    defparam pcm_wr_sync2_spi_5__I_0_add_2_3.INIT1 = 16'h5999;
    defparam pcm_wr_sync2_spi_5__I_0_add_2_3.INJECT1_0 = "NO";
    defparam pcm_wr_sync2_spi_5__I_0_add_2_3.INJECT1_1 = "NO";
    CCU2D add_2557_5 (.A0(\mic_acc_i[2] [2]), .B0(n71_adj_3239), .C0(n4599), 
          .D0(GND_net), .A1(\mic_acc_i[2] [3]), .B1(n71_adj_3239), .C1(n4599), 
          .D1(GND_net), .CIN(n24285), .COUT(n24286), .S0(n5731), .S1(n5730));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2557_5.INIT0 = 16'hd212;
    defparam add_2557_5.INIT1 = 16'hd212;
    defparam add_2557_5.INJECT1_0 = "NO";
    defparam add_2557_5.INJECT1_1 = "NO";
    PFUMX i4369 (.BLUT(n15303), .ALUT(n25780), .C0(ev_fall_N_2693), .Z(n15304));
    LUT4 LessThan_245_i4_4_lut (.A(pcm_payload_bit[4]), .B(pcm_read_count_latched_spi[1]), 
         .C(pcm_payload_bit[5]), .D(pcm_read_count_latched_spi[0]), .Z(n4_adj_3229)) /* synthesis lut_function=(!(A ((C)+!B)+!A !(B ((D)+!C)+!B !(C+!(D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(434[10:59])
    defparam LessThan_245_i4_4_lut.init = 16'h4d0c;
    CCU2D feed_wr_9__I_0_1385_add_2_3 (.A0(feed_wr[1]), .B0(feed_rd[1]), 
          .C0(GND_net), .D0(GND_net), .A1(feed_wr[2]), .B1(feed_rd[2]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24405), .COUT(n24406), .S0(feed_fill[1]), 
          .S1(feed_fill[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(361[29:46])
    defparam feed_wr_9__I_0_1385_add_2_3.INIT0 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_3.INIT1 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_3.INJECT1_0 = "NO";
    defparam feed_wr_9__I_0_1385_add_2_3.INJECT1_1 = "NO";
    LUT4 i2293_2_lut (.A(n10847), .B(mic_warm), .Z(mic_warm_N_1918)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(812[18] 897[12])
    defparam i2293_2_lut.init = 16'h4444;
    LUT4 n27119_bdd_4_lut_then_3_lut (.A(mic_block_count[12]), .B(mic_block_count[14]), 
         .C(status_bit_index[1]), .Z(n27867)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27119_bdd_4_lut_then_3_lut.init = 16'hacac;
    LUT4 i1_2_lut_4_lut_adj_152 (.A(ws2812_settle[3]), .B(ws2812_settle[1]), 
         .C(ws2812_settle[2]), .D(ws2812_settle[0]), .Z(ws2812_enable_N_2606)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(711[22:43])
    defparam i1_2_lut_4_lut_adj_152.init = 16'hfffe;
    CCU2D feed_wr_9__I_0_1385_add_2_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(feed_wr[0]), .B1(feed_rd[0]), .C1(GND_net), 
          .D1(GND_net), .COUT(n24405), .S1(feed_fill[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(361[29:46])
    defparam feed_wr_9__I_0_1385_add_2_1.INIT0 = 16'h0000;
    defparam feed_wr_9__I_0_1385_add_2_1.INIT1 = 16'h5999;
    defparam feed_wr_9__I_0_1385_add_2_1.INJECT1_0 = "NO";
    defparam feed_wr_9__I_0_1385_add_2_1.INJECT1_1 = "NO";
    LUT4 n27119_bdd_4_lut_else_3_lut (.A(mic_block_count[13]), .B(mic_block_count[15]), 
         .C(status_bit_index[1]), .Z(n27866)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27119_bdd_4_lut_else_3_lut.init = 16'hacac;
    LUT4 i2_3_lut_4_lut (.A(link_timeout), .B(stop_event), .C(ws2812_enable_N_2601), 
         .D(ws2812_enable_N_2602), .Z(pll_clk_enable_88)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i2_3_lut_4_lut.init = 16'hfffe;
    LUT4 i13167_1_lut (.A(spi_bit_count[0]), .Z(n20)) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(576[34:54])
    defparam i13167_1_lut.init = 16'h5555;
    LUT4 n26975_bdd_4_lut (.A(n26975), .B(\mic_win_q[2] [6]), .C(\mic_win_i[2] [6]), 
         .D(mic_acc_word[0]), .Z(n26978)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n26975_bdd_4_lut.init = 16'haad8;
    LUT4 mic_acc_word_2__bdd_4_lut_15612 (.A(mic_acc_word[2]), .B(\mic_win_i[3] [6]), 
         .C(\mic_win_q[3] [6]), .D(mic_acc_word[0]), .Z(n26975)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15612.init = 16'he4aa;
    LUT4 ev_run_hold_s5_83__I_0_i13_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_12), .D(ev_run_hold_s5[12]), .Z(us_tx_next[12])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i13_3_lut_4_lut.init = 16'hbf40;
    LUT4 mic_acc_state_0__bdd_4_lut_16298 (.A(mic_acc_state[0]), .B(n21149), 
         .C(mic_acc_state[2]), .D(mic_acc_state[1]), .Z(n17873)) /* synthesis lut_function=(A (B (C)+!B (C+!(D)))+!A (C (D)+!C !(D))) */ ;
    defparam mic_acc_state_0__bdd_4_lut_16298.init = 16'hf0a7;
    LUT4 n27113_bdd_4_lut_then_3_lut (.A(mic_block_count[8]), .B(mic_block_count[10]), 
         .C(status_bit_index[1]), .Z(n27871)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27113_bdd_4_lut_then_3_lut.init = 16'hacac;
    CCU2D add_2557_3 (.A0(\mic_acc_i[2] [0]), .B0(n71_adj_3239), .C0(n4599), 
          .D0(GND_net), .A1(\mic_acc_i[2] [1]), .B1(n71_adj_3239), .C1(n4599), 
          .D1(GND_net), .CIN(n24284), .COUT(n24285), .S0(n5733), .S1(n5732));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2557_3.INIT0 = 16'hd121;
    defparam add_2557_3.INIT1 = 16'hd212;
    defparam add_2557_3.INJECT1_0 = "NO";
    defparam add_2557_3.INJECT1_1 = "NO";
    LUT4 i14957_2_lut_3_lut (.A(spi_byte_count[0]), .B(n8), .C(spi_byte_count[2]), 
         .Z(spi1_sck_c_enable_117)) /* synthesis lut_function=(!(A+((C)+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14957_2_lut_3_lut.init = 16'h0404;
    LUT4 i14967_4_lut_then_4_lut (.A(mic_acc_state[2]), .B(n21149), .C(mic_acc_state[1]), 
         .D(mic_acc_state[0]), .Z(n27864)) /* synthesis lut_function=(!(A (C+(D))+!A (B (C (D)+!C !(D))+!B !(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i14967_4_lut_then_4_lut.init = 16'h145a;
    LUT4 i9773_4_lut (.A(ev_rd_data[20]), .B(ev_in_clear), .C(ev_ch_hi_2), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[20])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9773_4_lut.init = 16'h1222;
    LUT4 i1_2_lut_3_lut_adj_153 (.A(spi_byte_count[0]), .B(n8), .C(spi_byte_count[2]), 
         .Z(spi1_sck_c_enable_124)) /* synthesis lut_function=(!(((C)+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i1_2_lut_3_lut_adj_153.init = 16'h0808;
    LUT4 run_addr_s3_8__I_0_i9_3_lut_4_lut (.A(run_addr_s3[8]), .B(active_bank), 
         .C(staging_rd_page_N_2729), .D(phase_step_s3), .Z(event_rd_addr[8])) /* synthesis lut_function=(A (((D)+!C)+!B)+!A !(B+((D)+!C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[33:74])
    defparam run_addr_s3_8__I_0_i9_3_lut_4_lut.init = 16'haa3a;
    LUT4 spi_command_1__bdd_2_lut_16483 (.A(spi_command[1]), .B(spi_command[3]), 
         .Z(n27404)) /* synthesis lut_function=(!((B)+!A)) */ ;
    defparam spi_command_1__bdd_2_lut_16483.init = 16'h2222;
    LUT4 mic_acc_word_2__bdd_4_lut_15813 (.A(mic_acc_word[2]), .B(\mic_win_i[3] [5]), 
         .C(\mic_win_q[3] [5]), .D(mic_acc_word[0]), .Z(n27233)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15813.init = 16'he4aa;
    LUT4 i3259_2_lut (.A(ev_fall), .B(ev_fall_N_2693), .Z(n13809)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i3259_2_lut.init = 16'h8888;
    CCU2D sub_1616_add_2_7 (.A0(status_bit_index[8]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24404), .S0(pcm_payload_bit[8]));
    defparam sub_1616_add_2_7.INIT0 = 16'h5555;
    defparam sub_1616_add_2_7.INIT1 = 16'h0000;
    defparam sub_1616_add_2_7.INJECT1_0 = "NO";
    defparam sub_1616_add_2_7.INJECT1_1 = "NO";
    CCU2D sub_1616_add_2_5 (.A0(status_bit_index[6]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(status_bit_index[7]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24403), .COUT(n24404), .S0(pcm_payload_bit[6]), 
          .S1(pcm_payload_bit[7]));
    defparam sub_1616_add_2_5.INIT0 = 16'h5555;
    defparam sub_1616_add_2_5.INIT1 = 16'h5aaa;
    defparam sub_1616_add_2_5.INJECT1_0 = "NO";
    defparam sub_1616_add_2_5.INJECT1_1 = "NO";
    LUT4 i1_2_lut_4_lut_adj_154 (.A(ws2812_enable_N_2601), .B(n7), .C(frame_toggle_sync), 
         .D(frame_toggle_seen), .Z(n17044)) /* synthesis lut_function=(!((B+!(C (D)+!C !(D)))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(665[18] 681[12])
    defparam i1_2_lut_4_lut_adj_154.init = 16'h2002;
    LUT4 cs_sync_d_I_0_1575_2_lut (.A(cs_sync_d), .B(cs_sync), .Z(cs_fall)) /* synthesis lut_function=(!((B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(389[20:41])
    defparam cs_sync_d_I_0_1575_2_lut.init = 16'h2222;
    LUT4 i4113_2_lut (.A(link_idle[0]), .B(pll_clk_enable_179), .Z(n11_adj_3343)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i4113_2_lut.init = 16'h6666;
    LUT4 n27113_bdd_4_lut_else_3_lut (.A(mic_block_count[9]), .B(mic_block_count[11]), 
         .C(status_bit_index[1]), .Z(n27870)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27113_bdd_4_lut_else_3_lut.init = 16'hacac;
    LUT4 i10248_4_lut (.A(status_bit_index[3]), .B(status_bit_index[8]), 
         .C(status_bit_index[7]), .D(n17023), .Z(n21171)) /* synthesis lut_function=(A (B+(C))+!A (B+(C (D)))) */ ;
    defparam i10248_4_lut.init = 16'hfcec;
    CCU2D add_2557_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n4599), .B1(n71_adj_3239), .C1(GND_net), .D1(GND_net), 
          .COUT(n24284));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2557_1.INIT0 = 16'hF000;
    defparam add_2557_1.INIT1 = 16'hdddd;
    defparam add_2557_1.INJECT1_0 = "NO";
    defparam add_2557_1.INJECT1_1 = "NO";
    LUT4 mic_cfg_count_6__I_0_i10_3_lut (.A(n8_adj_3288), .B(mic_done_N_2657[4]), 
         .C(mic_cfg_count[4]), .Z(n10_adj_3287)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_cfg_count_6__I_0_i10_3_lut.init = 16'h8e8e;
    LUT4 i2253_2_lut_3_lut (.A(frame_req), .B(swap_pending), .C(build_idle_N_2724), 
         .Z(pll_clk_enable_510)) /* synthesis lut_function=(!((B+!(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i2253_2_lut_3_lut.init = 16'h2020;
    LUT4 i1_2_lut_adj_155 (.A(mod_settle[1]), .B(mod_settle[0]), .Z(n16474)) /* synthesis lut_function=(A (B)+!A !(B)) */ ;
    defparam i1_2_lut_adj_155.init = 16'h9999;
    LUT4 i3626_2_lut (.A(mod_settle[1]), .B(mod_settle[0]), .Z(n4_adj_3335)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(695[27:44])
    defparam i3626_2_lut.init = 16'heeee;
    DPR16X4C pcm_fifo0 (.DI0(pcm_acc_next[6]), .DI1(pcm_acc_next[7]), .DI2(pcm_acc_next[8]), 
            .DI3(pcm_acc_next[9]), .WAD0(pcm_wr_ptr[0]), .WAD1(pcm_wr_ptr[1]), 
            .WAD2(pcm_wr_ptr[2]), .WAD3(pcm_wr_ptr[3]), .WCK(pll_clk), 
            .WRE(n14325), .RAD0(pcm_spi_sample_15__N_1381[0]), .RAD1(pcm_spi_sample_15__N_1381[1]), 
            .RAD2(pcm_spi_sample_15__N_1381[2]), .RAD3(pcm_spi_sample_15__N_1381[3]), 
            .DO0(n14319), .DO1(n14320), .DO2(n14321), .DO3(n14322));
    defparam pcm_fifo0.initval = "0x0000000000000000";
    LUT4 i4114_2_lut_3_lut (.A(ws2812_frame_done), .B(ws2812_frames_left[0]), 
         .C(ws2812_frames_left[1]), .Z(n3369)) /* synthesis lut_function=(!(A (B+!(C))+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(661[13:68])
    defparam i4114_2_lut_3_lut.init = 16'h6464;
    LUT4 i1_2_lut_adj_156 (.A(n17_adj_3338), .B(n17106), .Z(spi1_sck_c_enable_16)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(574[22] 577[16])
    defparam i1_2_lut_adj_156.init = 16'h4444;
    FD1S3AX mem_3392 (.D(spi_rx_shift[5]), .CK(spi1_sck_c), .Q(n14285));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mem_3392.GSR = "DISABLED";
    LUT4 mic_acc_state_0__bdd_4_lut_16154 (.A(mic_acc_state[0]), .B(n21149), 
         .C(mic_acc_state[1]), .D(mic_acc_last), .Z(n27586)) /* synthesis lut_function=(!(A (((D)+!C)+!B)+!A (C))) */ ;
    defparam mic_acc_state_0__bdd_4_lut_16154.init = 16'h0585;
    LUT4 n27101_bdd_4_lut_15880_then_3_lut (.A(mic_block_count[4]), .B(mic_block_count[6]), 
         .C(status_bit_index[1]), .Z(n27874)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27101_bdd_4_lut_15880_then_3_lut.init = 16'hacac;
    LUT4 i9842_4_lut (.A(mod_settle[3]), .B(feed_rd_9__N_1712), .C(mod_settle[2]), 
         .D(n4_adj_3335), .Z(n3639)) /* synthesis lut_function=(A (B+(C+(D)))+!A (B+!(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(694[18] 704[12])
    defparam i9842_4_lut.init = 16'heeed;
    LUT4 n27101_bdd_4_lut_15880_else_3_lut (.A(mic_block_count[5]), .B(mic_block_count[7]), 
         .C(status_bit_index[1]), .Z(n27873)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27101_bdd_4_lut_15880_else_3_lut.init = 16'hacac;
    FD1S3AX mem_3391 (.D(spi_rx_shift[4]), .CK(spi1_sck_c), .Q(n14283));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mem_3391.GSR = "DISABLED";
    FD1S3AX mem_3390 (.D(spi_rx_shift[3]), .CK(spi1_sck_c), .Q(n14281));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mem_3390.GSR = "DISABLED";
    PFUMX i16323 (.BLUT(n27879), .ALUT(n28139), .C0(pcm_spi_sample_15__N_1381[4]), 
          .Z(n28140));
    LUT4 i3184_4_lut (.A(link_timeout), .B(cs_fall), .C(link_tick_d), 
         .D(fpga_time[10]), .Z(pll_clk_enable_179)) /* synthesis lut_function=(A (B)+!A (B+!(C+!(D)))) */ ;
    defparam i3184_4_lut.init = 16'hcdcc;
    LUT4 i9788_4_lut (.A(ev_rd_data[5]), .B(ev_in_clear), .C(ev_ch_hi_0), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[5])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9788_4_lut.init = 16'h1222;
    LUT4 i1_2_lut_adj_157 (.A(mic_warm), .B(n10868), .Z(n71_adj_3239)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i1_2_lut_adj_157.init = 16'heeee;
    LUT4 mic_cfg_count_6__I_0_i8_3_lut (.A(n6_adj_3289), .B(mic_done_N_2657[3]), 
         .C(mic_cfg_count[3]), .Z(n8_adj_3288)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_cfg_count_6__I_0_i8_3_lut.init = 16'h8e8e;
    CCU2D pcm_wr_sync2_spi_5__I_0_add_2_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_wr_sync2_spi[0]), .B1(pcm_rd_ptr_spi[0]), 
          .C1(GND_net), .D1(GND_net), .COUT(n24258), .S1(pcm_count_spi[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(216[33:66])
    defparam pcm_wr_sync2_spi_5__I_0_add_2_1.INIT0 = 16'h0000;
    defparam pcm_wr_sync2_spi_5__I_0_add_2_1.INIT1 = 16'h5999;
    defparam pcm_wr_sync2_spi_5__I_0_add_2_1.INJECT1_0 = "NO";
    defparam pcm_wr_sync2_spi_5__I_0_add_2_1.INJECT1_1 = "NO";
    LUT4 mic_cfg_count_6__I_0_i6_3_lut (.A(n4_adj_3290), .B(mic_done_N_2657[2]), 
         .C(mic_cfg_count[2]), .Z(n6_adj_3289)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_cfg_count_6__I_0_i6_3_lut.init = 16'h8e8e;
    LUT4 i832_2_lut (.A(mic_data_1_c), .B(mic_lo_q_r), .Z(n4628)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam i832_2_lut.init = 16'h6666;
    CCU2D status_bit_index_8__I_0_1373_9 (.A0(status_bit_index[7]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(status_bit_index[8]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24256), .S0(status_bit_index_8__N_1387[7]), 
          .S1(status_bit_index_8__N_1387[8]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(417[37:60])
    defparam status_bit_index_8__I_0_1373_9.INIT0 = 16'h5aaa;
    defparam status_bit_index_8__I_0_1373_9.INIT1 = 16'h5aaa;
    defparam status_bit_index_8__I_0_1373_9.INJECT1_0 = "NO";
    defparam status_bit_index_8__I_0_1373_9.INJECT1_1 = "NO";
    LUT4 i1_2_lut_3_lut_adj_158 (.A(mic_warm), .B(mic_phase[0]), .C(n22321), 
         .Z(n46_adj_3223)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i1_2_lut_3_lut_adj_158.init = 16'hfefe;
    LUT4 mic_cfg_count_6__I_0_i4_4_lut (.A(mic_done_N_2657[0]), .B(mic_done_N_2657[1]), 
         .C(mic_cfg_count[1]), .D(mic_cfg_count[0]), .Z(n4_adj_3290)) /* synthesis lut_function=(A (B+!(C))+!A !(B (C (D))+!B (C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_cfg_count_6__I_0_i4_4_lut.init = 16'h8ecf;
    LUT4 ev_run_hold_s5_83__I_0_i21_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_20), .D(ev_run_hold_s5[20]), .Z(us_tx_next[20])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i21_3_lut_4_lut.init = 16'hbf40;
    CCU2D pcm_wr_ptr_3126_add_4_7 (.A0(pcm_wr_ptr[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24280), .S0(n30_adj_3301));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126_add_4_7.INIT0 = 16'hfaaa;
    defparam pcm_wr_ptr_3126_add_4_7.INIT1 = 16'h0000;
    defparam pcm_wr_ptr_3126_add_4_7.INJECT1_0 = "NO";
    defparam pcm_wr_ptr_3126_add_4_7.INJECT1_1 = "NO";
    CCU2D status_bit_index_8__I_0_1373_7 (.A0(status_bit_index[5]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(status_bit_index[6]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24255), .COUT(n24256), .S0(status_next_index[5]), 
          .S1(status_next_index[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(417[37:60])
    defparam status_bit_index_8__I_0_1373_7.INIT0 = 16'h5aaa;
    defparam status_bit_index_8__I_0_1373_7.INIT1 = 16'h5aaa;
    defparam status_bit_index_8__I_0_1373_7.INJECT1_0 = "NO";
    defparam status_bit_index_8__I_0_1373_7.INJECT1_1 = "NO";
    FD1S3AX mem_3389 (.D(spi_rx_shift[2]), .CK(spi1_sck_c), .Q(n14279));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mem_3389.GSR = "DISABLED";
    FD1S3AX mem_3388 (.D(spi_rx_shift[1]), .CK(spi1_sck_c), .Q(n14277));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mem_3388.GSR = "DISABLED";
    FD1S3AX mem_3387 (.D(spi_rx_shift[0]), .CK(spi1_sck_c), .Q(n14275));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mem_3387.GSR = "DISABLED";
    FD1S3AX feed_rd_3123__i0 (.D(n78_adj_3353), .CK(pll_clk), .Q(feed_rd[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i0.GSR = "DISABLED";
    FD1S3AX mem_3386 (.D(spi1_mosi_c_0), .CK(spi1_sck_c), .Q(n14273));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mem_3386.GSR = "DISABLED";
    FD1S3AX mem_3385 (.D(feed_we), .CK(pll_clk), .Q(n14270));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3385.GSR = "DISABLED";
    LUT4 i15000_4_lut (.A(n25319), .B(spi_extension_length[5]), .C(n21005), 
         .D(n21157), .Z(n25320)) /* synthesis lut_function=(!(A+(B (C+(D))+!B (C)))) */ ;
    defparam i15000_4_lut.init = 16'h0105;
    FD1S3AX mem_3383 (.D(n69), .CK(pll_clk), .Q(n14268));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3383.GSR = "DISABLED";
    FD1S3AX mem_3380 (.D(n70), .CK(pll_clk), .Q(n14266));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3380.GSR = "DISABLED";
    FD1S3AX mem_3368 (.D(n76), .CK(pll_clk), .Q(n14254));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3368.GSR = "DISABLED";
    FD1S3AX mem_3370 (.D(n75), .CK(pll_clk), .Q(n14256));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3370.GSR = "DISABLED";
    CCU2D sub_1616_add_2_3 (.A0(status_bit_index[4]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(status_bit_index[5]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24402), .COUT(n24403), .S0(pcm_payload_bit[4]), 
          .S1(pcm_payload_bit[5]));
    defparam sub_1616_add_2_3.INIT0 = 16'h5555;
    defparam sub_1616_add_2_3.INIT1 = 16'h5555;
    defparam sub_1616_add_2_3.INJECT1_0 = "NO";
    defparam sub_1616_add_2_3.INJECT1_1 = "NO";
    LUT4 i4_4_lut_adj_159 (.A(spi_byte_count[1]), .B(n14_adj_3232), .C(n17128), 
         .D(n6), .Z(spi1_sck_c_enable_164)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i4_4_lut_adj_159.init = 16'h8000;
    CCU2D status_bit_index_8__I_0_1373_5 (.A0(status_bit_index[3]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(status_bit_index[4]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24254), .COUT(n24255), .S0(status_next_index[3]), 
          .S1(status_next_index[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(417[37:60])
    defparam status_bit_index_8__I_0_1373_5.INIT0 = 16'h5aaa;
    defparam status_bit_index_8__I_0_1373_5.INIT1 = 16'h5aaa;
    defparam status_bit_index_8__I_0_1373_5.INJECT1_0 = "NO";
    defparam status_bit_index_8__I_0_1373_5.INJECT1_1 = "NO";
    LUT4 n26987_bdd_4_lut (.A(n26987), .B(n26901), .C(n26897), .D(status_next_bit_N_2770[3]), 
         .Z(n26990)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n26987_bdd_4_lut.init = 16'haad8;
    LUT4 i1_2_lut_3_lut_adj_160 (.A(spi_command[0]), .B(spi_command[1]), 
         .C(n17181), .Z(spi_mod_feed_N_2490)) /* synthesis lut_function=(A+((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(163[32:61])
    defparam i1_2_lut_3_lut_adj_160.init = 16'hfbfb;
    LUT4 i7063_4_lut (.A(spi1_sck_c_enable_164), .B(n24535), .C(pcm_count_spi[5]), 
         .D(pcm_count_spi[4]), .Z(n18006)) /* synthesis lut_function=(A (B (C+(D))+!B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i7063_4_lut.init = 16'ha8a0;
    PFUMX i14580 (.BLUT(n25705), .ALUT(n25706), .C0(spi1_miso_N_2463[2]), 
          .Z(spi1_miso_N_2456));
    LUT4 n27750_bdd_2_lut_3_lut_4_lut (.A(n27748), .B(mic_acc_busy_N_2302), 
         .C(mic_cfg_width[1]), .D(mic_cfg_width[5]), .Z(n27751)) /* synthesis lut_function=(!((B+(C+(D)))+!A)) */ ;
    defparam n27750_bdd_2_lut_3_lut_4_lut.init = 16'h0002;
    FD1S3AX mem_3372 (.D(n74), .CK(pll_clk), .Q(n14258));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3372.GSR = "DISABLED";
    FD1S3AX mem_3374 (.D(n73), .CK(pll_clk), .Q(n14260));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3374.GSR = "DISABLED";
    FD1S3IX swap_pending_1260 (.D(swap_pending_N_2717), .CK(pll_clk), .CD(n10838), 
            .Q(swap_pending)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam swap_pending_1260.GSR = "DISABLED";
    LUT4 i2181_2_lut_3_lut (.A(mic_acc_busy_N_2302), .B(mic_gate_active), 
         .C(mic_acc_gate_6__N_2283), .Z(n17882)) /* synthesis lut_function=(!((B+!(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(965[22] 971[16])
    defparam i2181_2_lut_3_lut.init = 16'h2020;
    LUT4 i9745_4_lut (.A(ev_rd_data[48]), .B(ev_in_clear), .C(ev_ch_hi_6), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[48])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9745_4_lut.init = 16'h1222;
    LUT4 i1_3_lut_adj_161 (.A(n17_adj_3338), .B(n17106), .C(spi_mod_feed_N_2490), 
         .Z(n4_adj_3252)) /* synthesis lut_function=(A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(75[24:33])
    defparam i1_3_lut_adj_161.init = 16'h8080;
    LUT4 n27131_bdd_4_lut_4_lut (.A(status_bit_index[3]), .B(n27914), .C(n27875), 
         .D(n27131), .Z(n27134)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(431[27:54])
    defparam n27131_bdd_4_lut_4_lut.init = 16'hf588;
    LUT4 i1_4_lut_adj_162 (.A(mic_acc_state[2]), .B(mic_done_N_2650), .C(n10975), 
         .D(n85_adj_3347), .Z(n13795)) /* synthesis lut_function=(A (B+!(C+!(D)))+!A (B+!(C))) */ ;
    defparam i1_4_lut_adj_162.init = 16'hcfcd;
    LUT4 i1_2_lut_adj_163 (.A(mic_acc_busy_N_2292), .B(n18737), .Z(mic_done_N_2650)) /* synthesis lut_function=(!((B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_adj_163.init = 16'h2222;
    LUT4 i2_3_lut_4_lut_adj_164 (.A(pcm_rd_ptr_spi[0]), .B(pcm_payload_bit[4]), 
         .C(pcm_rd_ptr_spi[1]), .D(pcm_payload_bit[5]), .Z(pcm_spi_sample_15__N_1381[1])) /* synthesis lut_function=(A (B (C (D)+!C !(D))+!B !(C (D)+!C !(D)))+!A !(C (D)+!C !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(430[18:55])
    defparam i2_3_lut_4_lut_adj_164.init = 16'h8778;
    LUT4 i14909_2_lut (.A(pll_clk_enable_589), .B(mic_run_state_1__N_2410[1]), 
         .Z(n10975)) /* synthesis lut_function=(!(A+(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(929[9] 950[12])
    defparam i14909_2_lut.init = 16'h1111;
    LUT4 ev_run_hold_s5_83__I_0_i12_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_11), .D(ev_run_hold_s5[11]), .Z(us_tx_next[11])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i12_3_lut_4_lut.init = 16'hbf40;
    LUT4 i3_4_lut_adj_165 (.A(pcm_count_spi[0]), .B(pcm_count_spi[3]), .C(pcm_count_spi[2]), 
         .D(pcm_count_spi[1]), .Z(n24535)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i3_4_lut_adj_165.init = 16'hfffe;
    LUT4 i824_2_lut (.A(mic_data_0_c), .B(mic_lo_q_r), .Z(n4570)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam i824_2_lut.init = 16'h6666;
    LUT4 i1_2_lut_4_lut_adj_166 (.A(mic_warm), .B(fpga_time[13]), .C(fpga_time[11]), 
         .D(mic_ultrasonic), .Z(pll_clk_enable_166)) /* synthesis lut_function=(A+!(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_4_lut_adj_166.init = 16'haaea;
    LUT4 i1_2_lut_adj_167 (.A(mic_acc_state[0]), .B(mic_acc_state[1]), .Z(n85_adj_3347)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(248[17:30])
    defparam i1_2_lut_adj_167.init = 16'heeee;
    LUT4 i1_2_lut_3_lut_adj_168 (.A(n14_adj_3313), .B(spi_command[3]), .C(spi_command[2]), 
         .Z(n17198)) /* synthesis lut_function=(A+(B+!(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(164[38:60])
    defparam i1_2_lut_3_lut_adj_168.init = 16'hefef;
    LUT4 i3_4_lut_adj_169 (.A(spi_byte_count[0]), .B(n16_adj_3349), .C(n8_adj_3339), 
         .D(spi_byte_count[1]), .Z(n17_adj_3338)) /* synthesis lut_function=((B+(C+(D)))+!A) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(479[30:53])
    defparam i3_4_lut_adj_169.init = 16'hfffd;
    LUT4 i2187_2_lut_3_lut (.A(mic_acc_busy_N_2302), .B(mic_gate_active), 
         .C(mic_acc_gate_6__N_2283), .Z(n10989)) /* synthesis lut_function=(!(A (B (C))+!A (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(965[22] 971[16])
    defparam i2187_2_lut_3_lut.init = 16'h2f2f;
    LUT4 i9801_2_lut (.A(mic_lo_n_next_6__N_648[5]), .B(n13_adj_3231), .Z(mic_lo_n_next[5])) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(230[33:79])
    defparam i9801_2_lut.init = 16'h8888;
    LUT4 i13169_2_lut (.A(spi_bit_count[1]), .B(spi_bit_count[0]), .Z(n19)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(576[34:54])
    defparam i13169_2_lut.init = 16'h6666;
    LUT4 i14993_2_lut (.A(mic_phase[0]), .B(mic_warm), .Z(n25516)) /* synthesis lut_function=(!(A+(B))) */ ;
    defparam i14993_2_lut.init = 16'h1111;
    LUT4 n27095_bdd_4_lut_else_3_lut (.A(n14303), .B(n14304), .C(status_bit_index[0]), 
         .Z(n27879)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27095_bdd_4_lut_else_3_lut.init = 16'hacac;
    LUT4 i9772_4_lut (.A(ev_rd_data[21]), .B(ev_in_clear), .C(ev_ch_hi_2), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[21])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9772_4_lut.init = 16'h1222;
    LUT4 mic_cfg_width_6__I_0_1528_i12_3_lut (.A(n10_adj_3292), .B(mic_acc_last_N_2675[5]), 
         .C(mic_cfg_width[5]), .Z(n12_adj_3291)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(970[34:73])
    defparam mic_cfg_width_6__I_0_1528_i12_3_lut.init = 16'h8e8e;
    LUT4 i13176_3_lut (.A(spi_bit_count[2]), .B(spi_bit_count[1]), .C(spi_bit_count[0]), 
         .Z(n18)) /* synthesis lut_function=(!(A (B (C))+!A !(B (C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(576[34:54])
    defparam i13176_3_lut.init = 16'h6a6a;
    LUT4 run_addr_s3_8__I_0_i8_3_lut_4_lut (.A(run_addr_s3[7]), .B(rmw_slot[7]), 
         .C(staging_rd_page_N_2729), .D(phase_step_s3), .Z(event_rd_addr[7])) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[33:74])
    defparam run_addr_s3_8__I_0_i8_3_lut_4_lut.init = 16'haaca;
    PFUMX i16093 (.BLUT(n27763), .ALUT(n27762), .C0(n17873), .Z(mic_acc_state_2__N_750[1]));
    LUT4 mic_cfg_width_6__I_0_1528_i10_3_lut (.A(n8_adj_3293), .B(mic_acc_last_N_2675[4]), 
         .C(mic_cfg_width[4]), .Z(n10_adj_3292)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(970[34:73])
    defparam mic_cfg_width_6__I_0_1528_i10_3_lut.init = 16'h8e8e;
    LUT4 i14361_2_lut_3_lut (.A(spi_extension_length[1]), .B(spi_extension_length[2]), 
         .C(n17020), .Z(n25484)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i14361_2_lut_3_lut.init = 16'hfefe;
    FD1P3IX ev_ch_3124__i6 (.D(n34_adj_3278), .SP(pll_clk_enable_165), .CD(n17985), 
            .CK(pll_clk), .Q(ev_ch[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124__i6.GSR = "DISABLED";
    FD1P3IX ev_ch_3124__i5 (.D(n35_adj_3277), .SP(pll_clk_enable_165), .CD(n17985), 
            .CK(pll_clk), .Q(ev_ch[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124__i5.GSR = "DISABLED";
    LUT4 i1_2_lut_3_lut_4_lut_adj_170 (.A(fpga_time[13]), .B(fpga_time[11]), 
         .C(mic_warm), .D(mic_ultrasonic), .Z(pll_clk_enable_14)) /* synthesis lut_function=(A (B+(C+(D)))+!A (C+(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(194[33:63])
    defparam i1_2_lut_3_lut_4_lut_adj_170.init = 16'hfff8;
    FD1P3IX running_1261 (.D(n28580), .SP(active_bank_N_900), .CD(n10838), 
            .CK(pll_clk), .Q(running)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam running_1261.GSR = "DISABLED";
    FD1P3IX ev_ch_3124__i4 (.D(n36_adj_3276), .SP(pll_clk_enable_165), .CD(n17985), 
            .CK(pll_clk), .Q(ev_ch[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124__i4.GSR = "DISABLED";
    FD1S3AX mem_3376 (.D(n72), .CK(pll_clk), .Q(n14262));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam mem_3376.GSR = "DISABLED";
    FD1P3IX ev_ch_3124__i3 (.D(n37_adj_3275), .SP(pll_clk_enable_165), .CD(n17985), 
            .CK(pll_clk), .Q(ev_ch[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124__i3.GSR = "DISABLED";
    FD1P3IX ev_ch_3124__i2 (.D(n38_adj_3274), .SP(pll_clk_enable_165), .CD(n17985), 
            .CK(pll_clk), .Q(ev_ch[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124__i2.GSR = "DISABLED";
    FD1P3IX ev_ch_3124__i1 (.D(n39_adj_3273), .SP(pll_clk_enable_165), .CD(n17985), 
            .CK(pll_clk), .Q(ev_ch[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124__i1.GSR = "DISABLED";
    FD1P3IX mic_warm_half_3125__i7 (.D(n38_adj_3286), .SP(pll_clk_enable_166), 
            .CD(n18060), .CK(pll_clk), .Q(mic_warm_half[7])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125__i7.GSR = "DISABLED";
    LUT4 i2_3_lut_4_lut_adj_171 (.A(spi_byte_count[1]), .B(spi_byte_count[2]), 
         .C(n20467), .D(n21141), .Z(n25431)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i2_3_lut_4_lut_adj_171.init = 16'hfffe;
    FD1P3IX mic_warm_half_3125__i6 (.D(n39_adj_3285), .SP(pll_clk_enable_166), 
            .CD(n18060), .CK(pll_clk), .Q(mic_warm_half[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125__i6.GSR = "DISABLED";
    FD1P3IX mic_warm_half_3125__i5 (.D(n40_adj_3284), .SP(pll_clk_enable_166), 
            .CD(n18060), .CK(pll_clk), .Q(mic_warm_half[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125__i5.GSR = "DISABLED";
    FD1P3IX mic_warm_half_3125__i4 (.D(n41_adj_3283), .SP(pll_clk_enable_166), 
            .CD(n18060), .CK(pll_clk), .Q(mic_warm_half[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125__i4.GSR = "DISABLED";
    FD1P3IX mic_warm_half_3125__i3 (.D(n42_adj_3282), .SP(pll_clk_enable_166), 
            .CD(n18060), .CK(pll_clk), .Q(mic_warm_half[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125__i3.GSR = "DISABLED";
    FD1P3IX mic_warm_half_3125__i2 (.D(n43_adj_3281), .SP(pll_clk_enable_166), 
            .CD(n18060), .CK(pll_clk), .Q(mic_warm_half[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125__i2.GSR = "DISABLED";
    FD1P3IX mic_warm_half_3125__i1 (.D(n44_adj_3280), .SP(pll_clk_enable_166), 
            .CD(n18060), .CK(pll_clk), .Q(mic_warm_half[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125__i1.GSR = "DISABLED";
    FD1P3IX build_level_eff_i0_i7 (.D(event_level[7]), .SP(pll_clk_enable_74), 
            .CD(n18052), .CK(pll_clk), .Q(build_level_eff[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_eff_i0_i7.GSR = "DISABLED";
    LUT4 i1_2_lut_3_lut_adj_172 (.A(spi_byte_count[1]), .B(spi_byte_count[2]), 
         .C(spi_byte_count[3]), .Z(n17206)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i1_2_lut_3_lut_adj_172.init = 16'hfefe;
    LUT4 i1_2_lut_4_lut_adj_173 (.A(mic_cfg_settle[0]), .B(n17), .C(mic_cfg_toggle_seen), 
         .D(mic_cfg_toggle_sync), .Z(pll_clk_enable_86)) /* synthesis lut_function=(A+(B+!(C (D)+!C !(D)))) */ ;
    defparam i1_2_lut_4_lut_adj_173.init = 16'heffe;
    LUT4 i12748_3_lut_4_lut (.A(pcm_rd_ptr_spi[1]), .B(pcm_wr_sync2_spi[1]), 
         .C(compact_end), .D(n17183), .Z(n23612)) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(597[31:74])
    defparam i12748_3_lut_4_lut.init = 16'haaca;
    LUT4 i2_3_lut_4_lut_adj_174 (.A(mic_warm_half[6]), .B(mic_warm_half[5]), 
         .C(n24475), .D(n35_adj_3251), .Z(n10847)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(813[17:40])
    defparam i2_3_lut_4_lut_adj_174.init = 16'h0100;
    LUT4 i12750_3_lut_4_lut (.A(pcm_rd_ptr_spi[0]), .B(pcm_wr_sync2_spi[0]), 
         .C(compact_end), .D(n17183), .Z(n23614)) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(597[31:74])
    defparam i12750_3_lut_4_lut.init = 16'haaca;
    LUT4 i12744_3_lut_4_lut (.A(pcm_rd_ptr_spi[3]), .B(pcm_wr_sync2_spi[3]), 
         .C(compact_end), .D(n17183), .Z(n23608)) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(597[31:74])
    defparam i12744_3_lut_4_lut.init = 16'haaca;
    LUT4 i1_2_lut_adj_175 (.A(frame_toggle_spi), .B(n21198), .Z(frame_toggle_spi_N_2518)) /* synthesis lut_function=(A (B)+!A !(B)) */ ;
    defparam i1_2_lut_adj_175.init = 16'h9999;
    LUT4 i9744_4_lut (.A(ev_rd_data[49]), .B(ev_in_clear), .C(ev_ch_hi_6), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[49])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9744_4_lut.init = 16'h1222;
    LUT4 i12746_3_lut_4_lut (.A(pcm_rd_ptr_spi[2]), .B(pcm_wr_sync2_spi[2]), 
         .C(compact_end), .D(n17183), .Z(n23610)) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(597[31:74])
    defparam i12746_3_lut_4_lut.init = 16'haaca;
    FD1P3IX build_level_eff_i0_i6 (.D(event_level[6]), .SP(pll_clk_enable_74), 
            .CD(n18052), .CK(pll_clk), .Q(build_level_eff[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_eff_i0_i6.GSR = "DISABLED";
    LUT4 i9743_4_lut (.A(ev_rd_data[50]), .B(ev_in_clear), .C(ev_ch_hi_6), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[50])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9743_4_lut.init = 16'h1222;
    FD1P3IX build_level_eff_i0_i5 (.D(event_level[5]), .SP(pll_clk_enable_74), 
            .CD(n18052), .CK(pll_clk), .Q(build_level_eff[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_eff_i0_i5.GSR = "DISABLED";
    LUT4 i9742_4_lut (.A(ev_rd_data[51]), .B(ev_in_clear), .C(ev_ch_hi_6), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[51])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9742_4_lut.init = 16'h1222;
    LUT4 i14982_2_lut (.A(n21198), .B(spi1_sck_c_enable_159), .Z(spi1_sck_c_enable_160)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14982_2_lut.init = 16'h8888;
    LUT4 i14921_2_lut_3_lut (.A(mic_acc_gate_6__N_2283), .B(mic_acc_busy_N_2302), 
         .C(mic_gate_active), .Z(mic_gate_active_N_2306)) /* synthesis lut_function=(!((B+(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(952[9] 972[12])
    defparam i14921_2_lut_3_lut.init = 16'h0202;
    LUT4 n26981_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[44]), 
         .C(status_hold[45]), .D(n26981), .Z(n26984)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n26981_bdd_4_lut_4_lut.init = 16'hf588;
    LUT4 mic_cfg_width_6__I_0_1528_i8_3_lut (.A(n6_adj_3294), .B(mic_acc_last_N_2675[3]), 
         .C(mic_cfg_width[3]), .Z(n8_adj_3293)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(970[34:73])
    defparam mic_cfg_width_6__I_0_1528_i8_3_lut.init = 16'h8e8e;
    LUT4 ev_run_hold_s5_83__I_0_i20_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_19), .D(ev_run_hold_s5[19]), .Z(us_tx_next[19])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i20_3_lut_4_lut.init = 16'hbf40;
    LUT4 n27029_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[24]), 
         .C(status_hold[25]), .D(n27029), .Z(n27032)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27029_bdd_4_lut_4_lut.init = 16'hf588;
    FD1P3IX build_level_eff_i0_i4 (.D(event_level[4]), .SP(pll_clk_enable_74), 
            .CD(n18052), .CK(pll_clk), .Q(build_level_eff[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_eff_i0_i4.GSR = "DISABLED";
    LUT4 i1_2_lut_adj_176 (.A(stop_toggle_spi), .B(n20429), .Z(stop_toggle_spi_N_2529)) /* synthesis lut_function=(A (B)+!A !(B)) */ ;
    defparam i1_2_lut_adj_176.init = 16'h9999;
    LUT4 i7036_2_lut (.A(spi1_sck_c_enable_161), .B(expected_next_8__N_1406[3]), 
         .Z(n17981)) /* synthesis lut_function=(!((B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i7036_2_lut.init = 16'h2222;
    LUT4 mic_cfg_width_6__I_0_1528_i6_3_lut (.A(n4_adj_3295), .B(mic_acc_last_N_2675[2]), 
         .C(mic_cfg_width[2]), .Z(n6_adj_3294)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(970[34:73])
    defparam mic_cfg_width_6__I_0_1528_i6_3_lut.init = 16'h8e8e;
    FD1P3IX build_level_eff_i0_i3 (.D(event_level[3]), .SP(pll_clk_enable_74), 
            .CD(n18052), .CK(pll_clk), .Q(build_level_eff[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_eff_i0_i3.GSR = "DISABLED";
    FD1P3IX build_level_eff_i0_i2 (.D(event_level[2]), .SP(pll_clk_enable_74), 
            .CD(n18052), .CK(pll_clk), .Q(build_level_eff[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_eff_i0_i2.GSR = "DISABLED";
    CCU2D sub_1616_add_2_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(status_bit_index[3]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .COUT(n24402), .S1(pcm_payload_bit[3]));
    defparam sub_1616_add_2_1.INIT0 = 16'hF000;
    defparam sub_1616_add_2_1.INIT1 = 16'h5555;
    defparam sub_1616_add_2_1.INJECT1_0 = "NO";
    defparam sub_1616_add_2_1.INJECT1_1 = "NO";
    LUT4 i1_2_lut_adj_177 (.A(spi_rgb_captured[0]), .B(spi_rgb_captured[1]), 
         .Z(n16697)) /* synthesis lut_function=(A (B)) */ ;
    defparam i1_2_lut_adj_177.init = 16'h8888;
    FD1P3IX build_level_eff_i0_i1 (.D(event_level[1]), .SP(pll_clk_enable_74), 
            .CD(n18052), .CK(pll_clk), .Q(build_level_eff[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_eff_i0_i1.GSR = "DISABLED";
    FD1P3IX mic_acc_word_i2 (.D(n7025), .SP(pll_clk_enable_522), .CD(n18757), 
            .CK(pll_clk), .Q(mic_acc_word[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_word_i2.GSR = "DISABLED";
    LUT4 spi1_miso_I_28_i49_then_4_lut (.A(status_bit_index[1]), .B(mic_run_state[0]), 
         .C(status_bit_index[0]), .D(mic_run_state[1]), .Z(n27883)) /* synthesis lut_function=(A (B (C+!(D))+!B (C))+!A !(B+(C+!(D)))) */ ;
    defparam spi1_miso_I_28_i49_then_4_lut.init = 16'ha1a8;
    FD1P3IX mic_acc_word_i1 (.D(n7026), .SP(pll_clk_enable_522), .CD(n18757), 
            .CK(pll_clk), .Q(mic_acc_word[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_word_i1.GSR = "DISABLED";
    LUT4 ws2812_toggle_spi_I_0_2_lut (.A(ws2812_toggle_spi), .B(invalid_frame_spi_N_2556), 
         .Z(ws2812_toggle_spi_N_2565)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(558[30] 572[24])
    defparam ws2812_toggle_spi_I_0_2_lut.init = 16'h6666;
    FD1P3IX mic_ram_wr_data_i0_i15 (.D(mic_ram_wr_data_15__N_2316[15]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i15.GSR = "DISABLED";
    LUT4 spi1_miso_I_28_i49_else_4_lut (.A(status_bit_index[1]), .B(mic_run_state[0]), 
         .C(status_bit_index[0]), .D(mic_run_state[1]), .Z(n27882)) /* synthesis lut_function=(!(A ((C+(D))+!B)+!A (B+(C+!(D))))) */ ;
    defparam spi1_miso_I_28_i49_else_4_lut.init = 16'h0108;
    LUT4 n27155_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[48]), 
         .C(status_hold[49]), .D(n27155), .Z(n27158)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27155_bdd_4_lut_4_lut.init = 16'hf588;
    LUT4 i1_2_lut_3_lut_adj_178 (.A(pll_clk_enable_589), .B(mic_run_state_1__N_2410[1]), 
         .C(mic_gate_active_N_2306), .Z(n25441)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i1_2_lut_3_lut_adj_178.init = 16'hfefe;
    LUT4 n26993_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[116]), 
         .C(status_hold[117]), .D(n26993), .Z(n26996)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n26993_bdd_4_lut_4_lut.init = 16'hf588;
    LUT4 i2_3_lut_4_lut_adj_179 (.A(n17225), .B(mod_settle[0]), .C(mod_toggle_sync), 
         .D(mod_toggle_seen), .Z(n21020)) /* synthesis lut_function=(A+!(B (C (D)+!C !(D)))) */ ;
    defparam i2_3_lut_4_lut_adj_179.init = 16'hbffb;
    LUT4 i2_3_lut_4_lut_adj_180 (.A(spi_phase_only_N_2792), .B(fpga_cs_n_c), 
         .C(n17166), .D(spi_channel_page), .Z(n7_adj_3328)) /* synthesis lut_function=(!(A (B+!(C (D)))+!A (B+!(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(75[24:33])
    defparam i2_3_lut_4_lut_adj_180.init = 16'h3010;
    LUT4 n27161_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[112]), 
         .C(status_hold[113]), .D(n27161), .Z(n27164)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27161_bdd_4_lut_4_lut.init = 16'hf588;
    FD1P3IX mic_ram_wr_data_i0_i14 (.D(mic_ram_wr_data_15__N_2316[14]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i14.GSR = "DISABLED";
    CCU2D status_bit_index_8__I_0_1373_3 (.A0(status_bit_index[1]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(status_bit_index[2]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24253), .COUT(n24254), .S0(status_next_index[1]), 
          .S1(status_next_index[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(417[37:60])
    defparam status_bit_index_8__I_0_1373_3.INIT0 = 16'h5aaa;
    defparam status_bit_index_8__I_0_1373_3.INIT1 = 16'h5aaa;
    defparam status_bit_index_8__I_0_1373_3.INJECT1_0 = "NO";
    defparam status_bit_index_8__I_0_1373_3.INJECT1_1 = "NO";
    FD1P3IX mic_ram_wr_data_i0_i13 (.D(mic_ram_wr_data_15__N_2316[13]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i13.GSR = "DISABLED";
    FD1P3IX mic_ram_wr_data_i0_i12 (.D(mic_ram_wr_data_15__N_2316[12]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i12.GSR = "DISABLED";
    LUT4 ev_run_hold_s5_83__I_0_i19_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_18), .D(ev_run_hold_s5[18]), .Z(us_tx_next[18])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i19_3_lut_4_lut.init = 16'hbf40;
    FD1P3IX mic_ram_wr_data_i0_i11 (.D(mic_ram_wr_data_15__N_2316[11]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i11.GSR = "DISABLED";
    LUT4 mic_cfg_width_6__I_0_1528_i4_4_lut (.A(mic_acc_last_N_2675[0]), .B(mic_acc_last_N_2675[1]), 
         .C(mic_cfg_width[1]), .D(mic_cfg_width[0]), .Z(n4_adj_3295)) /* synthesis lut_function=(A (B+!(C))+!A !(B (C (D))+!B (C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(970[34:73])
    defparam mic_cfg_width_6__I_0_1528_i4_4_lut.init = 16'h8ecf;
    LUT4 n27011_bdd_4_lut (.A(n27011), .B(\mic_win_q[2] [7]), .C(\mic_win_i[2] [7]), 
         .D(mic_acc_word[0]), .Z(n27014)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27011_bdd_4_lut.init = 16'haad8;
    LUT4 i13342_2_lut (.A(feed_wr[4]), .B(pll_clk_enable_18), .Z(n23627)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i13342_2_lut.init = 16'h8888;
    LUT4 i1_2_lut_adj_181 (.A(mic_cfg_toggle_spi), .B(n16375), .Z(mic_cfg_toggle_spi_N_2691)) /* synthesis lut_function=(A (B)+!A !(B)) */ ;
    defparam i1_2_lut_adj_181.init = 16'h9999;
    LUT4 i9787_4_lut (.A(ev_rd_data[6]), .B(ev_in_clear), .C(ev_ch_hi_0), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[6])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9787_4_lut.init = 16'h1222;
    CCU2D pcm_wr_ptr_3126_add_4_5 (.A0(pcm_wr_ptr[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_wr_ptr[4]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24279), .COUT(n24280), .S0(n32_adj_3299), 
          .S1(n31_adj_3300));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126_add_4_5.INIT0 = 16'hfaaa;
    defparam pcm_wr_ptr_3126_add_4_5.INIT1 = 16'hfaaa;
    defparam pcm_wr_ptr_3126_add_4_5.INJECT1_0 = "NO";
    defparam pcm_wr_ptr_3126_add_4_5.INJECT1_1 = "NO";
    LUT4 i13343_2_lut (.A(feed_wr[5]), .B(pll_clk_enable_18), .Z(n23625)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i13343_2_lut.init = 16'h8888;
    LUT4 i9741_4_lut (.A(ev_rd_data[52]), .B(ev_in_clear), .C(ev_ch_hi_6), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[52])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9741_4_lut.init = 16'h1222;
    LUT4 mic_acc_word_2__bdd_4_lut_15617 (.A(mic_acc_word[2]), .B(\mic_win_i[3] [7]), 
         .C(\mic_win_q[3] [7]), .D(mic_acc_word[0]), .Z(n27011)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15617.init = 16'he4aa;
    LUT4 i3488_3_lut_4_lut (.A(pcm_rd_ptr_spi[0]), .B(pcm_payload_bit[4]), 
         .C(pcm_payload_bit[5]), .D(pcm_rd_ptr_spi[1]), .Z(n4_adj_3354)) /* synthesis lut_function=(A (B (C+(D))+!B (C (D)))+!A (C (D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(430[18:55])
    defparam i3488_3_lut_4_lut.init = 16'hf880;
    LUT4 i7033_2_lut (.A(pll_clk_enable_510), .B(frame_req_mod), .Z(n17978)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i7033_2_lut.init = 16'h8888;
    LUT4 spi_command_1__bdd_4_lut_16059 (.A(spi_command[1]), .B(spi_command[3]), 
         .C(n25320), .D(spi_command[0]), .Z(n27405)) /* synthesis lut_function=(A (C (D))+!A !(B (D)+!B ((D)+!C))) */ ;
    defparam spi_command_1__bdd_4_lut_16059.init = 16'ha054;
    LUT4 run_addr_s3_8__I_0_i7_3_lut_4_lut (.A(run_addr_s3[6]), .B(rmw_slot[6]), 
         .C(staging_rd_page_N_2729), .D(phase_step_s3), .Z(event_rd_addr[6])) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[33:74])
    defparam run_addr_s3_8__I_0_i7_3_lut_4_lut.init = 16'haaca;
    LUT4 i1_2_lut_3_lut_adj_182 (.A(n32_adj_3246), .B(n27), .C(pcm_decim_count[2]), 
         .Z(n22299)) /* synthesis lut_function=(!(((C)+!B)+!A)) */ ;
    defparam i1_2_lut_3_lut_adj_182.init = 16'h0808;
    LUT4 n27035_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[28]), 
         .C(status_hold[29]), .D(n27035), .Z(n27038)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27035_bdd_4_lut_4_lut.init = 16'hf588;
    L6MUX21 i16329 (.D0(n27908), .D1(n28143), .SD(status_bit_index[2]), 
            .Z(n28144));
    LUT4 i4584_3_lut_3_lut (.A(status_next_index[1]), .B(status_hold[71]), 
         .C(status_hold[69]), .Z(n15520)) /* synthesis lut_function=(A (C)+!A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam i4584_3_lut_3_lut.init = 16'he4e4;
    CCU2D pcm_wr_ptr_3126_add_4_3 (.A0(pcm_wr_ptr[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_wr_ptr[2]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24278), .COUT(n24279), .S0(n34_adj_3297), 
          .S1(n33_adj_3298));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126_add_4_3.INIT0 = 16'hfaaa;
    defparam pcm_wr_ptr_3126_add_4_3.INIT1 = 16'hfaaa;
    defparam pcm_wr_ptr_3126_add_4_3.INJECT1_0 = "NO";
    defparam pcm_wr_ptr_3126_add_4_3.INJECT1_1 = "NO";
    LUT4 n27017_bdd_4_lut (.A(n27017), .B(\mic_win_q[0] [0]), .C(\mic_win_i[0] [0]), 
         .D(mic_acc_word[0]), .Z(n27020)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27017_bdd_4_lut.init = 16'haad8;
    LUT4 run_addr_s3_8__I_0_i6_3_lut_4_lut (.A(run_addr_s3[5]), .B(rmw_slot[5]), 
         .C(staging_rd_page_N_2729), .D(phase_step_s3), .Z(event_rd_addr[5])) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[33:74])
    defparam run_addr_s3_8__I_0_i6_3_lut_4_lut.init = 16'haaca;
    LUT4 n27215_bdd_4_lut_else_3_lut (.A(n14295), .B(n14296), .C(status_bit_index[0]), 
         .Z(n27885)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27215_bdd_4_lut_else_3_lut.init = 16'hacac;
    LUT4 i1_2_lut_4_lut_adj_183 (.A(frame_settle[3]), .B(frame_settle[1]), 
         .C(frame_settle[2]), .D(frame_settle[0]), .Z(ws2812_enable_N_2601)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(665[22:42])
    defparam i1_2_lut_4_lut_adj_183.init = 16'hfffe;
    LUT4 i14919_4_lut (.A(phase_step_s4), .B(link_timeout), .C(stop_event), 
         .D(running), .Z(ev_run_hold_s5_83__N_1649)) /* synthesis lut_function=((B+(C+!(D)))+!A) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(634[13:69])
    defparam i14919_4_lut.init = 16'hfdff;
    LUT4 mic_acc_word_2__bdd_4_lut_15622 (.A(mic_acc_word[2]), .B(\mic_win_i[1] [0]), 
         .C(\mic_win_q[1] [0]), .D(mic_acc_word[0]), .Z(n27017)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15622.init = 16'he4aa;
    LUT4 ev_run_hold_s5_83__I_0_i11_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_10), .D(ev_run_hold_s5[10]), .Z(us_tx_next[10])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i11_3_lut_4_lut.init = 16'hbf40;
    LUT4 i13339_2_lut (.A(feed_wr[2]), .B(pll_clk_enable_18), .Z(n23631)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i13339_2_lut.init = 16'h8888;
    LUT4 i9771_4_lut (.A(ev_rd_data[22]), .B(ev_in_clear), .C(ev_ch_hi_2), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[22])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9771_4_lut.init = 16'h1222;
    LUT4 i13341_2_lut (.A(feed_wr[3]), .B(pll_clk_enable_18), .Z(n23629)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i13341_2_lut.init = 16'h8888;
    LUT4 i14696_2_lut_2_lut (.A(status_next_index[1]), .B(status_hold[74]), 
         .Z(n25775)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam i14696_2_lut_2_lut.init = 16'h4444;
    LUT4 i14469_4_lut (.A(n15337), .B(mic_lo_n_next_6__N_648[5]), .C(mic_lo_n_next_6__N_648[3]), 
         .D(mic_lo_n_next_6__N_648[4]), .Z(n25594)) /* synthesis lut_function=(A (B+(C+(D)))+!A (B+(D))) */ ;
    defparam i14469_4_lut.init = 16'hffec;
    LUT4 spi_byte_count_6__bdd_3_lut_4_lut (.A(spi_command[5]), .B(spi_command[4]), 
         .C(spi_command[0]), .D(n28368), .Z(n17119)) /* synthesis lut_function=(!(A+((C+!(D))+!B))) */ ;
    defparam spi_byte_count_6__bdd_3_lut_4_lut.init = 16'h0400;
    LUT4 i2_3_lut_4_lut_adj_184 (.A(n32_adj_3246), .B(n27), .C(pll_clk_enable_363), 
         .D(pcm_decim_count[2]), .Z(n18958)) /* synthesis lut_function=(!((((D)+!C)+!B)+!A)) */ ;
    defparam i2_3_lut_4_lut_adj_184.init = 16'h0080;
    LUT4 i14984_2_lut_3_lut (.A(pll_clk_enable_589), .B(mic_run_state_1__N_2410[1]), 
         .C(n10989), .Z(n4_adj_3262)) /* synthesis lut_function=(!(A+(B+!(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i14984_2_lut_3_lut.init = 16'h1010;
    LUT4 i1_2_lut_3_lut_adj_185 (.A(n21149), .B(mic_acc_last), .C(mic_acc_state[1]), 
         .Z(n4_adj_3312)) /* synthesis lut_function=(!((B+!(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(994[21:41])
    defparam i1_2_lut_3_lut_adj_185.init = 16'h2020;
    LUT4 i4401_3_lut (.A(mic_lo_n_next_6__N_648[2]), .B(mic_lo_n_next_6__N_648[1]), 
         .C(mic_lo_n_next_6__N_648[0]), .Z(n15337)) /* synthesis lut_function=(A+(B (C))) */ ;
    defparam i4401_3_lut.init = 16'heaea;
    CCU2D status_bit_index_8__I_0_1373_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(status_bit_index[0]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .COUT(n24253), .S1(status_next_index[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(417[37:60])
    defparam status_bit_index_8__I_0_1373_1.INIT0 = 16'hF000;
    defparam status_bit_index_8__I_0_1373_1.INIT1 = 16'h5555;
    defparam status_bit_index_8__I_0_1373_1.INJECT1_0 = "NO";
    defparam status_bit_index_8__I_0_1373_1.INJECT1_1 = "NO";
    LUT4 i9740_4_lut (.A(ev_rd_data[53]), .B(ev_in_clear), .C(ev_ch_hi_6), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[53])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9740_4_lut.init = 16'h1222;
    LUT4 i7120_4_lut_3_lut_then_3_lut (.A(n24475), .B(mic_warm_half[5]), 
         .C(mic_warm_half[6]), .Z(n28577)) /* synthesis lut_function=(!(A+(B+(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam i7120_4_lut_3_lut_then_3_lut.init = 16'h0101;
    LUT4 i2_3_lut_4_lut_adj_186 (.A(n20467), .B(n12_adj_3331), .C(n17128), 
         .D(n21141), .Z(spi1_sck_c_enable_35)) /* synthesis lut_function=(!(A+(((D)+!C)+!B))) */ ;
    defparam i2_3_lut_4_lut_adj_186.init = 16'h0040;
    LUT4 i2_2_lut_4_lut (.A(link_idle[3]), .B(link_idle[0]), .C(link_idle[1]), 
         .D(link_idle[2]), .Z(link_timeout)) /* synthesis lut_function=(A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(384[25:35])
    defparam i2_2_lut_4_lut.init = 16'h8000;
    LUT4 wrap_s2_I_0_1574_2_lut (.A(wrap_s2), .B(swap_pending), .Z(active_bank_N_900)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(616[13:36])
    defparam wrap_s2_I_0_1574_2_lut.init = 16'h8888;
    CCU2D mic_block_count_3130_add_4_17 (.A0(mic_block_count[15]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24252), .S0(n70_adj_3326));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130_add_4_17.INIT0 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_17.INIT1 = 16'h0000;
    defparam mic_block_count_3130_add_4_17.INJECT1_0 = "NO";
    defparam mic_block_count_3130_add_4_17.INJECT1_1 = "NO";
    LUT4 i9786_4_lut (.A(ev_rd_data[7]), .B(ev_in_clear), .C(ev_ch_hi_0), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[7])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9786_4_lut.init = 16'h1222;
    LUT4 i4278_2_lut_3_lut (.A(link_timeout), .B(stop_toggle_sync), .C(stop_toggle_seen), 
         .Z(n10838)) /* synthesis lut_function=(A+!(B (C)+!B !(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i4278_2_lut_3_lut.init = 16'hbebe;
    LUT4 n27179_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[16]), 
         .C(status_hold[17]), .D(n27179), .Z(n26821)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27179_bdd_4_lut_4_lut.init = 16'hf588;
    CCU2D mic_block_count_3130_add_4_15 (.A0(mic_block_count[13]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_block_count[14]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24251), .COUT(n24252), .S0(n72_adj_3324), 
          .S1(n71_adj_3325));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130_add_4_15.INIT0 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_15.INIT1 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_15.INJECT1_0 = "NO";
    defparam mic_block_count_3130_add_4_15.INJECT1_1 = "NO";
    LUT4 i1_2_lut_3_lut_adj_187 (.A(mod_settle[0]), .B(n17225), .C(n21020), 
         .Z(pll_clk_enable_18)) /* synthesis lut_function=(!(A (C)+!A ((C)+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(694[18] 704[12])
    defparam i1_2_lut_3_lut_adj_187.init = 16'h0e0e;
    LUT4 i14541_then_3_lut (.A(pcm_read_count_latched_spi[0]), .B(pcm_read_count_latched_spi[1]), 
         .C(status_bit_index[0]), .Z(n27889)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam i14541_then_3_lut.init = 16'hacac;
    LUT4 i7087_3_lut_4_lut (.A(n21149), .B(mic_acc_last), .C(n5_adj_3316), 
         .D(pll_clk_enable_524), .Z(n18028)) /* synthesis lut_function=(A (B (D)+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(994[21:41])
    defparam i7087_3_lut_4_lut.init = 16'hfd00;
    LUT4 n27023_bdd_4_lut (.A(n27023), .B(\mic_win_q[2] [0]), .C(\mic_win_i[2] [0]), 
         .D(mic_acc_word[0]), .Z(n27026)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27023_bdd_4_lut.init = 16'haad8;
    LUT4 i15017_2_lut_3_lut (.A(pll_clk_enable_74), .B(staging_rd_page_N_2729), 
         .C(phase_step_s3), .Z(n18052)) /* synthesis lut_function=(A ((C)+!B)) */ ;
    defparam i15017_2_lut_3_lut.init = 16'ha2a2;
    LUT4 n27185_bdd_4_lut_15996_4_lut (.A(status_next_index[1]), .B(status_hold[52]), 
         .C(status_hold[53]), .D(n27185), .Z(n27188)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27185_bdd_4_lut_15996_4_lut.init = 16'hf588;
    LUT4 i9785_4_lut (.A(ev_rd_data[8]), .B(ev_in_clear), .C(ev_ch_hi_1), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[8])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9785_4_lut.init = 16'h1222;
    LUT4 ws2812_toggle_sync_I_0_2_lut (.A(ws2812_toggle_sync), .B(ws2812_toggle_seen), 
         .Z(ws2812_settle_3__N_1717)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(706[13:53])
    defparam ws2812_toggle_sync_I_0_2_lut.init = 16'h6666;
    LUT4 i1_3_lut_4_lut (.A(mic_cfg_settle[0]), .B(n17), .C(mic_cfg_toggle_seen), 
         .D(mic_cfg_toggle_sync), .Z(pll_clk_enable_589)) /* synthesis lut_function=(!((B+!(C (D)+!C !(D)))+!A)) */ ;
    defparam i1_3_lut_4_lut.init = 16'h2002;
    LUT4 mic_acc_word_2__bdd_4_lut_15642 (.A(mic_acc_word[2]), .B(\mic_win_i[3] [0]), 
         .C(\mic_win_q[3] [0]), .D(mic_acc_word[0]), .Z(n27023)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15642.init = 16'he4aa;
    LUT4 i14541_else_3_lut (.A(pcm_read_count_latched_spi[3]), .B(pcm_read_count_latched_spi[2]), 
         .C(status_bit_index[0]), .Z(n27888)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14541_else_3_lut.init = 16'hcaca;
    LUT4 i1_2_lut_3_lut_4_lut_adj_188 (.A(mic_warm), .B(n10868), .C(mic_run_state_1__N_2410[1]), 
         .D(n28566), .Z(pll_clk_enable_577)) /* synthesis lut_function=(A (C+(D))+!A (B (C+(D)))) */ ;
    defparam i1_2_lut_3_lut_4_lut_adj_188.init = 16'heee0;
    FD1P3IX mic_ram_wr_data_i0_i10 (.D(mic_ram_wr_data_15__N_2316[10]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i10.GSR = "DISABLED";
    LUT4 cs_rise_I_0_2_lut (.A(cs_sync_d), .B(cs_sync), .Z(cs_rise)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(390[20:41])
    defparam cs_rise_I_0_2_lut.init = 16'h4444;
    LUT4 n27239_bdd_4_lut (.A(n27239), .B(n27188), .C(n27158), .D(status_next_bit_N_2770[3]), 
         .Z(n26588)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27239_bdd_4_lut.init = 16'haad8;
    LUT4 i9784_4_lut (.A(ev_rd_data[9]), .B(ev_in_clear), .C(ev_ch_hi_1), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[9])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9784_4_lut.init = 16'h1222;
    CCU2D mic_block_count_3130_add_4_13 (.A0(mic_block_count[11]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_block_count[12]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24250), .COUT(n24251), .S0(n74_adj_3322), 
          .S1(n73_adj_3323));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130_add_4_13.INIT0 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_13.INIT1 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_13.INJECT1_0 = "NO";
    defparam mic_block_count_3130_add_4_13.INJECT1_1 = "NO";
    LUT4 i6721_4_lut (.A(rgb_values_complete_spi), .B(accepted_update_flags_spi[1]), 
         .C(n10824), .D(n17044), .Z(ws2812_enable_N_2588)) /* synthesis lut_function=(A (B (C+(D))+!B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(720[17:115])
    defparam i6721_4_lut.init = 16'ha8a0;
    LUT4 i1_2_lut_3_lut_adj_189 (.A(spi_bit_count[0]), .B(spi_bit_count[2]), 
         .C(spi_bit_count[1]), .Z(spi_bit_count_2__N_1425)) /* synthesis lut_function=(A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(576[34:54])
    defparam i1_2_lut_3_lut_adj_189.init = 16'h8080;
    LUT4 i14544_then_3_lut (.A(mic_ram_rd_data[4]), .B(mic_ram_rd_data[5]), 
         .C(status_bit_index[0]), .Z(n27892)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam i14544_then_3_lut.init = 16'hacac;
    LUT4 i14544_else_3_lut (.A(mic_ram_rd_data[7]), .B(mic_ram_rd_data[6]), 
         .C(status_bit_index[0]), .Z(n27891)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14544_else_3_lut.init = 16'hcaca;
    LUT4 i11347_4_lut (.A(n17232), .B(mic_clk_c), .C(mic_warm), .D(n35_adj_3251), 
         .Z(mic_clk_N_2474)) /* synthesis lut_function=(!(A (B+((D)+!C))+!A (B (C)+!B (C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(198[17:25])
    defparam i11347_4_lut.init = 16'h0535;
    LUT4 i14973_4_lut (.A(n13601), .B(staging_rd_page_N_2729), .C(n15319), 
         .D(n10097), .Z(pll_clk_enable_267)) /* synthesis lut_function=(!(A+(B+(C+(D))))) */ ;
    defparam i14973_4_lut.init = 16'h0001;
    LUT4 i7028_2_lut (.A(pll_clk_enable_589), .B(mic_cfg_gap_w[16]), .Z(n17960)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i7028_2_lut.init = 16'h8888;
    LUT4 n27191_bdd_4_lut_16075_4_lut (.A(status_next_index[1]), .B(status_hold[20]), 
         .C(status_hold[21]), .D(n27191), .Z(n26825)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27191_bdd_4_lut_16075_4_lut.init = 16'hf588;
    LUT4 mux_679_i2_3_lut_4_lut (.A(pending_sequence[1]), .B(accepted_sequence_spi[1]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[1])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i2_3_lut_4_lut.init = 16'hacaa;
    LUT4 i14706_2_lut (.A(n24603), .B(spi_byte_count[6]), .Z(n25724)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14706_2_lut.init = 16'h8888;
    LUT4 i9739_4_lut (.A(ev_rd_data[54]), .B(ev_in_clear), .C(ev_ch_hi_6), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[54])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9739_4_lut.init = 16'h1222;
    LUT4 i14547_then_3_lut (.A(mic_ram_rd_data[0]), .B(mic_ram_rd_data[1]), 
         .C(status_bit_index[0]), .Z(n27895)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam i14547_then_3_lut.init = 16'hacac;
    LUT4 i3426_2_lut (.A(link_idle[1]), .B(link_idle[0]), .Z(n3219)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(646[26:42])
    defparam i3426_2_lut.init = 16'h6666;
    LUT4 i9738_4_lut (.A(ev_rd_data[55]), .B(ev_in_clear), .C(ev_ch_hi_6), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[55])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9738_4_lut.init = 16'h1222;
    LUT4 i10233_4_lut (.A(spi_byte_count[6]), .B(spi_byte_count[5]), .C(spi_byte_count[2]), 
         .D(n20467), .Z(n29)) /* synthesis lut_function=(!(A+(B (C+(D))))) */ ;
    defparam i10233_4_lut.init = 16'h1115;
    LUT4 mic_run_state_1__N_2410_1__bdd_3_lut_4_lut (.A(mic_run_state_1__N_2410[1]), 
         .B(mic_warm), .C(mic_ultrasonic), .D(n27826), .Z(pll_clk_enable_169)) /* synthesis lut_function=(A+(B (D)+!B (C (D)))) */ ;
    defparam mic_run_state_1__N_2410_1__bdd_3_lut_4_lut.init = 16'hfeaa;
    LUT4 i14547_else_3_lut (.A(mic_ram_rd_data[3]), .B(mic_ram_rd_data[2]), 
         .C(status_bit_index[0]), .Z(n27894)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14547_else_3_lut.init = 16'hcaca;
    LUT4 n20469_bdd_3_lut_4_lut (.A(n9), .B(n17198), .C(n12_adj_3341), 
         .D(spi_byte_count[5]), .Z(n27797)) /* synthesis lut_function=(A+(B+(C+!(D)))) */ ;
    defparam n20469_bdd_3_lut_4_lut.init = 16'hfeff;
    LUT4 n25616_bdd_2_lut_4_lut (.A(mic_phase[0]), .B(mic_phase[1]), .C(mic_phase[2]), 
         .D(mic_ultrasonic), .Z(n27795)) /* synthesis lut_function=(!(A (D)+!A (B (D)+!B (C (D))))) */ ;
    defparam n25616_bdd_2_lut_4_lut.init = 16'h01ff;
    LUT4 i1_4_lut_adj_190 (.A(ws2812_frame_done), .B(ws2812_enable_N_2588), 
         .C(ws2812_frames_left[1]), .D(ws2812_frames_left[0]), .Z(pll_clk_enable_22)) /* synthesis lut_function=(A (B+!(C+!(D)))+!A (B)) */ ;
    defparam i1_4_lut_adj_190.init = 16'hcecc;
    LUT4 i13234_2_lut_3_lut_4_lut (.A(mic_sample_count[1]), .B(n18965), 
         .C(mic_sample_count[0]), .D(mic_sample_count[2]), .Z(n23_adj_3241)) /* synthesis lut_function=(A (B (D)+!B !(C (D)+!C !(D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(869[37:60])
    defparam i13234_2_lut_3_lut_4_lut.init = 16'hdf20;
    LUT4 i1_3_lut_adj_191 (.A(mic_warm), .B(mic_phase[1]), .C(mic_phase[0]), 
         .Z(n25157)) /* synthesis lut_function=(!(A+(B (C)+!B !(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(201[17:26])
    defparam i1_3_lut_adj_191.init = 16'h1414;
    LUT4 i3189_2_lut_3_lut (.A(feed_pop), .B(pll_clk_enable_18), .C(n10838), 
         .Z(pll_clk_enable_129)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i3189_2_lut_3_lut.init = 16'hfefe;
    LUT4 ev_run_hold_s5_83__I_0_i10_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_9), .D(ev_run_hold_s5[9]), .Z(us_tx_next[9])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i10_3_lut_4_lut.init = 16'hbf40;
    LUT4 i3187_2_lut (.A(ws2812_enable_N_2588), .B(n13789), .Z(pll_clk_enable_290)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i3187_2_lut.init = 16'heeee;
    LUT4 spi_extension_length_5__bdd_3_lut_16580 (.A(spi_extension_length[5]), 
         .B(spi_command[4]), .C(n28023), .Z(n17020)) /* synthesis lut_function=(A+((C)+!B)) */ ;
    defparam spi_extension_length_5__bdd_3_lut_16580.init = 16'hfbfb;
    LUT4 i1_2_lut_adj_192 (.A(ev_fall_N_2693), .B(staging_rd_page_N_2728), 
         .Z(pll_clk_enable_25)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(312[35] 313[54])
    defparam i1_2_lut_adj_192.init = 16'heeee;
    LUT4 i9737_4_lut (.A(ev_rd_data[56]), .B(ev_in_clear), .C(ev_ch_hi_7), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[56])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9737_4_lut.init = 16'h1222;
    LUT4 i14381_2_lut (.A(mic_phase[0]), .B(mic_phase[1]), .Z(n25388)) /* synthesis lut_function=(A (B)) */ ;
    defparam i14381_2_lut.init = 16'h8888;
    LUT4 n27209_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[56]), 
         .C(status_hold[57]), .D(n27209), .Z(n27212)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27209_bdd_4_lut_4_lut.init = 16'hf588;
    LUT4 i14773_4_lut (.A(n24603), .B(spi_rgb_start[7]), .C(spi_byte_count[3]), 
         .D(n25407), .Z(n25748)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i14773_4_lut.init = 16'h8000;
    LUT4 i1_2_lut_4_lut_adj_193 (.A(mic_warm), .B(n10847), .C(mic_phase[0]), 
         .D(n22321), .Z(n60)) /* synthesis lut_function=(A (B+(C+(D)))+!A (C+(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(198[17:25])
    defparam i1_2_lut_4_lut_adj_193.init = 16'hfff8;
    LUT4 i14976_2_lut_3_lut_4_lut (.A(invalid_frame_spi_N_2556), .B(n20429), 
         .C(n21198), .D(spi1_sck_c_enable_159), .Z(spi1_sck_c_enable_163)) /* synthesis lut_function=(!(A+!(B (C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14976_2_lut_3_lut_4_lut.init = 16'h4000;
    LUT4 n27227_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[60]), 
         .C(status_hold[61]), .D(n27227), .Z(n27230)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27227_bdd_4_lut_4_lut.init = 16'hf588;
    LUT4 i2_3_lut_adj_194 (.A(n10868), .B(mic_ultrasonic), .C(mic_warm), 
         .Z(pll_clk_enable_335)) /* synthesis lut_function=(!(A+((C)+!B))) */ ;
    defparam i2_3_lut_adj_194.init = 16'h0404;
    LUT4 i3399_2_lut_3_lut (.A(n18950), .B(pcm_fifo_N_2617[5]), .C(pcm_wr_ptr[4]), 
         .Z(n14324)) /* synthesis lut_function=(!((B+(C))+!A)) */ ;
    defparam i3399_2_lut_3_lut.init = 16'h0202;
    LUT4 i14579_3_lut (.A(n25677), .B(n27893), .C(status_bit_index[3]), 
         .Z(n25706)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14579_3_lut.init = 16'hcaca;
    LUT4 n27197_bdd_4_lut_16019_else_3_lut (.A(n14293), .B(n14294), .C(status_bit_index[0]), 
         .Z(n27897)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27197_bdd_4_lut_16019_else_3_lut.init = 16'hacac;
    LUT4 spi_extension_length_5__bdd_4_lut_16577 (.A(spi_extension_length[0]), 
         .B(spi_command[2]), .C(spi_command[5]), .D(n28022), .Z(n28023)) /* synthesis lut_function=(A+((C+(D))+!B)) */ ;
    defparam spi_extension_length_5__bdd_4_lut_16577.init = 16'hfffb;
    LUT4 i1_4_lut_adj_195 (.A(mic_warm), .B(n17488), .C(n18965), .D(n10868), 
         .Z(pll_clk_enable_585)) /* synthesis lut_function=(A (B)+!A (B (C+!(D)))) */ ;
    defparam i1_4_lut_adj_195.init = 16'hc8cc;
    LUT4 i14578_3_lut (.A(n25665), .B(n27896), .C(status_bit_index[3]), 
         .Z(n25705)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14578_3_lut.init = 16'hcaca;
    LUT4 status_next_bit_N_2770_2__bdd_4_lut_4_lut (.A(status_next_index[2]), 
         .B(n27212), .C(n27230), .D(status_next_index[3]), .Z(n27239)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;
    defparam status_next_bit_N_2770_2__bdd_4_lut_4_lut.init = 16'h55d8;
    FD1P3IX mic_ram_wr_data_i0_i9 (.D(mic_ram_wr_data_15__N_2316[9]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i9.GSR = "DISABLED";
    FD1P3IX mic_ram_wr_data_i0_i8 (.D(mic_ram_wr_data_15__N_2316[8]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i8.GSR = "DISABLED";
    FD1P3IX mic_ram_wr_data_i0_i7 (.D(mic_ram_wr_data_15__N_2316[7]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i7.GSR = "DISABLED";
    FD1P3IX mic_ram_wr_data_i0_i6 (.D(mic_ram_wr_data_15__N_2316[6]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i6.GSR = "DISABLED";
    LUT4 i1_2_lut_adj_196 (.A(pll_clk_enable_18), .B(n10838), .Z(n13791)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(791[18] 804[12])
    defparam i1_2_lut_adj_196.init = 16'heeee;
    LUT4 i1_2_lut_adj_197 (.A(spi_byte_count[8]), .B(spi_rgb_start[7]), 
         .Z(n4)) /* synthesis lut_function=(A+!(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i1_2_lut_adj_197.init = 16'hbbbb;
    FD1P3IX mic_ram_wr_data_i0_i5 (.D(mic_ram_wr_data_15__N_2316[5]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i5.GSR = "DISABLED";
    LUT4 i4682_4_lut (.A(ev_sum[3]), .B(staging_q[3]), .C(staging_rd_page_N_2728), 
         .D(ev_in_clear), .Z(n15618)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i4682_4_lut.init = 16'hcac0;
    LUT4 i4_4_lut_adj_198 (.A(mic_sample_count[0]), .B(mic_sample_count[2]), 
         .C(mic_sample_count[1]), .D(n6_adj_3222), .Z(pll_clk_enable_426)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i4_4_lut_adj_198.init = 16'h8000;
    LUT4 i1_2_lut_adj_199 (.A(mic_sample_count[3]), .B(pll_clk_enable_363), 
         .Z(n6_adj_3222)) /* synthesis lut_function=(A (B)) */ ;
    defparam i1_2_lut_adj_199.init = 16'h8888;
    LUT4 i1_2_lut_3_lut_4_lut_adj_200 (.A(spi_command[5]), .B(spi_command[4]), 
         .C(spi_command[6]), .D(spi_command[7]), .Z(n14_adj_3313)) /* synthesis lut_function=(A+((C+(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(164[38:60])
    defparam i1_2_lut_3_lut_4_lut_adj_200.init = 16'hfffb;
    LUT4 i10146_4_lut_then_4_lut (.A(build_idle_N_2724), .B(staging_rd_page_N_2729), 
         .C(swap_pending), .D(phase_step_s3), .Z(n27901)) /* synthesis lut_function=(!(A (B (D)+!B (C))+!A ((D)+!B))) */ ;
    defparam i10146_4_lut_then_4_lut.init = 16'h02ce;
    LUT4 i1_2_lut_4_lut_adj_201 (.A(mic_phase[3]), .B(mic_phase[0]), .C(n109), 
         .D(mic_warm), .Z(n86)) /* synthesis lut_function=(!((B+((D)+!C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_4_lut_adj_201.init = 16'h0020;
    LUT4 i14940_2_lut_3_lut (.A(spi_command[0]), .B(spi_command[1]), .C(n17198), 
         .Z(spi_audio_read_cmd)) /* synthesis lut_function=(!(A+((C)+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(164[38:60])
    defparam i14940_2_lut_3_lut.init = 16'h0404;
    LUT4 i14397_3_lut_4_lut (.A(compact_end), .B(spi_audio_read_cmd), .C(n9_adj_3314), 
         .D(n17181), .Z(spi1_sck_c_enable_153)) /* synthesis lut_function=(A (B+!(C+(D)))) */ ;
    defparam i14397_3_lut_4_lut.init = 16'h888a;
    LUT4 i6940_4_lut (.A(mic_cfg_start[0]), .B(n6879), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17885)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6940_4_lut.init = 16'hcac0;
    LUT4 i1_2_lut_3_lut_adj_202 (.A(n32_adj_3246), .B(mic_warm), .C(mic_ultrasonic), 
         .Z(n6_adj_3348)) /* synthesis lut_function=(A (B+(C))) */ ;
    defparam i1_2_lut_3_lut_adj_202.init = 16'ha8a8;
    LUT4 i9783_4_lut (.A(ev_rd_data[10]), .B(ev_in_clear), .C(ev_ch_hi_1), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[10])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9783_4_lut.init = 16'h1222;
    LUT4 n27251_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[32]), 
         .C(status_hold[33]), .D(n27251), .Z(n26897)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27251_bdd_4_lut_4_lut.init = 16'hf588;
    LUT4 n1_bdd_4_lut (.A(n10975), .B(mic_gate_active), .C(mic_acc_state[1]), 
         .D(n10989), .Z(n27762)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A !((D)+!B)) */ ;
    defparam n1_bdd_4_lut.init = 16'ha0cc;
    LUT4 i4796_2_lut_3_lut (.A(mod_toggle_sync), .B(mod_toggle_seen), .C(n10838), 
         .Z(n15732)) /* synthesis lut_function=(A ((C)+!B)+!A (B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i4796_2_lut_3_lut.init = 16'hf6f6;
    LUT4 i3400_2_lut_3_lut (.A(n18950), .B(pcm_fifo_N_2617[5]), .C(pcm_wr_ptr[4]), 
         .Z(n14325)) /* synthesis lut_function=(!((B+!(C))+!A)) */ ;
    defparam i3400_2_lut_3_lut.init = 16'h2020;
    LUT4 ev_run_hold_s5_83__I_0_i18_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_17), .D(ev_run_hold_s5[17]), .Z(us_tx_next[17])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i18_3_lut_4_lut.init = 16'hbf40;
    FD1P3IX mic_ram_wr_data_i0_i4 (.D(mic_ram_wr_data_15__N_2316[4]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i4.GSR = "DISABLED";
    LUT4 spi_version_5__bdd_4_lut_16563 (.A(spi_version[5]), .B(spi_version[4]), 
         .C(n12), .D(n27407), .Z(n27408)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;
    defparam spi_version_5__bdd_4_lut_16563.init = 16'h0100;
    LUT4 i1_3_lut_4_lut_adj_203 (.A(n20467), .B(n12_adj_3331), .C(n13_adj_3225), 
         .D(n17194), .Z(n13657)) /* synthesis lut_function=(A+(((D)+!C)+!B)) */ ;
    defparam i1_3_lut_4_lut_adj_203.init = 16'hffbf;
    CCU2D pcm_wr_ptr_3126_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_fifo_N_2617[5]), .B1(pcm_wr_ptr[0]), .C1(GND_net), 
          .D1(GND_net), .COUT(n24278), .S1(n35_adj_3296));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(860[39:56])
    defparam pcm_wr_ptr_3126_add_4_1.INIT0 = 16'hF000;
    defparam pcm_wr_ptr_3126_add_4_1.INIT1 = 16'ha999;
    defparam pcm_wr_ptr_3126_add_4_1.INJECT1_0 = "NO";
    defparam pcm_wr_ptr_3126_add_4_1.INJECT1_1 = "NO";
    FD1P3IX mic_ram_wr_data_i0_i3 (.D(mic_ram_wr_data_15__N_2316[3]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i3.GSR = "DISABLED";
    LUT4 i9782_4_lut (.A(ev_rd_data[11]), .B(ev_in_clear), .C(ev_ch_hi_1), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[11])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9782_4_lut.init = 16'h1222;
    LUT4 i3_2_lut_3_lut (.A(mic_window_count[3]), .B(mic_window_count[0]), 
         .C(n6_adj_3227), .Z(n17018)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i3_2_lut_3_lut.init = 16'hfefe;
    LUT4 i9837_3_lut (.A(frame_settle[1]), .B(n7), .C(frame_settle[0]), 
         .Z(n3425)) /* synthesis lut_function=(A (B (C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(669[13] 680[16])
    defparam i9837_3_lut.init = 16'h8484;
    FD1P3IX mic_ram_wr_data_i0_i2 (.D(mic_ram_wr_data_15__N_2316[2]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i2.GSR = "DISABLED";
    LUT4 i1_3_lut_adj_204 (.A(spi_bit_count_2__N_1425), .B(n12_adj_3341), 
         .C(n16_adj_3349), .Z(n17106)) /* synthesis lut_function=(A (B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(574[22] 577[16])
    defparam i1_3_lut_adj_204.init = 16'ha8a8;
    LUT4 i14770_2_lut (.A(mic_run_state[1]), .B(mic_run_state[0]), .Z(n25762)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(438[69:94])
    defparam i14770_2_lut.init = 16'heeee;
    FD1P3IX mic_ram_wr_data_i0_i1 (.D(mic_ram_wr_data_15__N_2316[1]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i1.GSR = "DISABLED";
    LUT4 i13241_3_lut_4_lut (.A(mic_sample_count[1]), .B(n24121), .C(mic_sample_count[2]), 
         .D(mic_sample_count[3]), .Z(n22)) /* synthesis lut_function=(!(A (B (C (D)+!C !(D))+!B !(D))+!A !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(869[37:60])
    defparam i13241_3_lut_4_lut.init = 16'h7f80;
    LUT4 i9770_4_lut (.A(ev_rd_data[23]), .B(ev_in_clear), .C(ev_ch_hi_2), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[23])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9770_4_lut.init = 16'h1222;
    LUT4 i1_2_lut_adj_205 (.A(mic_cfg_settle[0]), .B(n17), .Z(mic_cfg_settle_3__N_2142[0])) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_adj_205.init = 16'h4444;
    FD1S3AX spi_rx_shift_i7 (.D(spi_rx_shift[5]), .CK(spi1_sck_c), .Q(spi_rx_shift[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_rx_shift_i7.GSR = "ENABLED";
    LUT4 i9736_4_lut (.A(ev_rd_data[57]), .B(ev_in_clear), .C(ev_ch_hi_7), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[57])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9736_4_lut.init = 16'h1222;
    LUT4 i9494_3_lut (.A(mic_cfg_hold_spi[40]), .B(n17016), .C(mic_cfg_hold_spi[46]), 
         .Z(mic_cfg_width_w[0])) /* synthesis lut_function=(!(A (B (C))+!A (B+(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(278[35] 279[104])
    defparam i9494_3_lut.init = 16'h2b2b;
    LUT4 ev_run_hold_s5_83__I_0_i9_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_8), .D(ev_run_hold_s5[8]), .Z(us_tx_next[8])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i9_3_lut_4_lut.init = 16'hbf40;
    LUT4 i14964_4_lut (.A(n16_adj_3349), .B(spi_bit_count_2__N_1425), .C(n17206), 
         .D(spi_byte_count[0]), .Z(spi1_sck_c_enable_171)) /* synthesis lut_function=(!(A+((C+(D))+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(477[21:44])
    defparam i14964_4_lut.init = 16'h0004;
    LUT4 i14359_4_lut (.A(spi_byte_count[7]), .B(spi_byte_count[5]), .C(spi_expected_last[7]), 
         .D(spi_expected_last[5]), .Z(n25482)) /* synthesis lut_function=(!(A (B (C (D))+!B !((D)+!C))+!A !(B (C+!(D))+!B (C+(D))))) */ ;
    defparam i14359_4_lut.init = 16'h7bde;
    LUT4 i2_2_lut_4_lut_adj_206 (.A(n13597), .B(mic_acc_state[2]), .C(n27586), 
         .D(n4_adj_3262), .Z(pll_clk_enable_523)) /* synthesis lut_function=(!(A (D)+!A !(B+(C+!(D))))) */ ;
    defparam i2_2_lut_4_lut_adj_206.init = 16'h54ff;
    PFUMX i16088 (.BLUT(n27751), .ALUT(mic_acc_last_N_2674), .C0(mic_gate_active), 
          .Z(mic_acc_last_N_2673));
    LUT4 ev_run_hold_s5_83__I_0_i8_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_7), .D(ev_run_hold_s5[7]), .Z(us_tx_next[7])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i8_3_lut_4_lut.init = 16'hbf40;
    FD1P3IX mic_acc_state_i2 (.D(mic_acc_last), .SP(pll_clk_enable_77), 
            .CD(n27865), .CK(pll_clk), .Q(mic_acc_state[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_state_i2.GSR = "DISABLED";
    FD1S3AX spi_rx_shift_i6 (.D(spi_rx_shift[4]), .CK(spi1_sck_c), .Q(spi_rx_shift[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_rx_shift_i6.GSR = "ENABLED";
    FD1S3AX spi_rx_shift_i5 (.D(spi_rx_shift[3]), .CK(spi1_sck_c), .Q(spi_rx_shift[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_rx_shift_i5.GSR = "ENABLED";
    FD1S3AX spi_rx_shift_i4 (.D(spi_rx_shift[2]), .CK(spi1_sck_c), .Q(spi_rx_shift[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_rx_shift_i4.GSR = "ENABLED";
    FD1S3AX spi_rx_shift_i3 (.D(spi_rx_shift[1]), .CK(spi1_sck_c), .Q(spi_rx_shift[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_rx_shift_i3.GSR = "ENABLED";
    FD1S3AX spi_rx_shift_i2 (.D(spi_rx_shift[0]), .CK(spi1_sck_c), .Q(spi_rx_shift[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_rx_shift_i2.GSR = "ENABLED";
    LUT4 i14995_3_lut_4_lut (.A(spi_byte_count[0]), .B(spi_byte_count[1]), 
         .C(n8), .D(spi_byte_count[2]), .Z(spi1_sck_c_enable_85)) /* synthesis lut_function=(!(A+(B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(458[57:94])
    defparam i14995_3_lut_4_lut.init = 16'h1000;
    LUT4 spi_command_7__I_0_1484_i9_2_lut (.A(spi_command[0]), .B(spi_command[1]), 
         .Z(n9)) /* synthesis lut_function=(A+!(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(164[38:60])
    defparam spi_command_7__I_0_1484_i9_2_lut.init = 16'hbbbb;
    FD1P3AX mic_cfg_toggle_seen_1334 (.D(mic_cfg_toggle_sync), .SP(mic_cfg_settle_3__N_2146), 
            .CK(pll_clk), .Q(mic_cfg_toggle_seen)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_toggle_seen_1334.GSR = "DISABLED";
    LUT4 n27263_bdd_4_lut_15977_4_lut (.A(status_next_index[1]), .B(status_hold[36]), 
         .C(status_hold[37]), .D(n27263), .Z(n26901)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27263_bdd_4_lut_15977_4_lut.init = 16'hf588;
    LUT4 i5_3_lut (.A(mic_cfg_hold_spi[43]), .B(n10_adj_3345), .C(mic_cfg_hold_spi[45]), 
         .Z(n17016)) /* synthesis lut_function=(A+(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(278[35:68])
    defparam i5_3_lut.init = 16'hfefe;
    LUT4 i4_4_lut_adj_207 (.A(mic_cfg_hold_spi[44]), .B(mic_cfg_hold_spi[42]), 
         .C(mic_cfg_hold_spi[40]), .D(mic_cfg_hold_spi[41]), .Z(n10_adj_3345)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(278[35:68])
    defparam i4_4_lut_adj_207.init = 16'hfffe;
    LUT4 i1_2_lut_4_lut_adj_208 (.A(frame_settle[3]), .B(frame_settle[1]), 
         .C(frame_settle[2]), .D(frame_settle[0]), .Z(n7)) /* synthesis lut_function=(A+(B+(C+!(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(665[22:42])
    defparam i1_2_lut_4_lut_adj_208.init = 16'hfeff;
    LUT4 n27257_bdd_4_lut (.A(n27257), .B(\mic_win_q[2] [3]), .C(\mic_win_i[2] [3]), 
         .D(mic_acc_word[0]), .Z(n27260)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27257_bdd_4_lut.init = 16'haad8;
    CCU2D add_561_7 (.A0(n23606), .B0(compact_end), .C0(pcm_read_count_latched_spi[4]), 
          .D0(n17183), .A1(GND_net), .B1(audio_reset_end), .C1(pcm_wr_sync2_spi[5]), 
          .D1(pcm_rd_ptr_spi[5]), .CIN(n24276), .S0(pcm_rd_ptr_spi_5__N_1626[4]), 
          .S1(pcm_rd_ptr_spi_5__N_1626[5]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(597[31:74])
    defparam add_561_7.INIT0 = 16'h5a9a;
    defparam add_561_7.INIT1 = 16'h596a;
    defparam add_561_7.INJECT1_0 = "NO";
    defparam add_561_7.INJECT1_1 = "NO";
    LUT4 mic_acc_word_2__bdd_4_lut_15823 (.A(mic_acc_word[2]), .B(\mic_win_i[3] [3]), 
         .C(\mic_win_q[3] [3]), .D(mic_acc_word[0]), .Z(n27257)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15823.init = 16'he4aa;
    CCU2D add_2539_9 (.A0(\mic_acc_i[0] [6]), .B0(n71_adj_3239), .C0(n4541), 
          .D0(GND_net), .A1(\mic_acc_i[0] [7]), .B1(n71_adj_3239), .C1(n4541), 
          .D1(GND_net), .CIN(n24400), .S0(n5711), .S1(n5710));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2539_9.INIT0 = 16'hd212;
    defparam add_2539_9.INIT1 = 16'hd212;
    defparam add_2539_9.INJECT1_0 = "NO";
    defparam add_2539_9.INJECT1_1 = "NO";
    CCU2D add_2539_7 (.A0(\mic_acc_i[0] [4]), .B0(n71_adj_3239), .C0(n4541), 
          .D0(GND_net), .A1(\mic_acc_i[0] [5]), .B1(n71_adj_3239), .C1(n4541), 
          .D1(GND_net), .CIN(n24399), .COUT(n24400), .S0(n5713), .S1(n5712));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2539_7.INIT0 = 16'hd212;
    defparam add_2539_7.INIT1 = 16'hd212;
    defparam add_2539_7.INJECT1_0 = "NO";
    defparam add_2539_7.INJECT1_1 = "NO";
    LUT4 i1_3_lut_4_lut_adj_209 (.A(n10_adj_3228), .B(n13_adj_3310), .C(spi_command[1]), 
         .D(spi_command[0]), .Z(n25404)) /* synthesis lut_function=(!((B+((D)+!C))+!A)) */ ;
    defparam i1_3_lut_4_lut_adj_209.init = 16'h0020;
    LUT4 i6720_2_lut_4_lut (.A(frame_settle[3]), .B(frame_settle[1]), .C(frame_settle[2]), 
         .D(frame_settle[0]), .Z(n17662)) /* synthesis lut_function=(!(A (D)+!A (B (D)+!B ((D)+!C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(665[22:42])
    defparam i6720_2_lut_4_lut.init = 16'h00fe;
    LUT4 i1_2_lut_adj_210 (.A(ws2812_enable_N_2606), .B(ws2812_settle_3__N_1717), 
         .Z(pll_clk_enable_234)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i1_2_lut_adj_210.init = 16'heeee;
    FD1P3IX mic_gate_fill_i6 (.D(mic_acc_last_N_2675[6]), .SP(pll_clk_enable_524), 
            .CD(n18028), .CK(pll_clk), .Q(mic_gate_fill[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_fill_i6.GSR = "DISABLED";
    LUT4 ev_run_hold_s5_83__I_0_i7_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_6), .D(ev_run_hold_s5[6]), .Z(us_tx_next[6])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i7_3_lut_4_lut.init = 16'hbf40;
    FD1P3AX stop_toggle_seen_1308 (.D(stop_toggle_sync), .SP(stop_event), 
            .CK(pll_clk), .Q(stop_toggle_seen)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam stop_toggle_seen_1308.GSR = "DISABLED";
    LUT4 n27287_bdd_4_lut_4_lut (.A(status_next_index[1]), .B(status_hold[40]), 
         .C(status_hold[41]), .D(n27287), .Z(n26905)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27287_bdd_4_lut_4_lut.init = 16'hf588;
    CCU2D add_2539_5 (.A0(\mic_acc_i[0] [2]), .B0(n71_adj_3239), .C0(n4541), 
          .D0(GND_net), .A1(\mic_acc_i[0] [3]), .B1(n71_adj_3239), .C1(n4541), 
          .D1(GND_net), .CIN(n24398), .COUT(n24399), .S0(n5715), .S1(n5714));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2539_5.INIT0 = 16'hd212;
    defparam add_2539_5.INIT1 = 16'hd212;
    defparam add_2539_5.INJECT1_0 = "NO";
    defparam add_2539_5.INJECT1_1 = "NO";
    LUT4 ev_run_hold_s5_83__I_0_i6_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_5), .D(ev_run_hold_s5[5]), .Z(us_tx_next[5])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i6_3_lut_4_lut.init = 16'hbf40;
    LUT4 ws2812_settle_3__bdd_4_lut (.A(ws2812_settle[3]), .B(ws2812_settle[1]), 
         .C(ws2812_settle[2]), .D(ws2812_settle[0]), .Z(n27791)) /* synthesis lut_function=(A (B+(C+(D)))+!A !(B+(C+(D)))) */ ;
    defparam ws2812_settle_3__bdd_4_lut.init = 16'haaa9;
    CCU2D add_561_5 (.A0(n23610), .B0(compact_end), .C0(pcm_read_count_latched_spi[2]), 
          .D0(n17183), .A1(n23608), .B1(compact_end), .C1(pcm_read_count_latched_spi[3]), 
          .D1(n17183), .CIN(n24275), .COUT(n24276), .S0(pcm_rd_ptr_spi_5__N_1626[2]), 
          .S1(pcm_rd_ptr_spi_5__N_1626[3]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(597[31:74])
    defparam add_561_5.INIT0 = 16'h5a9a;
    defparam add_561_5.INIT1 = 16'h5a9a;
    defparam add_561_5.INJECT1_0 = "NO";
    defparam add_561_5.INJECT1_1 = "NO";
    CCU2D add_561_3 (.A0(n23614), .B0(compact_end), .C0(pcm_read_count_latched_spi[0]), 
          .D0(n17183), .A1(n23612), .B1(compact_end), .C1(pcm_read_count_latched_spi[1]), 
          .D1(n17183), .CIN(n24274), .COUT(n24275), .S0(pcm_rd_ptr_spi_5__N_1626[0]), 
          .S1(pcm_rd_ptr_spi_5__N_1626[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(597[31:74])
    defparam add_561_3.INIT0 = 16'h5a9a;
    defparam add_561_3.INIT1 = 16'h5a9a;
    defparam add_561_3.INJECT1_0 = "NO";
    defparam add_561_3.INJECT1_1 = "NO";
    CCU2D add_2566_5 (.A0(\mic_acc_q[2] [2]), .B0(n71_adj_3239), .C0(n4628), 
          .D0(GND_net), .A1(\mic_acc_q[2] [3]), .B1(n71_adj_3239), .C1(n4628), 
          .D1(GND_net), .CIN(n24211), .COUT(n24212), .S0(n5764), .S1(n5763));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2566_5.INIT0 = 16'hd212;
    defparam add_2566_5.INIT1 = 16'hd212;
    defparam add_2566_5.INJECT1_0 = "NO";
    defparam add_2566_5.INJECT1_1 = "NO";
    FD1P3IX mic_gate_fill_i5 (.D(mic_acc_last_N_2675[5]), .SP(pll_clk_enable_524), 
            .CD(n18028), .CK(pll_clk), .Q(mic_gate_fill[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_fill_i5.GSR = "DISABLED";
    FD1P3IX mic_gate_fill_i4 (.D(mic_acc_last_N_2675[4]), .SP(pll_clk_enable_524), 
            .CD(n18028), .CK(pll_clk), .Q(mic_gate_fill[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_fill_i4.GSR = "DISABLED";
    LUT4 spi1_miso_I_28_i53_4_lut (.A(n27884), .B(n25762), .C(spi1_miso_N_2463[2]), 
         .D(n20963), .Z(n53_adj_3327)) /* synthesis lut_function=(A (B ((D)+!C)+!B !(C))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(438[69:94])
    defparam spi1_miso_I_28_i53_4_lut.init = 16'hca0a;
    CCU2D add_561_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(compact_end), .B1(n17183), .C1(GND_net), .D1(GND_net), 
          .COUT(n24274));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(597[31:74])
    defparam add_561_1.INIT0 = 16'hF000;
    defparam add_561_1.INIT1 = 16'hffff;
    defparam add_561_1.INJECT1_0 = "NO";
    defparam add_561_1.INJECT1_1 = "NO";
    LUT4 ev_run_hold_s5_83__I_0_i5_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_4), .D(ev_run_hold_s5[4]), .Z(us_tx_next[4])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i5_3_lut_4_lut.init = 16'hbf40;
    FD1P3AX mod_toggle_seen_1293 (.D(mod_toggle_sync), .SP(feed_rd_9__N_1712), 
            .CK(pll_clk), .Q(mod_toggle_seen)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mod_toggle_seen_1293.GSR = "DISABLED";
    FD1P3AX frame_toggle_seen_1285 (.D(frame_toggle_sync), .SP(ws2812_enable_N_2602), 
            .CK(pll_clk), .Q(frame_toggle_seen)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam frame_toggle_seen_1285.GSR = "DISABLED";
    CCU2D add_2539_3 (.A0(\mic_acc_i[0] [0]), .B0(n71_adj_3239), .C0(n4541), 
          .D0(GND_net), .A1(\mic_acc_i[0] [1]), .B1(n71_adj_3239), .C1(n4541), 
          .D1(GND_net), .CIN(n24397), .COUT(n24398), .S0(n5717), .S1(n5716));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2539_3.INIT0 = 16'hd121;
    defparam add_2539_3.INIT1 = 16'hd212;
    defparam add_2539_3.INJECT1_0 = "NO";
    defparam add_2539_3.INJECT1_1 = "NO";
    LUT4 i14751_4_lut (.A(n25775), .B(status_next_index[0]), .C(n25776), 
         .D(status_next_bit_N_2770[2]), .Z(n25765)) /* synthesis lut_function=(A (B (C+!(D)))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam i14751_4_lut.init = 16'hc088;
    LUT4 i14855_2_lut (.A(ws2812_settle[0]), .B(ws2812_settle[1]), .Z(n25929)) /* synthesis lut_function=(A (B)+!A !(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam i14855_2_lut.init = 16'h9999;
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15808_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[62]), .C(status_hold[63]), .D(status_next_index[1]), 
         .Z(n27227)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15808_4_lut_4_lut.init = 16'h55d8;
    LUT4 spi_extension_length_5__bdd_4_lut_16247 (.A(spi_command[6]), .B(spi_command[7]), 
         .C(spi_command[3]), .D(n28021), .Z(n28022)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam spi_extension_length_5__bdd_4_lut_16247.init = 16'hfffe;
    CCU2D add_2539_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n4541), .B1(n71_adj_3239), .C1(GND_net), .D1(GND_net), 
          .COUT(n24397));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2539_1.INIT0 = 16'hF000;
    defparam add_2539_1.INIT1 = 16'hdddd;
    defparam add_2539_1.INJECT1_0 = "NO";
    defparam add_2539_1.INJECT1_1 = "NO";
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15599_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[46]), .C(status_hold[47]), .D(status_next_index[1]), 
         .Z(n26981)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15599_4_lut_4_lut.init = 16'h55d8;
    LUT4 n27149_bdd_4_lut_then_3_lut (.A(n14307), .B(n14308), .C(status_bit_index[0]), 
         .Z(n27904)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27149_bdd_4_lut_then_3_lut.init = 16'hacac;
    FD1P3IX mic_gate_fill_i3 (.D(mic_acc_last_N_2675[3]), .SP(pll_clk_enable_524), 
            .CD(n18028), .CK(pll_clk), .Q(mic_gate_fill[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_fill_i3.GSR = "DISABLED";
    FD1P3IX mic_gate_fill_i2 (.D(mic_acc_last_N_2675[2]), .SP(pll_clk_enable_524), 
            .CD(n18028), .CK(pll_clk), .Q(mic_gate_fill[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_fill_i2.GSR = "DISABLED";
    LUT4 i3948_1_lut (.A(ws2812_settle[0]), .Z(n1)) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(713[17:38])
    defparam i3948_1_lut.init = 16'h5555;
    LUT4 i6976_1_lut (.A(phase_step_s1), .Z(n17921)) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6976_1_lut.init = 16'h5555;
    FD1P3IX mic_gate_fill_i1 (.D(mic_acc_last_N_2675[1]), .SP(pll_clk_enable_524), 
            .CD(n18028), .CK(pll_clk), .Q(mic_gate_fill[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_fill_i1.GSR = "DISABLED";
    FD1P3AX mic_ultrasonic_1312 (.D(n28580), .SP(pll_clk_enable_84), .CK(pll_clk), 
            .Q(mic_ultrasonic)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ultrasonic_1312.GSR = "DISABLED";
    LUT4 i14733_3_lut (.A(n15520), .B(status_next_bit_N_2770[2]), .C(status_next_index[0]), 
         .Z(n25764)) /* synthesis lut_function=(A (B)+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam i14733_3_lut.init = 16'hc8c8;
    FD1P3AX ws2812_toggle_seen_1297 (.D(ws2812_toggle_sync), .SP(ws2812_settle_3__N_1717), 
            .CK(pll_clk), .Q(ws2812_toggle_seen)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_toggle_seen_1297.GSR = "DISABLED";
    LUT4 ev_run_hold_s5_83__I_0_i4_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_3), .D(ev_run_hold_s5[3]), .Z(us_tx_next[3])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i4_3_lut_4_lut.init = 16'hbf40;
    FD1P3IX mic_run_state_i1 (.D(mic_run_state_1__N_2410[1]), .SP(pll_clk_enable_526), 
            .CD(mic_done_N_2650), .CK(pll_clk), .Q(mic_run_state[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_run_state_i1.GSR = "DISABLED";
    FD1P3JX mic_cfg_settle_i2 (.D(mic_cfg_settle_3__N_2142[2]), .SP(pll_clk_enable_86), 
            .PD(mic_cfg_settle_3__N_2146), .CK(pll_clk), .Q(mic_cfg_settle[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_settle_i2.GSR = "DISABLED";
    LUT4 i7_4_lut (.A(global_phase_s2[0]), .B(n14_adj_3238), .C(n10_adj_3253), 
         .D(global_phase_s2[3]), .Z(wrap_s2_N_2608)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i7_4_lut.init = 16'h8000;
    FD1P3AX invalid_frame_spi_1238 (.D(invalid_frame_spi_N_2536), .SP(spi1_sck_c_enable_45), 
            .CK(spi1_sck_c), .Q(invalid_frame_spi)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam invalid_frame_spi_1238.GSR = "DISABLED";
    FD1P3AX mod_toggle_spi_1236 (.D(mod_toggle_spi_N_2510), .SP(spi1_sck_c_enable_46), 
            .CK(spi1_sck_c), .Q(mod_toggle_spi)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mod_toggle_spi_1236.GSR = "DISABLED";
    FD1P3AX expected_valid_1227 (.D(n28580), .SP(spi1_sck_c_enable_47), 
            .CK(spi1_sck_c), .Q(expected_valid)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam expected_valid_1227.GSR = "ENABLED";
    LUT4 ev_run_hold_s5_83__I_0_i3_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_2), .D(ev_run_hold_s5[2]), .Z(us_tx_next[2])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i3_3_lut_4_lut.init = 16'hbf40;
    LUT4 n10868_bdd_4_lut_16582 (.A(mic_ultrasonic), .B(n17018), .C(n22321), 
         .D(mic_phase[0]), .Z(n28235)) /* synthesis lut_function=(!((B (C+(D))+!B (C))+!A)) */ ;
    defparam n10868_bdd_4_lut_16582.init = 16'h020a;
    LUT4 i1_2_lut_adj_211 (.A(mic_acc_state[1]), .B(mic_acc_state[2]), .Z(n18760)) /* synthesis lut_function=((B)+!A) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_adj_211.init = 16'hdddd;
    LUT4 n27269_bdd_4_lut (.A(n27269), .B(\mic_win_q[0] [6]), .C(\mic_win_i[0] [6]), 
         .D(mic_acc_word[0]), .Z(n27272)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27269_bdd_4_lut.init = 16'haad8;
    FD1P3AX spi_channel_page_1229 (.D(spi_channel_page_N_2499), .SP(spi1_sck_c_enable_48), 
            .CK(spi1_sck_c), .Q(spi_channel_page)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_channel_page_1229.GSR = "ENABLED";
    FD1P3AX spi_command_i0_i0 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_171), 
            .CK(spi1_sck_c), .Q(spi_command[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_command_i0_i0.GSR = "ENABLED";
    LUT4 i6_4_lut (.A(global_phase_s2[1]), .B(global_phase_s2[4]), .C(global_phase_s2[5]), 
         .D(global_phase_s2[7]), .Z(n14_adj_3238)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i6_4_lut.init = 16'h8000;
    LUT4 i2_2_lut (.A(global_phase_s2[2]), .B(global_phase_s2[6]), .Z(n10_adj_3253)) /* synthesis lut_function=(A (B)) */ ;
    defparam i2_2_lut.init = 16'h8888;
    LUT4 i7120_4_lut_3_lut_else_3_lut (.A(fpga_time[11]), .B(fpga_time[13]), 
         .C(mic_ultrasonic), .Z(n28576)) /* synthesis lut_function=(!(((C)+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam i7120_4_lut_3_lut_else_3_lut.init = 16'h0808;
    LUT4 frame_settle_3__bdd_4_lut (.A(frame_settle[3]), .B(frame_settle[1]), 
         .C(frame_settle[2]), .D(frame_settle[0]), .Z(n27352)) /* synthesis lut_function=(A (B+(C+(D)))+!A !(B+(C+(D)))) */ ;
    defparam frame_settle_3__bdd_4_lut.init = 16'haaa9;
    LUT4 mic_acc_word_2__bdd_4_lut_15828 (.A(mic_acc_word[2]), .B(\mic_win_i[1] [6]), 
         .C(\mic_win_q[1] [6]), .D(mic_acc_word[0]), .Z(n27269)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15828.init = 16'he4aa;
    LUT4 n27149_bdd_4_lut_else_3_lut (.A(n14291), .B(n14292), .C(status_bit_index[0]), 
         .Z(n27903)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27149_bdd_4_lut_else_3_lut.init = 16'hacac;
    LUT4 i13221_2_lut_3_lut (.A(mic_phase[0]), .B(n22321), .C(mic_sample_count[0]), 
         .Z(n24121)) /* synthesis lut_function=(!(A+(B+!(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(869[37:60])
    defparam i13221_2_lut_3_lut.init = 16'h1010;
    LUT4 spi_extension_length_5__bdd_4_lut_16246 (.A(spi_extension_length[3]), 
         .B(spi_extension_length[4]), .C(n25450), .D(spi_command[1]), 
         .Z(n28021)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam spi_extension_length_5__bdd_4_lut_16246.init = 16'hfffe;
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15748_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[114]), .C(status_hold[115]), .D(status_next_index[1]), 
         .Z(n27161)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15748_4_lut_4_lut.init = 16'h55d8;
    LUT4 ev_run_hold_s5_83__I_0_i2_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_1), .D(ev_run_hold_s5[1]), .Z(us_tx_next[1])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i2_3_lut_4_lut.init = 16'hbf40;
    LUT4 i14357_4_lut (.A(spi_byte_count[0]), .B(spi_byte_count[4]), .C(spi_expected_last[0]), 
         .D(spi_expected_last[4]), .Z(n25480)) /* synthesis lut_function=(!(A (B (C (D))+!B !((D)+!C))+!A !(B (C+!(D))+!B (C+(D))))) */ ;
    defparam i14357_4_lut.init = 16'h7bde;
    LUT4 ws2812_settle_2__bdd_3_lut (.A(ws2812_settle[2]), .B(ws2812_settle[1]), 
         .C(ws2812_settle[0]), .Z(n27793)) /* synthesis lut_function=(A (B+(C))+!A !(B+(C))) */ ;
    defparam ws2812_settle_2__bdd_3_lut.init = 16'ha9a9;
    LUT4 n27275_bdd_4_lut (.A(n27275), .B(\mic_win_q[2] [1]), .C(\mic_win_i[2] [1]), 
         .D(mic_acc_word[0]), .Z(n27278)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27275_bdd_4_lut.init = 16'haad8;
    LUT4 i1_2_lut_3_lut_adj_212 (.A(spi_command[3]), .B(spi_command[2]), 
         .C(n25404), .Z(n24491)) /* synthesis lut_function=(!((B+!(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i1_2_lut_3_lut_adj_212.init = 16'h2020;
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15632_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[26]), .C(status_hold[27]), .D(status_next_index[1]), 
         .Z(n27029)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15632_4_lut_4_lut.init = 16'h55d8;
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15627_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[118]), .C(status_hold[119]), .D(status_next_index[1]), 
         .Z(n26993)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15627_4_lut_4_lut.init = 16'h55d8;
    CCU2D add_2575_9 (.A0(\mic_acc_i[1] [6]), .B0(n46_adj_3223), .C0(n4541), 
          .D0(GND_net), .A1(\mic_acc_i[1] [7]), .B1(n46_adj_3223), .C1(n4541), 
          .D1(GND_net), .CIN(n24392), .S0(n5719), .S1(n5718));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2575_9.INIT0 = 16'hd212;
    defparam add_2575_9.INIT1 = 16'hd212;
    defparam add_2575_9.INJECT1_0 = "NO";
    defparam add_2575_9.INJECT1_1 = "NO";
    LUT4 i4684_4_lut (.A(ev_sum[4]), .B(staging_q[4]), .C(staging_rd_page_N_2728), 
         .D(ev_in_clear), .Z(n15620)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i4684_4_lut.init = 16'hcac0;
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15758_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[54]), .C(status_hold[55]), .D(status_next_index[1]), 
         .Z(n27185)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15758_4_lut_4_lut.init = 16'h55d8;
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15773_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[22]), .C(status_hold[23]), .D(status_next_index[1]), 
         .Z(n27191)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15773_4_lut_4_lut.init = 16'h55d8;
    LUT4 i12771_3_lut (.A(feed_pop), .B(feed_wr[0]), .C(pll_clk_enable_18), 
         .Z(n23635)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i12771_3_lut.init = 16'hcaca;
    LUT4 mic_acc_word_2__bdd_4_lut_15833 (.A(mic_acc_word[2]), .B(\mic_win_i[3] [1]), 
         .C(\mic_win_q[3] [1]), .D(mic_acc_word[0]), .Z(n27275)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15833.init = 16'he4aa;
    FD1P3JX ws2812_frames_left_i1 (.D(n16482), .SP(pll_clk_enable_87), .PD(ws2812_enable_N_2588), 
            .CK(pll_clk), .Q(ws2812_frames_left[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_frames_left_i1.GSR = "DISABLED";
    LUT4 n25616_bdd_3_lut (.A(mic_warm_half[5]), .B(n24475), .C(mic_warm_half[6]), 
         .Z(n27794)) /* synthesis lut_function=(!(A+(B+(C)))) */ ;
    defparam n25616_bdd_3_lut.init = 16'h0101;
    LUT4 ev_run_hold_s5_83__I_0_i1_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_0), .D(ev_run_hold_s5[0]), .Z(us_tx_next[0])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i1_3_lut_4_lut.init = 16'hbf40;
    LUT4 i13338_2_lut (.A(feed_wr[1]), .B(pll_clk_enable_18), .Z(n23633)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i13338_2_lut.init = 16'h8888;
    PFUMX i14538 (.BLUT(n25663), .ALUT(n25664), .C0(status_bit_index[0]), 
          .Z(n25665));
    LUT4 ev_run_hold_s5_83__I_0_i43_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_42), .D(ev_run_hold_s5[42]), .Z(us_tx_next[42])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i43_3_lut_4_lut.init = 16'hbf40;
    LUT4 n27281_bdd_4_lut (.A(n27281), .B(\mic_win_q[0] [4]), .C(\mic_win_i[0] [4]), 
         .D(mic_acc_word[0]), .Z(n27284)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27281_bdd_4_lut.init = 16'haad8;
    LUT4 run_addr_s3_8__I_0_i5_3_lut_4_lut (.A(run_addr_s3[4]), .B(rmw_slot[4]), 
         .C(staging_rd_page_N_2729), .D(phase_step_s3), .Z(event_rd_addr[4])) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[33:74])
    defparam run_addr_s3_8__I_0_i5_3_lut_4_lut.init = 16'haaca;
    LUT4 i4686_4_lut (.A(ev_sum[5]), .B(staging_q[5]), .C(staging_rd_page_N_2728), 
         .D(ev_in_clear), .Z(n15622)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i4686_4_lut.init = 16'hcac0;
    PFUMX i16583 (.BLUT(n28565), .ALUT(n10847), .C0(mic_warm), .Z(n28566));
    CCU2D add_2575_7 (.A0(\mic_acc_i[1] [4]), .B0(n46_adj_3223), .C0(n4541), 
          .D0(GND_net), .A1(\mic_acc_i[1] [5]), .B1(n46_adj_3223), .C1(n4541), 
          .D1(GND_net), .CIN(n24391), .COUT(n24392), .S0(n5721), .S1(n5720));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2575_7.INIT0 = 16'hd212;
    defparam add_2575_7.INIT1 = 16'hd212;
    defparam add_2575_7.INJECT1_0 = "NO";
    defparam add_2575_7.INJECT1_1 = "NO";
    LUT4 mic_acc_word_2__bdd_4_lut (.A(mic_acc_word[2]), .B(\mic_win_i[1] [4]), 
         .C(\mic_win_q[1] [4]), .D(mic_acc_word[0]), .Z(n27281)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut.init = 16'he4aa;
    LUT4 i14697_3_lut (.A(n28340), .B(status_bit_index[3]), .C(status_bit_index[4]), 
         .Z(n25758)) /* synthesis lut_function=(!(((C)+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(438[69:94])
    defparam i14697_3_lut.init = 16'h0808;
    LUT4 ev_run_hold_s5_83__I_0_i44_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_43), .D(ev_run_hold_s5[43]), .Z(us_tx_next[43])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i44_3_lut_4_lut.init = 16'hbf40;
    LUT4 mic_acc_state_0__bdd_3_lut_16106_4_lut (.A(mic_acc_state[0]), .B(mic_acc_state[2]), 
         .C(mic_acc_state[1]), .D(n27586), .Z(n16173)) /* synthesis lut_function=(!(A (B+!(D))+!A (B (C)+!B !(C (D))))) */ ;
    defparam mic_acc_state_0__bdd_3_lut_16106_4_lut.init = 16'h3604;
    LUT4 spi1_miso_I_28_i62_4_lut (.A(n53_adj_3327), .B(n27134), .C(status_bit_index[4]), 
         .D(status_bit_index[3]), .Z(n62)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(438[69:94])
    defparam spi1_miso_I_28_i62_4_lut.init = 16'hcac0;
    LUT4 i4688_4_lut (.A(ev_sum[6]), .B(staging_q[6]), .C(staging_rd_page_N_2728), 
         .D(ev_in_clear), .Z(n15624)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i4688_4_lut.init = 16'hcac0;
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15728_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[30]), .C(status_hold[31]), .D(status_next_index[1]), 
         .Z(n27035)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15728_4_lut_4_lut.init = 16'h55d8;
    LUT4 i6942_4_lut (.A(mic_cfg_start[1]), .B(n6878), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17887)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6942_4_lut.init = 16'hcac0;
    LUT4 run_addr_s3_8__I_0_i4_3_lut_4_lut (.A(run_addr_s3[3]), .B(rmw_slot[3]), 
         .C(staging_rd_page_N_2729), .D(phase_step_s3), .Z(event_rd_addr[3])) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[33:74])
    defparam run_addr_s3_8__I_0_i4_3_lut_4_lut.init = 16'haaca;
    LUT4 i6944_4_lut (.A(mic_cfg_start[2]), .B(n6877), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17889)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6944_4_lut.init = 16'hcac0;
    LUT4 run_addr_s3_8__I_0_i3_3_lut_4_lut (.A(run_addr_s3[2]), .B(rmw_slot[2]), 
         .C(staging_rd_page_N_2729), .D(phase_step_s3), .Z(event_rd_addr[2])) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[33:74])
    defparam run_addr_s3_8__I_0_i3_3_lut_4_lut.init = 16'haaca;
    LUT4 i1_2_lut_3_lut_adj_213 (.A(mic_warm), .B(n10847), .C(mic_run_state_1__N_2410[1]), 
         .Z(n22167)) /* synthesis lut_function=(A (B+(C))+!A (C)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_3_lut_adj_213.init = 16'hf8f8;
    LUT4 i1_2_lut_4_lut_adj_214 (.A(spi_command[5]), .B(spi_command[4]), 
         .C(spi_command[6]), .D(spi_command[7]), .Z(n18_adj_3336)) /* synthesis lut_function=(!(A+((C+(D))+!B))) */ ;
    defparam i1_2_lut_4_lut_adj_214.init = 16'h0004;
    LUT4 i6946_4_lut (.A(mic_cfg_start[3]), .B(n6876), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17891)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6946_4_lut.init = 16'hcac0;
    LUT4 mic_phase_3__bdd_4_lut (.A(mic_phase[3]), .B(mic_phase[2]), .C(n25388), 
         .D(mic_warm), .Z(n27806)) /* synthesis lut_function=(!(A (B (C+(D))+!B (D))+!A (((D)+!C)+!B))) */ ;
    defparam mic_phase_3__bdd_4_lut.init = 16'h006a;
    LUT4 i1_2_lut_3_lut_adj_215 (.A(mic_phase[0]), .B(n22321), .C(mic_sample_count[0]), 
         .Z(n24615)) /* synthesis lut_function=(A (C)+!A (B (C)+!B !(C))) */ ;
    defparam i1_2_lut_3_lut_adj_215.init = 16'he1e1;
    LUT4 i1_2_lut_3_lut_adj_216 (.A(mic_warm), .B(n10868), .C(mic_ultrasonic), 
         .Z(pll_clk_enable_528)) /* synthesis lut_function=(!(A+!(B (C)))) */ ;
    defparam i1_2_lut_3_lut_adj_216.init = 16'h4040;
    FD1S3AX spi_byte_count_3117__i0 (.D(n50_adj_3263), .CK(spi1_sck_c), 
            .Q(spi_byte_count[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117__i0.GSR = "ENABLED";
    FD1S3AX spi_rgb_captured_3116__i0 (.D(n15_adj_3260), .CK(spi1_sck_c), 
            .Q(spi_rgb_captured[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(527[49:72])
    defparam spi_rgb_captured_3116__i0.GSR = "ENABLED";
    FD1P3IX frame_settle__i3 (.D(n27353), .SP(pll_clk_enable_88), .CD(n10838), 
            .CK(pll_clk), .Q(frame_settle[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam frame_settle__i3.GSR = "DISABLED";
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15733_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[50]), .C(status_hold[51]), .D(status_next_index[1]), 
         .Z(n27155)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15733_4_lut_4_lut.init = 16'h55d8;
    LUT4 i6948_4_lut (.A(mic_cfg_start[4]), .B(n6875), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17893)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6948_4_lut.init = 16'hcac0;
    LUT4 mux_2246_i1_3_lut_4_lut (.A(frame_req), .B(swap_pending), .C(event_level[0]), 
         .D(ev_rd_grant), .Z(n11116)) /* synthesis lut_function=(A (B (C (D))+!B (C+!(D)))+!A (C (D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam mux_2246_i1_3_lut_4_lut.init = 16'hf022;
    FD1P3IX pcm_decim_count_3127__i7 (.D(n38_adj_3309), .SP(pll_clk_enable_363), 
            .CD(n18958), .CK(pll_clk), .Q(pcm_decim_count[7])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127__i7.GSR = "DISABLED";
    LUT4 i3_3_lut_4_lut (.A(fpga_time[13]), .B(fpga_time[11]), .C(fpga_time[14]), 
         .D(fpga_time[12]), .Z(n35_adj_3251)) /* synthesis lut_function=(A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(194[33:63])
    defparam i3_3_lut_4_lut.init = 16'h8000;
    FD1S3AX feed_wr_spi_3119__i9 (.D(n46), .CK(spi1_sck_c), .Q(feed_wr_spi[9])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i9.GSR = "DISABLED";
    LUT4 i6950_4_lut (.A(mic_cfg_start[5]), .B(n6874), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17895)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6950_4_lut.init = 16'hcac0;
    LUT4 i2_3_lut_adj_217 (.A(spi_command[3]), .B(n14_adj_3313), .C(spi_command[2]), 
         .Z(n17181)) /* synthesis lut_function=((B+(C))+!A) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(141[34:64])
    defparam i2_3_lut_adj_217.init = 16'hfdfd;
    FD1S3AX feed_wr_spi_3119__i8 (.D(n47), .CK(spi1_sck_c), .Q(feed_wr_spi[8])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i8.GSR = "DISABLED";
    FD1S3AX feed_wr_spi_3119__i7 (.D(n48), .CK(spi1_sck_c), .Q(feed_wr_spi[7])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i7.GSR = "DISABLED";
    FD1S3AX feed_wr_spi_3119__i6 (.D(n49), .CK(spi1_sck_c), .Q(feed_wr_spi[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i6.GSR = "DISABLED";
    FD1S3AX feed_wr_spi_3119__i5 (.D(n50), .CK(spi1_sck_c), .Q(feed_wr_spi[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i5.GSR = "DISABLED";
    FD1S3AX feed_wr_spi_3119__i4 (.D(n51), .CK(spi1_sck_c), .Q(feed_wr_spi[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i4.GSR = "DISABLED";
    FD1S3AX feed_wr_spi_3119__i3 (.D(n52), .CK(spi1_sck_c), .Q(feed_wr_spi[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i3.GSR = "DISABLED";
    FD1S3AX feed_wr_spi_3119__i2 (.D(n53), .CK(spi1_sck_c), .Q(feed_wr_spi[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i2.GSR = "DISABLED";
    FD1S3AX feed_wr_spi_3119__i1 (.D(n54), .CK(spi1_sck_c), .Q(feed_wr_spi[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(581[60:79])
    defparam feed_wr_spi_3119__i1.GSR = "DISABLED";
    FD1S3AX spi_channel_index_3115__i0 (.D(n40_adj_3254), .CK(spi1_sck_c), 
            .Q(spi_channel_index[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115__i0.GSR = "ENABLED";
    FD1P3IX pcm_decim_count_3127__i6 (.D(n39_adj_3308), .SP(pll_clk_enable_363), 
            .CD(n18958), .CK(pll_clk), .Q(pcm_decim_count[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127__i6.GSR = "DISABLED";
    LUT4 n13_bdd_4_lut_16119 (.A(mic_lo_n_next_6__N_648[2]), .B(mic_lo_n_next_6__N_648[4]), 
         .C(mic_lo_n_next_6__N_648[3]), .D(mic_lo_n_next_6__N_648[1]), .Z(n27808)) /* synthesis lut_function=(!(A (B)+!A (B (C+(D))))) */ ;
    defparam n13_bdd_4_lut_16119.init = 16'h3337;
    LUT4 n13_bdd_4_lut (.A(n13_adj_3231), .B(mic_lo_n_next_6__N_648[5]), 
         .C(mic_lo_n_next_6__N_648[6]), .D(n27808), .Z(mic_lo_q_next)) /* synthesis lut_function=(!(A (B (C+!(D))+!B (C)))) */ ;
    defparam n13_bdd_4_lut.init = 16'h5f57;
    LUT4 mic_lo_n_next_6__N_648_6__bdd_4_lut_16120 (.A(mic_lo_n_next_6__N_648[1]), 
         .B(mic_lo_n_next_6__N_648[2]), .C(mic_lo_n_next_6__N_648[0]), .D(mic_lo_n_next_6__N_648[3]), 
         .Z(n27810)) /* synthesis lut_function=(A (D)+!A (B (D)+!B (C (D)))) */ ;
    defparam mic_lo_n_next_6__N_648_6__bdd_4_lut_16120.init = 16'hfe00;
    LUT4 mic_lo_n_next_6__N_648_6__bdd_4_lut_16510 (.A(mic_lo_n_next_6__N_648[6]), 
         .B(mic_lo_n_next_6__N_648[5]), .C(mic_lo_n_next_6__N_648[4]), .D(n27810), 
         .Z(n27811)) /* synthesis lut_function=(!(A+!(B+(C (D))))) */ ;
    defparam mic_lo_n_next_6__N_648_6__bdd_4_lut_16510.init = 16'h5444;
    LUT4 ev_run_hold_s5_83__I_0_i45_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_44), .D(ev_run_hold_s5[44]), .Z(us_tx_next[44])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i45_3_lut_4_lut.init = 16'hbf40;
    L6MUX21 i16325 (.D0(n28140), .D1(n27923), .SD(status_bit_index[2]), 
            .Z(n28141));
    LUT4 spi_command_7__I_0_1449_i13_2_lut (.A(spi_command[6]), .B(spi_command[7]), 
         .Z(n13_adj_3310)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(163[32:61])
    defparam spi_command_7__I_0_1449_i13_2_lut.init = 16'heeee;
    FD1P3IX pcm_decim_count_3127__i5 (.D(n40_adj_3307), .SP(pll_clk_enable_363), 
            .CD(n18958), .CK(pll_clk), .Q(pcm_decim_count[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127__i5.GSR = "DISABLED";
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[42]), .C(status_hold[43]), .D(status_next_index[1]), 
         .Z(n27287)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_4_lut_4_lut.init = 16'h55d8;
    LUT4 ev_run_hold_s5_83__I_0_i46_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_45), .D(ev_run_hold_s5[45]), .Z(us_tx_next[45])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i46_3_lut_4_lut.init = 16'hbf40;
    LUT4 i6952_4_lut (.A(mic_cfg_start[6]), .B(n6873), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17897)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6952_4_lut.init = 16'hcac0;
    LUT4 ev_run_hold_s5_83__I_0_i47_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_46), .D(ev_run_hold_s5[46]), .Z(us_tx_next[46])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i47_3_lut_4_lut.init = 16'hbf40;
    LUT4 i10092_2_lut_3_lut_4_lut (.A(n13_adj_3231), .B(mic_warm), .C(n10847), 
         .D(mic_lo_n_next_6__N_648[4]), .Z(n10894)) /* synthesis lut_function=(!((B (C+!(D))+!B !(D))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(833[18] 897[12])
    defparam i10092_2_lut_3_lut_4_lut.init = 16'h2a00;
    LUT4 i6954_4_lut (.A(mic_cfg_start[7]), .B(n6872), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17899)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6954_4_lut.init = 16'hcac0;
    CCU2D add_2575_5 (.A0(\mic_acc_i[1] [2]), .B0(n46_adj_3223), .C0(n4541), 
          .D0(GND_net), .A1(\mic_acc_i[1] [3]), .B1(n46_adj_3223), .C1(n4541), 
          .D1(GND_net), .CIN(n24390), .COUT(n24391), .S0(n5723), .S1(n5722));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2575_5.INIT0 = 16'hd212;
    defparam add_2575_5.INIT1 = 16'hd212;
    defparam add_2575_5.INJECT1_0 = "NO";
    defparam add_2575_5.INJECT1_1 = "NO";
    LUT4 ev_run_hold_s5_83__I_0_i48_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_47), .D(ev_run_hold_s5[47]), .Z(us_tx_next[47])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i48_3_lut_4_lut.init = 16'hbf40;
    LUT4 i4690_4_lut (.A(ev_sum[7]), .B(staging_q[7]), .C(staging_rd_page_N_2728), 
         .D(ev_in_clear), .Z(n15626)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i4690_4_lut.init = 16'hcac0;
    LUT4 ev_run_hold_s5_83__I_0_i49_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_48), .D(ev_run_hold_s5[48]), .Z(us_tx_next[48])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i49_3_lut_4_lut.init = 16'hbf40;
    LUT4 mic_warm_bdd_3_lut (.A(n25616), .B(mic_phase[3]), .C(mic_ultrasonic), 
         .Z(n27825)) /* synthesis lut_function=(!(A (C)+!A (B (C)))) */ ;
    defparam mic_warm_bdd_3_lut.init = 16'h1f1f;
    LUT4 ev_run_hold_s5_83__I_0_i50_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_49), .D(ev_run_hold_s5[49]), .Z(us_tx_next[49])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i50_3_lut_4_lut.init = 16'hbf40;
    FD1P3IX pcm_decim_count_3127__i4 (.D(n41_adj_3306), .SP(pll_clk_enable_363), 
            .CD(n18958), .CK(pll_clk), .Q(pcm_decim_count[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127__i4.GSR = "DISABLED";
    FD1P3IX pcm_decim_count_3127__i3 (.D(n42_adj_3305), .SP(pll_clk_enable_363), 
            .CD(n18958), .CK(pll_clk), .Q(pcm_decim_count[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127__i3.GSR = "DISABLED";
    LUT4 i10091_2_lut_3_lut_4_lut (.A(n13_adj_3231), .B(mic_warm), .C(n10847), 
         .D(mic_lo_n_next_6__N_648[3]), .Z(n10893)) /* synthesis lut_function=(!((B (C+!(D))+!B !(D))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(833[18] 897[12])
    defparam i10091_2_lut_3_lut_4_lut.init = 16'h2a00;
    FD1P3IX pcm_decim_count_3127__i2 (.D(n43_adj_3304), .SP(pll_clk_enable_363), 
            .CD(n18958), .CK(pll_clk), .Q(pcm_decim_count[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127__i2.GSR = "DISABLED";
    LUT4 run_addr_s3_8__I_0_i2_3_lut_4_lut (.A(run_addr_s3[1]), .B(rmw_slot[1]), 
         .C(staging_rd_page_N_2729), .D(phase_step_s3), .Z(event_rd_addr[1])) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[33:74])
    defparam run_addr_s3_8__I_0_i2_3_lut_4_lut.init = 16'haaca;
    LUT4 ev_run_hold_s5_83__I_0_i51_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_50), .D(ev_run_hold_s5[50]), .Z(us_tx_next[50])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i51_3_lut_4_lut.init = 16'hbf40;
    LUT4 i6956_4_lut (.A(mic_cfg_start[8]), .B(n6871), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17901)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6956_4_lut.init = 16'hcac0;
    LUT4 i10090_2_lut_3_lut_4_lut (.A(n13_adj_3231), .B(mic_warm), .C(n10847), 
         .D(mic_lo_n_next_6__N_648[2]), .Z(n10892)) /* synthesis lut_function=(!((B (C+!(D))+!B !(D))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(833[18] 897[12])
    defparam i10090_2_lut_3_lut_4_lut.init = 16'h2a00;
    LUT4 ev_run_hold_s5_83__I_0_i52_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_51), .D(ev_run_hold_s5[51]), .Z(us_tx_next[51])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i52_3_lut_4_lut.init = 16'hbf40;
    PFUMX i16327 (.BLUT(n27909), .ALUT(n28142), .C0(pcm_spi_sample_15__N_1381[4]), 
          .Z(n28143));
    CCU2D add_2575_3 (.A0(\mic_acc_i[1] [0]), .B0(n46_adj_3223), .C0(n4541), 
          .D0(GND_net), .A1(\mic_acc_i[1] [1]), .B1(n46_adj_3223), .C1(n4541), 
          .D1(GND_net), .CIN(n24389), .COUT(n24390), .S0(n5725), .S1(n5724));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2575_3.INIT0 = 16'hd121;
    defparam add_2575_3.INIT1 = 16'hd212;
    defparam add_2575_3.INJECT1_0 = "NO";
    defparam add_2575_3.INJECT1_1 = "NO";
    LUT4 ev_run_hold_s5_83__I_0_i53_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_52), .D(ev_run_hold_s5[52]), .Z(us_tx_next[52])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i53_3_lut_4_lut.init = 16'hbf40;
    LUT4 i1_2_lut_3_lut_4_lut_adj_218 (.A(mic_phase[0]), .B(mic_phase[2]), 
         .C(mic_phase[1]), .D(mic_warm), .Z(n100)) /* synthesis lut_function=(!(A+((C+(D))+!B))) */ ;
    defparam i1_2_lut_3_lut_4_lut_adj_218.init = 16'h0004;
    LUT4 ev_run_hold_s5_83__I_0_i54_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_53), .D(ev_run_hold_s5[53]), .Z(us_tx_next[53])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i54_3_lut_4_lut.init = 16'hbf40;
    LUT4 i6958_4_lut (.A(mic_cfg_start[9]), .B(n6870), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17903)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6958_4_lut.init = 16'hcac0;
    LUT4 ev_run_hold_s5_83__I_0_i55_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_54), .D(ev_run_hold_s5[54]), .Z(us_tx_next[54])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i55_3_lut_4_lut.init = 16'hbf40;
    LUT4 i1_2_lut_3_lut_adj_219 (.A(n14_adj_3313), .B(spi_command[2]), .C(spi_command[3]), 
         .Z(n17219)) /* synthesis lut_function=(A+(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(540[35:55])
    defparam i1_2_lut_3_lut_adj_219.init = 16'hfefe;
    LUT4 ev_run_hold_s5_83__I_0_i56_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_55), .D(ev_run_hold_s5[55]), .Z(us_tx_next[55])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i56_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i76_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_75), .D(ev_run_hold_s5[75]), .Z(us_tx_next[75])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i76_3_lut_4_lut.init = 16'hbf40;
    LUT4 i1_2_lut_3_lut_adj_220 (.A(spi_extension_length[0]), .B(spi_extension_length[4]), 
         .C(spi_extension_length[3]), .Z(n4_adj_3249)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i1_2_lut_3_lut_adj_220.init = 16'hfefe;
    LUT4 i6960_4_lut (.A(mic_cfg_start[10]), .B(n6869), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17905)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6960_4_lut.init = 16'hcac0;
    LUT4 i1_3_lut_4_lut_adj_221 (.A(spi_byte_count[3]), .B(spi_byte_count[5]), 
         .C(spi_byte_count[4]), .D(spi_byte_count[2]), .Z(n24603)) /* synthesis lut_function=(A (B+(C+(D)))+!A (B+(C))) */ ;
    defparam i1_3_lut_4_lut_adj_221.init = 16'hfefc;
    LUT4 ev_run_hold_s5_83__I_0_i57_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_56), .D(ev_run_hold_s5[56]), .Z(us_tx_next[56])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i57_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i58_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_57), .D(ev_run_hold_s5[57]), .Z(us_tx_next[57])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i58_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i59_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_58), .D(ev_run_hold_s5[58]), .Z(us_tx_next[58])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i59_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i60_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_59), .D(ev_run_hold_s5[59]), .Z(us_tx_next[59])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i60_3_lut_4_lut.init = 16'hbf40;
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15818_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[34]), .C(status_hold[35]), .D(status_next_index[1]), 
         .Z(n27251)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15818_4_lut_4_lut.init = 16'h55d8;
    LUT4 ev_run_hold_s5_83__I_0_i61_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_60), .D(ev_run_hold_s5[60]), .Z(us_tx_next[60])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i61_3_lut_4_lut.init = 16'hbf40;
    LUT4 i6_4_lut_adj_222 (.A(expected_valid), .B(n25492), .C(spi_byte_count[2]), 
         .D(spi_expected_last[2]), .Z(n16_adj_3245)) /* synthesis lut_function=(!((B+!(C (D)+!C !(D)))+!A)) */ ;
    defparam i6_4_lut_adj_222.init = 16'h2002;
    LUT4 ev_run_hold_s5_83__I_0_i62_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_61), .D(ev_run_hold_s5[61]), .Z(us_tx_next[61])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i62_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i63_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_62), .D(ev_run_hold_s5[62]), .Z(us_tx_next[62])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i63_3_lut_4_lut.init = 16'hbf40;
    LUT4 run_addr_s3_8__I_0_i1_3_lut_4_lut (.A(run_addr_s3[0]), .B(rmw_slot[0]), 
         .C(staging_rd_page_N_2729), .D(phase_step_s3), .Z(event_rd_addr[0])) /* synthesis lut_function=(A (B+((D)+!C))+!A !(((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(324[33:74])
    defparam run_addr_s3_8__I_0_i1_3_lut_4_lut.init = 16'haaca;
    LUT4 i1_2_lut_3_lut_adj_223 (.A(staging_rd_page_N_2729), .B(ev_fall_N_2693), 
         .C(staging_rd_page_N_2728), .Z(staging_rd_page)) /* synthesis lut_function=(A+(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(312[35] 313[54])
    defparam i1_2_lut_3_lut_adj_223.init = 16'hfefe;
    LUT4 ev_run_hold_s5_83__I_0_i64_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_63), .D(ev_run_hold_s5[63]), .Z(us_tx_next[63])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i64_3_lut_4_lut.init = 16'hbf40;
    LUT4 n27143_bdd_4_lut_then_3_lut (.A(n14321), .B(n14322), .C(status_bit_index[0]), 
         .Z(n27907)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27143_bdd_4_lut_then_3_lut.init = 16'hacac;
    LUT4 ev_run_hold_s5_83__I_0_i77_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_76), .D(ev_run_hold_s5[76]), .Z(us_tx_next[76])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i77_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i78_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_77), .D(ev_run_hold_s5[77]), .Z(us_tx_next[77])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i78_3_lut_4_lut.init = 16'hbf40;
    LUT4 n27143_bdd_4_lut_else_3_lut (.A(n14305), .B(n14306), .C(status_bit_index[0]), 
         .Z(n27906)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27143_bdd_4_lut_else_3_lut.init = 16'hacac;
    LUT4 i6962_4_lut (.A(mic_cfg_start[11]), .B(n6868), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17907)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6962_4_lut.init = 16'hcac0;
    LUT4 i14716_2_lut_2_lut_3_lut (.A(ev_fall), .B(rmw_slot[0]), .C(build_level_eff[0]), 
         .Z(n25780)) /* synthesis lut_function=(!(A+(B (C)+!B !(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(757[21:29])
    defparam i14716_2_lut_2_lut_3_lut.init = 16'h1414;
    FD1P3IX pcm_decim_count_3127__i1 (.D(n44_adj_3303), .SP(pll_clk_enable_363), 
            .CD(n18958), .CK(pll_clk), .Q(pcm_decim_count[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127__i1.GSR = "DISABLED";
    CCU2D add_2575_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n4541), .B1(n46_adj_3223), .C1(GND_net), .D1(GND_net), 
          .COUT(n24389));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2575_1.INIT0 = 16'hF000;
    defparam add_2575_1.INIT1 = 16'hdddd;
    defparam add_2575_1.INJECT1_0 = "NO";
    defparam add_2575_1.INJECT1_1 = "NO";
    LUT4 i1_2_lut_3_lut_4_lut_adj_224 (.A(wrap_s2), .B(swap_pending), .C(ws2812_settle[1]), 
         .D(n28562), .Z(pll_clk_enable_252)) /* synthesis lut_function=(A (B+!(C+!(D)))+!A !(C+!(D))) */ ;
    defparam i1_2_lut_3_lut_4_lut_adj_224.init = 16'h8f88;
    LUT4 ev_run_hold_s5_83__I_0_i65_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_64), .D(ev_run_hold_s5[64]), .Z(us_tx_next[64])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i65_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i75_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_74), .D(ev_run_hold_s5[74]), .Z(us_tx_next[74])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i75_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i79_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_78), .D(ev_run_hold_s5[78]), .Z(us_tx_next[78])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i79_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i80_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_79), .D(ev_run_hold_s5[79]), .Z(us_tx_next[79])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i80_3_lut_4_lut.init = 16'hbf40;
    LUT4 i1_2_lut_3_lut_adj_225 (.A(spi_command[0]), .B(spi_command[1]), 
         .C(n17181), .Z(spi_phase_only_N_2792)) /* synthesis lut_function=(((C)+!B)+!A) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(141[34:64])
    defparam i1_2_lut_3_lut_adj_225.init = 16'hf7f7;
    LUT4 ev_run_hold_s5_83__I_0_i81_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_80), .D(ev_run_hold_s5[80]), .Z(us_tx_next[80])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i81_3_lut_4_lut.init = 16'hbf40;
    LUT4 i1_2_lut_3_lut_adj_226 (.A(spi_command[0]), .B(spi_command[1]), 
         .C(n17181), .Z(n17183)) /* synthesis lut_function=(A+(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(157[61:83])
    defparam i1_2_lut_3_lut_adj_226.init = 16'hfefe;
    LUT4 ev_run_hold_s5_83__I_0_i82_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_81), .D(ev_run_hold_s5[81]), .Z(us_tx_next[81])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i82_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i83_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_82), .D(ev_run_hold_s5[82]), .Z(us_tx_next[82])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i83_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i84_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_83), .D(ev_run_hold_s5[83]), .Z(us_tx_next[83])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i84_3_lut_4_lut.init = 16'hbf40;
    LUT4 i2_4_lut_4_lut (.A(n17183), .B(n17198), .C(spi_command[1]), .Z(n21121)) /* synthesis lut_function=(A (B+!(C))) */ ;
    defparam i2_4_lut_4_lut.init = 16'h8a8a;
    LUT4 i2_2_lut_3_lut (.A(mic_acc_word[0]), .B(mic_acc_word[1]), .C(mic_acc_word[2]), 
         .Z(n21149)) /* synthesis lut_function=(A (B (C))) */ ;
    defparam i2_2_lut_3_lut.init = 16'h8080;
    LUT4 i3526_2_lut_3_lut (.A(mic_acc_word[0]), .B(mic_acc_word[1]), .C(mic_acc_word[2]), 
         .Z(n7025)) /* synthesis lut_function=(!(A (B (C)+!B !(C))+!A !(C))) */ ;
    defparam i3526_2_lut_3_lut.init = 16'h7878;
    LUT4 spi_frame_sequence_5__I_0_i1_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), 
         .C(status_bit_index[4]), .D(mic_acc_word[0]), .Z(mic_ram_rd_addr[0])) /* synthesis lut_function=(A (C)+!A (B (C)+!B (D))) */ ;
    defparam spi_frame_sequence_5__I_0_i1_3_lut_4_lut.init = 16'hf1e0;
    LUT4 mux_2652_i1_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), .C(n17873), 
         .D(mic_acc_state_2__N_2347[0]), .Z(mic_acc_state_2__N_750[0])) /* synthesis lut_function=(A (C (D))+!A (B (C (D))+!B ((D)+!C))) */ ;
    defparam mux_2652_i1_3_lut_4_lut.init = 16'hf101;
    LUT4 i6964_4_lut (.A(mic_cfg_start[12]), .B(n6867), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17909)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6964_4_lut.init = 16'hcac0;
    LUT4 mux_679_i16_3_lut_4_lut (.A(pending_sequence[15]), .B(accepted_sequence_spi[15]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[15])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i16_3_lut_4_lut.init = 16'hacaa;
    LUT4 spi_frame_sequence_5__I_0_i2_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), 
         .C(status_bit_index[5]), .D(mic_acc_word[1]), .Z(mic_ram_rd_addr[1])) /* synthesis lut_function=(A (C)+!A (B (C)+!B (D))) */ ;
    defparam spi_frame_sequence_5__I_0_i2_3_lut_4_lut.init = 16'hf1e0;
    FD1P3AX spi_extension_length_i0_i1 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_56), 
            .CK(spi1_sck_c), .Q(spi_extension_length[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i1.GSR = "ENABLED";
    LUT4 i6966_4_lut (.A(mic_cfg_start[13]), .B(n6866), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17911)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6966_4_lut.init = 16'hcac0;
    CCU2D mic_block_count_3130_add_4_11 (.A0(mic_block_count[9]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_block_count[10]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24249), .COUT(n24250), .S0(n76_adj_3320), 
          .S1(n75_adj_3321));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130_add_4_11.INIT0 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_11.INIT1 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_11.INJECT1_0 = "NO";
    defparam mic_block_count_3130_add_4_11.INJECT1_1 = "NO";
    LUT4 m0_lut (.Z(n28579)) /* synthesis lut_function=0, syn_instantiated=1 */ ;
    defparam m0_lut.init = 16'h0000;
    LUT4 status_next_bit_N_2770_2__bdd_4_lut_15798_4_lut (.A(status_next_index[2]), 
         .B(n27032), .C(n27038), .D(status_next_index[3]), .Z(n27059)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;
    defparam status_next_bit_N_2770_2__bdd_4_lut_15798_4_lut.init = 16'h55d8;
    LUT4 spi_frame_sequence_5__I_0_i3_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), 
         .C(status_bit_index[6]), .D(mic_acc_word[2]), .Z(mic_ram_rd_addr[2])) /* synthesis lut_function=(!(A (C)+!A (B (C)+!B !(D)))) */ ;
    defparam spi_frame_sequence_5__I_0_i3_3_lut_4_lut.init = 16'h1f0e;
    CCU2D mic_block_count_3130_add_4_9 (.A0(mic_block_count[7]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_block_count[8]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24248), .COUT(n24249), .S0(n78_adj_3319), 
          .S1(n77));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130_add_4_9.INIT0 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_9.INIT1 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_9.INJECT1_0 = "NO";
    defparam mic_block_count_3130_add_4_9.INJECT1_1 = "NO";
    LUT4 i6968_4_lut (.A(mic_cfg_start[14]), .B(n6865), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17913)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6968_4_lut.init = 16'hcac0;
    LUT4 i1_4_lut_4_lut (.A(mic_warm), .B(mic_ultrasonic), .C(n10847), 
         .D(n17232), .Z(pll_clk_enable_42)) /* synthesis lut_function=(A (C)+!A !((D)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(198[17:25])
    defparam i1_4_lut_4_lut.init = 16'ha0e4;
    LUT4 spi_frame_sequence_5__I_0_i4_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), 
         .C(spi_frame_sequence[0]), .D(mic_acc_gate[0]), .Z(mic_ram_rd_addr[3])) /* synthesis lut_function=(A (C)+!A (B (C)+!B (D))) */ ;
    defparam spi_frame_sequence_5__I_0_i4_3_lut_4_lut.init = 16'hf1e0;
    OB us_tx_pad_66 (.I(us_tx_c_66), .O(us_tx[66]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_65 (.I(us_tx_c_65), .O(us_tx[65]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_64 (.I(us_tx_c_64), .O(us_tx[64]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_63 (.I(us_tx_c_63), .O(us_tx[63]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_62 (.I(us_tx_c_62), .O(us_tx[62]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_61 (.I(us_tx_c_61), .O(us_tx[61]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_60 (.I(us_tx_c_60), .O(us_tx[60]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_59 (.I(us_tx_c_59), .O(us_tx[59]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_58 (.I(us_tx_c_58), .O(us_tx[58]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_57 (.I(us_tx_c_57), .O(us_tx[57]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_56 (.I(us_tx_c_56), .O(us_tx[56]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_55 (.I(us_tx_c_55), .O(us_tx[55]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_54 (.I(us_tx_c_54), .O(us_tx[54]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_53 (.I(us_tx_c_53), .O(us_tx[53]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_52 (.I(us_tx_c_52), .O(us_tx[52]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_51 (.I(us_tx_c_51), .O(us_tx[51]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_50 (.I(us_tx_c_50), .O(us_tx[50]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_49 (.I(us_tx_c_49), .O(us_tx[49]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_48 (.I(us_tx_c_48), .O(us_tx[48]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_47 (.I(us_tx_c_47), .O(us_tx[47]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_46 (.I(us_tx_c_46), .O(us_tx[46]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_45 (.I(us_tx_c_45), .O(us_tx[45]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_44 (.I(us_tx_c_44), .O(us_tx[44]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_43 (.I(us_tx_c_43), .O(us_tx[43]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_42 (.I(us_tx_c_42), .O(us_tx[42]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_41 (.I(us_tx_c_41), .O(us_tx[41]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_40 (.I(us_tx_c_40), .O(us_tx[40]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_39 (.I(us_tx_c_39), .O(us_tx[39]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_38 (.I(us_tx_c_38), .O(us_tx[38]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_37 (.I(us_tx_c_37), .O(us_tx[37]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_36 (.I(us_tx_c_36), .O(us_tx[36]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_35 (.I(us_tx_c_35), .O(us_tx[35]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_34 (.I(us_tx_c_34), .O(us_tx[34]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_33 (.I(us_tx_c_33), .O(us_tx[33]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_32 (.I(us_tx_c_32), .O(us_tx[32]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_31 (.I(us_tx_c_31), .O(us_tx[31]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_30 (.I(us_tx_c_30), .O(us_tx[30]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_29 (.I(us_tx_c_29), .O(us_tx[29]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_28 (.I(us_tx_c_28), .O(us_tx[28]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_27 (.I(us_tx_c_27), .O(us_tx[27]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_26 (.I(us_tx_c_26), .O(us_tx[26]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_25 (.I(us_tx_c_25), .O(us_tx[25]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_24 (.I(us_tx_c_24), .O(us_tx[24]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_23 (.I(us_tx_c_23), .O(us_tx[23]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_22 (.I(us_tx_c_22), .O(us_tx[22]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_21 (.I(us_tx_c_21), .O(us_tx[21]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_20 (.I(us_tx_c_20), .O(us_tx[20]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_19 (.I(us_tx_c_19), .O(us_tx[19]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_18 (.I(us_tx_c_18), .O(us_tx[18]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_17 (.I(us_tx_c_17), .O(us_tx[17]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_16 (.I(us_tx_c_16), .O(us_tx[16]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_15 (.I(us_tx_c_15), .O(us_tx[15]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_14 (.I(us_tx_c_14), .O(us_tx[14]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_13 (.I(us_tx_c_13), .O(us_tx[13]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_12 (.I(us_tx_c_12), .O(us_tx[12]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_11 (.I(us_tx_c_11), .O(us_tx[11]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_10 (.I(us_tx_c_10), .O(us_tx[10]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_9 (.I(us_tx_c_9), .O(us_tx[9]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_8 (.I(us_tx_c_8), .O(us_tx[8]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_7 (.I(us_tx_c_7), .O(us_tx[7]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_6 (.I(us_tx_c_6), .O(us_tx[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_5 (.I(us_tx_c_5), .O(us_tx[5]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_4 (.I(us_tx_c_4), .O(us_tx[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_3 (.I(us_tx_c_3), .O(us_tx[3]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_2 (.I(us_tx_c_2), .O(us_tx[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_1 (.I(us_tx_c_1), .O(us_tx[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB us_tx_pad_0 (.I(us_tx_c_0), .O(us_tx[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(79[24:29])
    OB rgb_data_pad (.I(rgb_data_c), .O(rgb_data));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(80[24:32])
    OB mic_clk_pad (.I(mic_clk_c), .O(mic_clk));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(81[24:31])
    OB spi_mic_miso_pad (.I(spi_mic_miso_c), .O(spi_mic_miso));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(86[24:36])
    IB fpga_clk_8m_pad (.I(fpga_clk_8m), .O(fpga_clk_8m_c));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(74[24:35])
    IB fpga_cs_n_pad (.I(fpga_cs_n), .O(fpga_cs_n_c));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(75[24:33])
    IB spi1_sck_pad (.I(spi1_sck), .O(spi1_sck_c));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(76[24:32])
    IB spi1_mosi_pad (.I(spi1_mosi), .O(spi1_mosi_c_0));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(77[24:33])
    IB mic_data_0_pad (.I(mic_data_0), .O(mic_data_0_c));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(82[24:34])
    IB mic_data_1_pad (.I(mic_data_1), .O(mic_data_1_c));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(83[24:34])
    IB spi_mic_cs_n_pad (.I(spi_mic_cs_n), .O(spi_mic_cs_n_c));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(84[24:36])
    IB spi_mic_sck_pad (.I(spi_mic_sck), .O(spi_mic_sck_c));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(85[24:35])
    LUT4 i1_2_lut_4_lut_adj_227 (.A(mic_phase[3]), .B(n32_adj_3246), .C(n27), 
         .D(pcm_decim_count[2]), .Z(n22308)) /* synthesis lut_function=(!((((D)+!C)+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_4_lut_adj_227.init = 16'h0080;
    LUT4 i1_3_lut_4_lut_4_lut (.A(mic_warm), .B(n10847), .C(mic_ultrasonic), 
         .D(mic_run_state_1__N_2410[1]), .Z(pll_clk_enable_188)) /* synthesis lut_function=(A (B+(D))+!A (C+(D))) */ ;
    defparam i1_3_lut_4_lut_4_lut.init = 16'hffd8;
    FD1P3AX spi_extension_length_i0_i2 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_56), 
            .CK(spi1_sck_c), .Q(spi_extension_length[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i2.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i3 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_56), 
            .CK(spi1_sck_c), .Q(spi_extension_length[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i3.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i4 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_56), 
            .CK(spi1_sck_c), .Q(spi_extension_length[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i4.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i5 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_56), 
            .CK(spi1_sck_c), .Q(spi_extension_length[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i5.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i6 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_56), 
            .CK(spi1_sck_c), .Q(spi_extension_length[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i6.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i7 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_56), 
            .CK(spi1_sck_c), .Q(spi_extension_length[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i7.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i8 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_64), 
            .CK(spi1_sck_c), .Q(spi_extension_length[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i8.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i9 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_64), 
            .CK(spi1_sck_c), .Q(spi_extension_length[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i9.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i10 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_64), 
            .CK(spi1_sck_c), .Q(spi_extension_length[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i10.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i11 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_64), 
            .CK(spi1_sck_c), .Q(spi_extension_length[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i11.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i12 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_64), 
            .CK(spi1_sck_c), .Q(spi_extension_length[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i12.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i13 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_64), 
            .CK(spi1_sck_c), .Q(spi_extension_length[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i13.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i14 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_64), 
            .CK(spi1_sck_c), .Q(spi_extension_length[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i14.GSR = "ENABLED";
    FD1P3AX spi_extension_length_i0_i15 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_64), 
            .CK(spi1_sck_c), .Q(spi_extension_length[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_extension_length_i0_i15.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i1 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_71), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i1.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i2 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_71), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i2.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i3 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_71), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i3.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i4 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_71), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i4.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i5 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_71), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i5.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i6 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_71), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i6.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i7 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_71), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i7.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i8 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_79), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i8.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i9 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_79), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i9.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i10 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_79), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i10.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i11 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_79), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i11.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i12 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_79), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i12.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i13 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_79), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i13.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i14 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_79), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i14.GSR = "ENABLED";
    FD1P3AX spi_frame_sequence_i0_i15 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_79), 
            .CK(spi1_sck_c), .Q(spi_frame_sequence[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_frame_sequence_i0_i15.GSR = "ENABLED";
    LUT4 i1_2_lut_4_lut_adj_228 (.A(ws2812_frame_done), .B(ws2812_frames_left[0]), 
         .C(ws2812_frames_left[1]), .D(ws2812_enable_N_2588), .Z(pll_clk_enable_87)) /* synthesis lut_function=(A (B+(C+(D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(661[13:68])
    defparam i1_2_lut_4_lut_adj_228.init = 16'hffa8;
    FD1P3AX mic_cfg_hold_spi_i0_i1 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_85), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i1.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i2 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_85), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i2.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i3 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_85), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i3.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i4 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_85), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i4.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i5 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_85), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i5.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i6 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_85), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i6.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i8 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_93), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i8.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i9 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_93), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i9.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i10 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_93), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i10.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i11 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_93), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i11.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i12 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_93), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i12.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i13 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_93), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i13.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i14 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_93), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i14.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i15 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_93), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i15.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i16 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_101), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[16])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i16.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i17 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_101), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[17])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i17.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i18 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_101), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[18])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i18.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i19 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_101), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[19])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i19.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i20 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_101), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[20])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i20.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i21 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_101), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[21])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i21.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i22 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_101), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[22])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i22.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i23 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_101), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[23])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i23.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i24 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_109), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[24])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i24.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i25 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_109), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[25])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i25.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i26 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_109), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[26])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i26.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i27 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_109), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[27])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i27.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i28 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_109), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[28])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i28.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i29 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_109), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[29])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i29.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i30 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_109), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[30])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i30.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i31 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_109), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[31])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i31.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i32 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_117), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[32])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i32.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i33 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_117), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[33])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i33.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i34 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_117), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[34])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i34.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i35 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_117), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[35])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i35.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i36 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_117), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[36])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i36.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i37 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_117), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[37])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i37.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i38 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_117), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[38])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i38.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i39 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_117), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[39])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i39.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i40 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_124), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[40])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i40.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i41 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_124), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[41])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i41.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i42 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_124), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[42])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i42.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i43 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_124), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[43])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i43.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i44 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_124), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[44])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i44.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i45 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_124), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[45])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i45.GSR = "DISABLED";
    FD1P3AX mic_cfg_hold_spi_i0_i46 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_124), 
            .CK(spi1_sck_c), .Q(mic_cfg_hold_spi[46])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_hold_spi_i0_i46.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i1 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_131), 
            .CK(spi1_sck_c), .Q(rgb_values[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i1.GSR = "DISABLED";
    LUT4 spi_frame_sequence_5__I_0_i5_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), 
         .C(spi_frame_sequence[1]), .D(mic_acc_gate[1]), .Z(mic_ram_rd_addr[4])) /* synthesis lut_function=(A (C)+!A (B (C)+!B (D))) */ ;
    defparam spi_frame_sequence_5__I_0_i5_3_lut_4_lut.init = 16'hf1e0;
    FD1P3AX rgb_values_i0_i2 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_131), 
            .CK(spi1_sck_c), .Q(rgb_values[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i2.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i3 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_131), 
            .CK(spi1_sck_c), .Q(rgb_values[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i3.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i4 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_131), 
            .CK(spi1_sck_c), .Q(rgb_values[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i4.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i5 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_131), 
            .CK(spi1_sck_c), .Q(rgb_values[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i5.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i6 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_131), 
            .CK(spi1_sck_c), .Q(rgb_values[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i6.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i7 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_131), 
            .CK(spi1_sck_c), .Q(rgb_values[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i7.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i8 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_139), 
            .CK(spi1_sck_c), .Q(rgb_values[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i8.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i9 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_139), 
            .CK(spi1_sck_c), .Q(rgb_values[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i9.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i10 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_139), 
            .CK(spi1_sck_c), .Q(rgb_values[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i10.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i11 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_139), 
            .CK(spi1_sck_c), .Q(rgb_values[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i11.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i12 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_139), 
            .CK(spi1_sck_c), .Q(rgb_values[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i12.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i13 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_139), 
            .CK(spi1_sck_c), .Q(rgb_values[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i13.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i14 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_139), 
            .CK(spi1_sck_c), .Q(rgb_values[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i14.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i15 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_139), 
            .CK(spi1_sck_c), .Q(rgb_values[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i15.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i16 (.D(spi1_mosi_c_0), .SP(spi1_sck_c_enable_147), 
            .CK(spi1_sck_c), .Q(rgb_values[16])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i16.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i17 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_147), 
            .CK(spi1_sck_c), .Q(rgb_values[17])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i17.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i18 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_147), 
            .CK(spi1_sck_c), .Q(rgb_values[18])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i18.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i19 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_147), 
            .CK(spi1_sck_c), .Q(rgb_values[19])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i19.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i20 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_147), 
            .CK(spi1_sck_c), .Q(rgb_values[20])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i20.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i21 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_147), 
            .CK(spi1_sck_c), .Q(rgb_values[21])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i21.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i22 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_147), 
            .CK(spi1_sck_c), .Q(rgb_values[22])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i22.GSR = "DISABLED";
    FD1P3AX rgb_values_i0_i23 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_147), 
            .CK(spi1_sck_c), .Q(rgb_values[23])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_i0_i23.GSR = "DISABLED";
    FD1P3AX mod_level_spi_i0_i1 (.D(spi_compact_data[1]), .SP(spi1_sck_c_enable_148), 
            .CK(spi1_sck_c), .Q(mod_level_spi[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mod_level_spi_i0_i1.GSR = "DISABLED";
    LUT4 i1_3_lut_4_lut_4_lut_adj_229 (.A(mic_warm), .B(n10847), .C(mic_run_state_1__N_2410[1]), 
         .D(mic_ultrasonic), .Z(pll_clk_enable_12)) /* synthesis lut_function=(A (B)+!A (C+(D))) */ ;
    defparam i1_3_lut_4_lut_4_lut_adj_229.init = 16'hddd8;
    FD1P3IX mic_window_count__i1 (.D(n10904), .SP(pll_clk_enable_101), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_window_count[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_window_count__i1.GSR = "DISABLED";
    FD1P3IX mic_window_count__i2 (.D(n36), .SP(pll_clk_enable_101), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_window_count[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_window_count__i2.GSR = "DISABLED";
    FD1P3IX mic_window_count__i3 (.D(n10906), .SP(pll_clk_enable_101), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_window_count[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_window_count__i3.GSR = "DISABLED";
    FD1P3IX mic_window_count__i4 (.D(n10907), .SP(pll_clk_enable_101), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_window_count[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_window_count__i4.GSR = "DISABLED";
    FD1P3IX mic_window_count__i5 (.D(n10908), .SP(pll_clk_enable_101), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_window_count[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_window_count__i5.GSR = "DISABLED";
    FD1P3IX mic_window_count__i6 (.D(n10909), .SP(pll_clk_enable_101), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_window_count[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_window_count__i6.GSR = "DISABLED";
    FD1P3IX mod_settle__i1 (.D(n16474), .SP(frame_req_N_2710), .CD(n15732), 
            .CK(pll_clk), .Q(mod_settle[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mod_settle__i1.GSR = "DISABLED";
    LUT4 i6970_4_lut (.A(mic_cfg_start[15]), .B(n6864), .C(n17882), .D(mic_run_state_1__N_2410[1]), 
         .Z(n17915)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(974[9] 1015[16])
    defparam i6970_4_lut.init = 16'hcac0;
    LUT4 equal_1620_i16_2_lut_3_lut_4_lut (.A(spi_byte_count[6]), .B(spi_byte_count[7]), 
         .C(spi_byte_count[8]), .D(n25444), .Z(n16_adj_3349)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(458[97:138])
    defparam equal_1620_i16_2_lut_3_lut_4_lut.init = 16'hfffe;
    FD1P3IX mod_settle__i2 (.D(n16476), .SP(frame_req_N_2710), .CD(n15732), 
            .CK(pll_clk), .Q(mod_settle[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mod_settle__i2.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync1_i1 (.D(pcm_rd_ptr_spi[1]), .CK(pll_clk), .Q(pcm_rd_sync1[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync1_i1.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync1_i2 (.D(pcm_rd_ptr_spi[2]), .CK(pll_clk), .Q(pcm_rd_sync1[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync1_i2.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync1_i3 (.D(pcm_rd_ptr_spi[3]), .CK(pll_clk), .Q(pcm_rd_sync1[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync1_i3.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync1_i4 (.D(pcm_rd_ptr_spi[4]), .CK(pll_clk), .Q(pcm_rd_sync1[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync1_i4.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync1_i5 (.D(pcm_rd_ptr_spi[5]), .CK(pll_clk), .Q(pcm_rd_sync1[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync1_i5.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync2_i1 (.D(pcm_rd_sync1[1]), .CK(pll_clk), .Q(pcm_rd_sync2[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync2_i1.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync2_i2 (.D(pcm_rd_sync1[2]), .CK(pll_clk), .Q(pcm_rd_sync2[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync2_i2.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync2_i3 (.D(pcm_rd_sync1[3]), .CK(pll_clk), .Q(pcm_rd_sync2[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync2_i3.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync2_i4 (.D(pcm_rd_sync1[4]), .CK(pll_clk), .Q(pcm_rd_sync2[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync2_i4.GSR = "DISABLED";
    FD1S3AX pcm_rd_sync2_i5 (.D(pcm_rd_sync1[5]), .CK(pll_clk), .Q(pcm_rd_sync2[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(583[12] 586[8])
    defparam pcm_rd_sync2_i5.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync1_spi_i1 (.D(pcm_wr_ptr[1]), .CK(spi1_sck_c), .Q(pcm_wr_sync1_spi[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync1_spi_i1.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync1_spi_i2 (.D(pcm_wr_ptr[2]), .CK(spi1_sck_c), .Q(pcm_wr_sync1_spi[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync1_spi_i2.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync1_spi_i3 (.D(pcm_wr_ptr[3]), .CK(spi1_sck_c), .Q(pcm_wr_sync1_spi[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync1_spi_i3.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync1_spi_i4 (.D(pcm_wr_ptr[4]), .CK(spi1_sck_c), .Q(pcm_wr_sync1_spi[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync1_spi_i4.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync1_spi_i5 (.D(pcm_wr_ptr[5]), .CK(spi1_sck_c), .Q(pcm_wr_sync1_spi[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync1_spi_i5.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync2_spi_i1 (.D(pcm_wr_sync1_spi[1]), .CK(spi1_sck_c), 
            .Q(pcm_wr_sync2_spi[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync2_spi_i1.GSR = "DISABLED";
    FD1P3IX mod_settle__i3 (.D(n3639), .SP(pll_clk_enable_102), .CD(n10838), 
            .CK(pll_clk), .Q(mod_settle[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mod_settle__i3.GSR = "DISABLED";
    CCU2D mic_block_count_3130_add_4_7 (.A0(mic_block_count[5]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_block_count[6]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24247), .COUT(n24248), .S0(n80), 
          .S1(n79));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130_add_4_7.INIT0 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_7.INIT1 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_7.INJECT1_0 = "NO";
    defparam mic_block_count_3130_add_4_7.INJECT1_1 = "NO";
    LUT4 i9482_2_lut_3_lut_4_lut (.A(spi_channel_page), .B(spi_command[0]), 
         .C(spi_command[1]), .D(n17181), .Z(staging_wr_page)) /* synthesis lut_function=(A (((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(147[35:75])
    defparam i9482_2_lut_3_lut_4_lut.init = 16'haa2a;
    LUT4 spi_frame_sequence_5__I_0_i6_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), 
         .C(spi_frame_sequence[2]), .D(mic_acc_gate[2]), .Z(mic_ram_rd_addr[5])) /* synthesis lut_function=(A (C)+!A (B (C)+!B (D))) */ ;
    defparam spi_frame_sequence_5__I_0_i6_3_lut_4_lut.init = 16'hf1e0;
    LUT4 spi_frame_sequence_5__I_0_i7_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), 
         .C(spi_frame_sequence[3]), .D(mic_acc_gate[3]), .Z(mic_ram_rd_addr[6])) /* synthesis lut_function=(A (C)+!A (B (C)+!B (D))) */ ;
    defparam spi_frame_sequence_5__I_0_i7_3_lut_4_lut.init = 16'hf1e0;
    FD1S3AX pcm_wr_sync2_spi_i2 (.D(pcm_wr_sync1_spi[2]), .CK(spi1_sck_c), 
            .Q(pcm_wr_sync2_spi[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync2_spi_i2.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync2_spi_i3 (.D(pcm_wr_sync1_spi[3]), .CK(spi1_sck_c), 
            .Q(pcm_wr_sync2_spi[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync2_spi_i3.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync2_spi_i4 (.D(pcm_wr_sync1_spi[4]), .CK(spi1_sck_c), 
            .Q(pcm_wr_sync2_spi[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync2_spi_i4.GSR = "DISABLED";
    FD1S3AX pcm_wr_sync2_spi_i5 (.D(pcm_wr_sync1_spi[5]), .CK(spi1_sck_c), 
            .Q(pcm_wr_sync2_spi[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_wr_sync2_spi_i5.GSR = "DISABLED";
    FD1P3AX pcm_rd_ptr_spi_i1 (.D(pcm_rd_ptr_spi_5__N_1626[1]), .SP(spi1_sck_c_enable_153), 
            .CK(spi1_sck_c), .Q(pcm_rd_ptr_spi[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_rd_ptr_spi_i1.GSR = "DISABLED";
    FD1P3AX pcm_rd_ptr_spi_i2 (.D(pcm_rd_ptr_spi_5__N_1626[2]), .SP(spi1_sck_c_enable_153), 
            .CK(spi1_sck_c), .Q(pcm_rd_ptr_spi[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_rd_ptr_spi_i2.GSR = "DISABLED";
    FD1P3AX pcm_rd_ptr_spi_i3 (.D(pcm_rd_ptr_spi_5__N_1626[3]), .SP(spi1_sck_c_enable_153), 
            .CK(spi1_sck_c), .Q(pcm_rd_ptr_spi[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_rd_ptr_spi_i3.GSR = "DISABLED";
    FD1P3AX pcm_rd_ptr_spi_i4 (.D(pcm_rd_ptr_spi_5__N_1626[4]), .SP(spi1_sck_c_enable_153), 
            .CK(spi1_sck_c), .Q(pcm_rd_ptr_spi[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_rd_ptr_spi_i4.GSR = "DISABLED";
    FD1P3AX pcm_rd_ptr_spi_i5 (.D(pcm_rd_ptr_spi_5__N_1626[5]), .SP(spi1_sck_c_enable_153), 
            .CK(spi1_sck_c), .Q(pcm_rd_ptr_spi[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(591[12] 598[8])
    defparam pcm_rd_ptr_spi_i5.GSR = "DISABLED";
    FD1S3AX phase_frac_i1 (.D(phase_frac_sum[1]), .CK(pll_clk), .Q(phase_frac[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i1.GSR = "DISABLED";
    FD1S3AX phase_frac_i2 (.D(phase_frac_sum[2]), .CK(pll_clk), .Q(phase_frac[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i2.GSR = "DISABLED";
    FD1S3AX phase_frac_i3 (.D(phase_frac_sum[3]), .CK(pll_clk), .Q(phase_frac[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i3.GSR = "DISABLED";
    FD1S3AX phase_frac_i4 (.D(phase_frac_sum[4]), .CK(pll_clk), .Q(phase_frac[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i4.GSR = "DISABLED";
    FD1S3AX phase_frac_i5 (.D(phase_frac_sum[5]), .CK(pll_clk), .Q(phase_frac[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i5.GSR = "DISABLED";
    FD1S3AX phase_frac_i6 (.D(phase_frac_sum[6]), .CK(pll_clk), .Q(phase_frac[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i6.GSR = "DISABLED";
    FD1S3AX phase_frac_i7 (.D(phase_frac_sum[7]), .CK(pll_clk), .Q(phase_frac[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i7.GSR = "DISABLED";
    FD1S3AX phase_frac_i8 (.D(phase_frac_sum[8]), .CK(pll_clk), .Q(phase_frac[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i8.GSR = "DISABLED";
    FD1S3AX phase_frac_i9 (.D(phase_frac_sum[9]), .CK(pll_clk), .Q(phase_frac[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i9.GSR = "DISABLED";
    FD1S3AX phase_frac_i10 (.D(phase_frac_sum[10]), .CK(pll_clk), .Q(phase_frac[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i10.GSR = "DISABLED";
    FD1S3AX phase_frac_i11 (.D(phase_frac_sum[11]), .CK(pll_clk), .Q(phase_frac[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i11.GSR = "DISABLED";
    FD1S3AX phase_frac_i12 (.D(phase_frac_sum[12]), .CK(pll_clk), .Q(phase_frac[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i12.GSR = "DISABLED";
    FD1S3AX phase_frac_i13 (.D(phase_frac_sum[13]), .CK(pll_clk), .Q(phase_frac[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i13.GSR = "DISABLED";
    FD1S3AX phase_frac_i14 (.D(phase_frac_sum[14]), .CK(pll_clk), .Q(phase_frac[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i14.GSR = "DISABLED";
    FD1S3AX phase_frac_i15 (.D(phase_frac_sum[15]), .CK(pll_clk), .Q(phase_frac[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i15.GSR = "DISABLED";
    FD1S3AX phase_frac_i16 (.D(phase_frac_sum[16]), .CK(pll_clk), .Q(phase_frac[16])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i16.GSR = "DISABLED";
    FD1S3AX phase_frac_i17 (.D(phase_frac_sum[17]), .CK(pll_clk), .Q(phase_frac[17])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i17.GSR = "DISABLED";
    FD1S3AX phase_frac_i18 (.D(phase_frac_sum[18]), .CK(pll_clk), .Q(phase_frac[18])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i18.GSR = "DISABLED";
    FD1S3AX phase_frac_i19 (.D(phase_frac_sum[19]), .CK(pll_clk), .Q(phase_frac[19])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i19.GSR = "DISABLED";
    FD1S3AX phase_frac_i20 (.D(phase_frac_sum[20]), .CK(pll_clk), .Q(phase_frac[20])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i20.GSR = "DISABLED";
    FD1S3AX phase_frac_i21 (.D(phase_frac_sum[21]), .CK(pll_clk), .Q(phase_frac[21])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i21.GSR = "DISABLED";
    FD1S3AX phase_frac_i22 (.D(phase_frac_sum[22]), .CK(pll_clk), .Q(phase_frac[22])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i22.GSR = "DISABLED";
    FD1S3AX phase_frac_i23 (.D(phase_frac_sum[23]), .CK(pll_clk), .Q(phase_frac[23])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam phase_frac_i23.GSR = "DISABLED";
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15838_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[38]), .C(status_hold[39]), .D(status_next_index[1]), 
         .Z(n27263)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15838_4_lut_4_lut.init = 16'h55d8;
    CCU2D mic_block_count_3130_add_4_5 (.A0(mic_block_count[3]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_block_count[4]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24246), .COUT(n24247), .S0(n82), 
          .S1(n81));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130_add_4_5.INIT0 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_5.INIT1 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_5.INJECT1_0 = "NO";
    defparam mic_block_count_3130_add_4_5.INJECT1_1 = "NO";
    CCU2D mic_block_count_3130_add_4_3 (.A0(mic_block_count[1]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_block_count[2]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24245), .COUT(n24246), .S0(n84), 
          .S1(n83));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130_add_4_3.INIT0 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_3.INIT1 = 16'hfaaa;
    defparam mic_block_count_3130_add_4_3.INJECT1_0 = "NO";
    defparam mic_block_count_3130_add_4_3.INJECT1_1 = "NO";
    CCU2D mic_block_count_3130_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_block_count[0]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .COUT(n24245), .S1(n85));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130_add_4_1.INIT0 = 16'hF000;
    defparam mic_block_count_3130_add_4_1.INIT1 = 16'h0555;
    defparam mic_block_count_3130_add_4_1.INJECT1_0 = "NO";
    defparam mic_block_count_3130_add_4_1.INJECT1_1 = "NO";
    CCU2D add_2526_8 (.A0(spi1_mosi_c_0), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24244), .S0(n12090));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(448[33] 451[86])
    defparam add_2526_8.INIT0 = 16'h5aaa;
    defparam add_2526_8.INIT1 = 16'h0000;
    defparam add_2526_8.INJECT1_0 = "NO";
    defparam add_2526_8.INJECT1_1 = "NO";
    CCU2D add_2526_6 (.A0(spi_extension_length[6]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(spi_extension_length[7]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24243), .COUT(n24244), .S0(n12094), .S1(n12092));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(448[33] 451[86])
    defparam add_2526_6.INIT0 = 16'h5aaa;
    defparam add_2526_6.INIT1 = 16'h5aaa;
    defparam add_2526_6.INJECT1_0 = "NO";
    defparam add_2526_6.INJECT1_1 = "NO";
    CCU2D add_2526_4 (.A0(spi_extension_length[4]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(spi_extension_length[5]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24242), .COUT(n24243), .S0(n12098), .S1(n12096));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(448[33] 451[86])
    defparam add_2526_4.INIT0 = 16'h5aaa;
    defparam add_2526_4.INIT1 = 16'h5aaa;
    defparam add_2526_4.INJECT1_0 = "NO";
    defparam add_2526_4.INJECT1_1 = "NO";
    FD1P3JX pcm_read_count_latched_spi_i0_i4 (.D(pcm_count_spi[4]), .SP(spi1_sck_c_enable_164), 
            .PD(n18006), .CK(spi1_sck_c), .Q(pcm_read_count_latched_spi[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam pcm_read_count_latched_spi_i0_i4.GSR = "DISABLED";
    CCU2D add_2526_2 (.A0(spi_extension_length[2]), .B0(expected_next_8__N_1406[3]), 
          .C0(GND_net), .D0(GND_net), .A1(spi_extension_length[3]), .B1(expected_next_8__N_1406[3]), 
          .C1(GND_net), .D1(GND_net), .COUT(n24242), .S1(n12100));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(448[33] 451[86])
    defparam add_2526_2.INIT0 = 16'h7000;
    defparam add_2526_2.INIT1 = 16'h5666;
    defparam add_2526_2.INJECT1_0 = "NO";
    defparam add_2526_2.INJECT1_1 = "NO";
    FD1P3IX pcm_read_count_latched_spi_i0_i3 (.D(pcm_count_spi[3]), .SP(spi1_sck_c_enable_164), 
            .CD(n18006), .CK(spi1_sck_c), .Q(pcm_read_count_latched_spi[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam pcm_read_count_latched_spi_i0_i3.GSR = "DISABLED";
    FD1P3IX pcm_read_count_latched_spi_i0_i2 (.D(pcm_count_spi[2]), .SP(spi1_sck_c_enable_164), 
            .CD(n18006), .CK(spi1_sck_c), .Q(pcm_read_count_latched_spi[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam pcm_read_count_latched_spi_i0_i2.GSR = "DISABLED";
    FD1P3IX pcm_read_count_latched_spi_i0_i1 (.D(pcm_count_spi[1]), .SP(spi1_sck_c_enable_164), 
            .CD(n18006), .CK(spi1_sck_c), .Q(pcm_read_count_latched_spi[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam pcm_read_count_latched_spi_i0_i1.GSR = "DISABLED";
    FD1P3IX pending_mod_level__i1 (.D(feed_q[1]), .SP(pll_clk_enable_129), 
            .CD(n13791), .CK(pll_clk), .Q(pending_mod_level[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_mod_level__i1.GSR = "DISABLED";
    FD1P3IX pending_mod_level__i2 (.D(feed_q[2]), .SP(pll_clk_enable_129), 
            .CD(n13791), .CK(pll_clk), .Q(pending_mod_level[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_mod_level__i2.GSR = "DISABLED";
    FD1P3IX pending_mod_level__i3 (.D(feed_q[3]), .SP(pll_clk_enable_129), 
            .CD(n13791), .CK(pll_clk), .Q(pending_mod_level[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_mod_level__i3.GSR = "DISABLED";
    FD1P3IX pending_mod_level__i4 (.D(feed_q[4]), .SP(pll_clk_enable_129), 
            .CD(n13791), .CK(pll_clk), .Q(pending_mod_level[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_mod_level__i4.GSR = "DISABLED";
    FD1P3IX pending_mod_level__i5 (.D(feed_q[5]), .SP(pll_clk_enable_129), 
            .CD(n13791), .CK(pll_clk), .Q(pending_mod_level[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_mod_level__i5.GSR = "DISABLED";
    FD1P3IX pending_mod_level__i6 (.D(feed_q[6]), .SP(pll_clk_enable_129), 
            .CD(n13791), .CK(pll_clk), .Q(pending_mod_level[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_mod_level__i6.GSR = "DISABLED";
    FD1P3IX pending_mod_level__i7 (.D(feed_q[7]), .SP(pll_clk_enable_129), 
            .CD(n13791), .CK(pll_clk), .Q(pending_mod_level[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_mod_level__i7.GSR = "DISABLED";
    LUT4 n20469_bdd_2_lut_3_lut_4_lut (.A(spi_byte_count[6]), .B(spi_byte_count[7]), 
         .C(spi_byte_count[8]), .D(n27800), .Z(n27801)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(458[97:138])
    defparam n20469_bdd_2_lut_3_lut_4_lut.init = 16'hfffe;
    LUT4 spi_frame_sequence_5__I_0_i8_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), 
         .C(spi_frame_sequence[4]), .D(mic_acc_gate[4]), .Z(mic_ram_rd_addr[7])) /* synthesis lut_function=(A (C)+!A (B (C)+!B (D))) */ ;
    defparam spi_frame_sequence_5__I_0_i8_3_lut_4_lut.init = 16'hf1e0;
    LUT4 spi_frame_sequence_5__I_0_i9_3_lut_4_lut (.A(mic_acc_state[0]), .B(n18760), 
         .C(spi_frame_sequence[5]), .D(mic_acc_gate[5]), .Z(mic_ram_rd_addr[8])) /* synthesis lut_function=(A (C)+!A (B (C)+!B (D))) */ ;
    defparam spi_frame_sequence_5__I_0_i9_3_lut_4_lut.init = 16'hf1e0;
    LUT4 i14849_2_lut (.A(mic_cfg_settle[1]), .B(mic_cfg_settle[0]), .Z(n25923)) /* synthesis lut_function=(A (B)+!A !(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(275[17:31])
    defparam i14849_2_lut.init = 16'h9999;
    LUT4 i9769_4_lut (.A(ev_rd_data[24]), .B(ev_in_clear), .C(ev_ch_hi_3), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[24])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9769_4_lut.init = 16'h1222;
    LUT4 i2_3_lut_adj_230 (.A(accepted_update_flags_spi[0]), .B(frame_req_mod_N_2752), 
         .C(n17044), .Z(pll_clk_enable_7)) /* synthesis lut_function=(A (B+(C))+!A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(694[18] 704[12])
    defparam i2_3_lut_adj_230.init = 16'hecec;
    LUT4 i9485_2_lut (.A(mic_lo_n_next_6__N_648[0]), .B(n13_adj_3231), .Z(mic_lo_n_next[0])) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(230[33:79])
    defparam i9485_2_lut.init = 16'h8888;
    LUT4 i1_2_lut_3_lut_4_lut_adj_231 (.A(spi_byte_count[6]), .B(spi_byte_count[7]), 
         .C(spi_byte_count[8]), .D(spi_byte_count[5]), .Z(n17216)) /* synthesis lut_function=(A+(B+(C+!(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(458[97:138])
    defparam i1_2_lut_3_lut_4_lut_adj_231.init = 16'hfeff;
    LUT4 i1_2_lut_4_lut_adj_232 (.A(pll_clk_enable_589), .B(mic_run_state_1__N_2410[1]), 
         .C(mic_acc_busy_N_2292), .D(n18737), .Z(pll_clk_enable_526)) /* synthesis lut_function=(A+(B+!((D)+!C))) */ ;
    defparam i1_2_lut_4_lut_adj_232.init = 16'heefe;
    LUT4 ev_run_hold_s5_83__I_0_i66_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_65), .D(ev_run_hold_s5[65]), .Z(us_tx_next[65])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i66_3_lut_4_lut.init = 16'hbf40;
    LUT4 i14851_4_lut (.A(mic_cfg_settle[3]), .B(mic_cfg_settle[2]), .C(mic_cfg_settle[1]), 
         .D(mic_cfg_settle[0]), .Z(n25925)) /* synthesis lut_function=(A (B+(C+(D)))+!A !(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(275[17:31])
    defparam i14851_4_lut.init = 16'haaa9;
    LUT4 i6969_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[14]), 
         .D(n17913), .Z(n17914)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6969_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_679_i15_3_lut_4_lut (.A(pending_sequence[14]), .B(accepted_sequence_spi[14]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[14])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i15_3_lut_4_lut.init = 16'hacaa;
    CCU2D mic_lo_n_6__I_0_7 (.A0(mic_lo_n[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_lo_n[6]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24239), .S0(mic_lo_n_next_6__N_648[5]), 
          .S1(mic_lo_n_next_6__N_648[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(230[62:79])
    defparam mic_lo_n_6__I_0_7.INIT0 = 16'h5aaa;
    defparam mic_lo_n_6__I_0_7.INIT1 = 16'h5aaa;
    defparam mic_lo_n_6__I_0_7.INJECT1_0 = "NO";
    defparam mic_lo_n_6__I_0_7.INJECT1_1 = "NO";
    CCU2D mic_lo_n_6__I_0_5 (.A0(mic_lo_n[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_lo_n[4]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24238), .COUT(n24239), .S0(mic_lo_n_next_6__N_648[3]), 
          .S1(mic_lo_n_next_6__N_648[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(230[62:79])
    defparam mic_lo_n_6__I_0_5.INIT0 = 16'h5aaa;
    defparam mic_lo_n_6__I_0_5.INIT1 = 16'h5aaa;
    defparam mic_lo_n_6__I_0_5.INJECT1_0 = "NO";
    defparam mic_lo_n_6__I_0_5.INJECT1_1 = "NO";
    CCU2D mic_lo_n_6__I_0_3 (.A0(mic_lo_n[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_lo_n[2]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24237), .COUT(n24238), .S0(mic_lo_n_next_6__N_648[1]), 
          .S1(mic_lo_n_next_6__N_648[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(230[62:79])
    defparam mic_lo_n_6__I_0_3.INIT0 = 16'h5aaa;
    defparam mic_lo_n_6__I_0_3.INIT1 = 16'h5aaa;
    defparam mic_lo_n_6__I_0_3.INJECT1_0 = "NO";
    defparam mic_lo_n_6__I_0_3.INJECT1_1 = "NO";
    CCU2D mic_lo_n_6__I_0_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_lo_n[0]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .COUT(n24237), .S1(mic_lo_n_next_6__N_648[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(230[62:79])
    defparam mic_lo_n_6__I_0_1.INIT0 = 16'hF000;
    defparam mic_lo_n_6__I_0_1.INIT1 = 16'h5555;
    defparam mic_lo_n_6__I_0_1.INJECT1_0 = "NO";
    defparam mic_lo_n_6__I_0_1.INJECT1_1 = "NO";
    LUT4 i4_2_lut (.A(spi_version[2]), .B(spi_version[7]), .Z(n12)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(550[34:54])
    defparam i4_2_lut.init = 16'heeee;
    LUT4 i6971_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[15]), 
         .D(n17915), .Z(n17916)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6971_3_lut_4_lut.init = 16'hf780;
    LUT4 ev_run_hold_s5_83__I_0_i67_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_66), .D(ev_run_hold_s5[66]), .Z(us_tx_next[66])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i67_3_lut_4_lut.init = 16'hbf40;
    CCU2D add_2584_9 (.A0(\mic_acc_q[1] [6]), .B0(n46_adj_3223), .C0(n4570), 
          .D0(GND_net), .A1(\mic_acc_q[1] [7]), .B1(n46_adj_3223), .C1(n4570), 
          .D1(GND_net), .CIN(n24376), .S0(n5752), .S1(n5751));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2584_9.INIT0 = 16'hd212;
    defparam add_2584_9.INIT1 = 16'hd212;
    defparam add_2584_9.INJECT1_0 = "NO";
    defparam add_2584_9.INJECT1_1 = "NO";
    LUT4 i6941_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[0]), 
         .D(n17885), .Z(n17886)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6941_3_lut_4_lut.init = 16'hf780;
    CCU2D add_2584_7 (.A0(\mic_acc_q[1] [4]), .B0(n46_adj_3223), .C0(n4570), 
          .D0(GND_net), .A1(\mic_acc_q[1] [5]), .B1(n46_adj_3223), .C1(n4570), 
          .D1(GND_net), .CIN(n24375), .COUT(n24376), .S0(n5754), .S1(n5753));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2584_7.INIT0 = 16'hd212;
    defparam add_2584_7.INIT1 = 16'hd212;
    defparam add_2584_7.INJECT1_0 = "NO";
    defparam add_2584_7.INJECT1_1 = "NO";
    LUT4 i9768_4_lut (.A(ev_rd_data[25]), .B(ev_in_clear), .C(ev_ch_hi_3), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[25])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9768_4_lut.init = 16'h1222;
    LUT4 i28_1_lut (.A(fpga_cs_n_c), .Z(fpga_cs_n_N_2472)) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i28_1_lut.init = 16'h5555;
    CCU2D add_2584_5 (.A0(\mic_acc_q[1] [2]), .B0(n46_adj_3223), .C0(n4570), 
          .D0(GND_net), .A1(\mic_acc_q[1] [3]), .B1(n46_adj_3223), .C1(n4570), 
          .D1(GND_net), .CIN(n24374), .COUT(n24375), .S0(n5756), .S1(n5755));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2584_5.INIT0 = 16'hd212;
    defparam add_2584_5.INIT1 = 16'hd212;
    defparam add_2584_5.INJECT1_0 = "NO";
    defparam add_2584_5.INJECT1_1 = "NO";
    LUT4 i1_2_lut_4_lut_adj_233 (.A(mic_acc_busy_N_2292), .B(pll_clk_enable_589), 
         .C(mic_run_state_1__N_2410[1]), .D(mic_gate_active_N_2306), .Z(pll_clk_enable_232)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i1_2_lut_4_lut_adj_233.init = 16'hfffe;
    LUT4 i9767_4_lut (.A(ev_rd_data[26]), .B(ev_in_clear), .C(ev_ch_hi_3), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[26])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9767_4_lut.init = 16'h1222;
    LUT4 i1_2_lut_adj_234 (.A(mic_warm), .B(n92), .Z(mic_bc_valid_N_2628)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_adj_234.init = 16'h4444;
    LUT4 i1_4_lut_adj_235 (.A(mic_phase[0]), .B(mic_phase[3]), .C(n17018), 
         .D(n109), .Z(n92)) /* synthesis lut_function=(!(((C+!(D))+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_4_lut_adj_235.init = 16'h0800;
    LUT4 i9766_4_lut (.A(ev_rd_data[27]), .B(ev_in_clear), .C(ev_ch_hi_3), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[27])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9766_4_lut.init = 16'h1222;
    CCU2D add_2584_3 (.A0(\mic_acc_q[1] [0]), .B0(n46_adj_3223), .C0(n4570), 
          .D0(GND_net), .A1(\mic_acc_q[1] [1]), .B1(n46_adj_3223), .C1(n4570), 
          .D1(GND_net), .CIN(n24373), .COUT(n24374), .S0(n5758), .S1(n5757));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2584_3.INIT0 = 16'hd121;
    defparam add_2584_3.INIT1 = 16'hd212;
    defparam add_2584_3.INJECT1_0 = "NO";
    defparam add_2584_3.INJECT1_1 = "NO";
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15753_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[18]), .C(status_hold[19]), .D(status_next_index[1]), 
         .Z(n27179)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15753_4_lut_4_lut.init = 16'h55d8;
    CCU2D add_2584_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n4570), .B1(n46_adj_3223), .C1(GND_net), .D1(GND_net), 
          .COUT(n24373));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam add_2584_1.INIT0 = 16'hF000;
    defparam add_2584_1.INIT1 = 16'hdddd;
    defparam add_2584_1.INJECT1_0 = "NO";
    defparam add_2584_1.INJECT1_1 = "NO";
    LUT4 i9765_4_lut (.A(ev_rd_data[28]), .B(ev_in_clear), .C(ev_ch_hi_3), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[28])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9765_4_lut.init = 16'h1222;
    FD1P3IX mic_block_count_3130__i1 (.D(n84), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i1.GSR = "DISABLED";
    FD1P3IX mic_block_count_3130__i2 (.D(n83), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i2.GSR = "DISABLED";
    FD1P3JX mic_lo_n_i5 (.D(mic_lo_n_next[5]), .SP(pll_clk_enable_587), 
            .PD(n22167), .CK(pll_clk), .Q(mic_lo_n[5])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_lo_n_i5.GSR = "DISABLED";
    LUT4 i9764_4_lut (.A(ev_rd_data[29]), .B(ev_in_clear), .C(ev_ch_hi_3), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[29])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9764_4_lut.init = 16'h1222;
    LUT4 i1_2_lut_3_lut_adj_236 (.A(mic_acc_state[0]), .B(mic_acc_state[1]), 
         .C(mic_acc_state[2]), .Z(n5_adj_3316)) /* synthesis lut_function=(((C)+!B)+!A) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_3_lut_adj_236.init = 16'hf7f7;
    FD1P3IX mic_block_count_3130__i3 (.D(n82), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i3.GSR = "DISABLED";
    CCU2D pcm_acc_9__I_0_11 (.A0(pcm_acc[9]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24236), .S0(pcm_acc_next[9]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(219[31:59])
    defparam pcm_acc_9__I_0_11.INIT0 = 16'h5aaa;
    defparam pcm_acc_9__I_0_11.INIT1 = 16'h0000;
    defparam pcm_acc_9__I_0_11.INJECT1_0 = "NO";
    defparam pcm_acc_9__I_0_11.INJECT1_1 = "NO";
    LUT4 i10039_4_lut (.A(wrap_s2), .B(ev_fall_N_2693), .C(swap_pending), 
         .D(n4_adj_3250), .Z(swap_pending_N_2717)) /* synthesis lut_function=(A (B (D))+!A (B (C+(D))+!B (C))) */ ;
    defparam i10039_4_lut.init = 16'hdc50;
    LUT4 status_next_bit_N_2770_0__bdd_4_lut_15788_4_lut_4_lut (.A(status_next_index[0]), 
         .B(status_hold[58]), .C(status_hold[59]), .D(status_next_index[1]), 
         .Z(n27209)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_0__bdd_4_lut_15788_4_lut_4_lut.init = 16'h55d8;
    LUT4 i1_2_lut_3_lut_4_lut_adj_237 (.A(spi_byte_count[0]), .B(spi_byte_count[1]), 
         .C(spi_byte_count[2]), .D(spi_byte_count[3]), .Z(n12_adj_3341)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(458[57:94])
    defparam i1_2_lut_3_lut_4_lut_adj_237.init = 16'hfffe;
    FD1P3AX accepted_update_flags_spi_i0_i1 (.D(expected_next_8__N_1406[3]), 
            .SP(spi1_sck_c_enable_161), .CK(spi1_sck_c), .Q(accepted_update_flags_spi[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam accepted_update_flags_spi_i0_i1.GSR = "DISABLED";
    LUT4 i10115_2_lut_4_lut (.A(n25522), .B(status_next_index[3]), .C(status_next_index[2]), 
         .D(status_hold[88]), .Z(n93)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;
    defparam i10115_2_lut_4_lut.init = 16'h2000;
    LUT4 frame_toggle_sync_I_0_2_lut (.A(frame_toggle_sync), .B(frame_toggle_seen), 
         .Z(ws2812_enable_N_2602)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(662[13:51])
    defparam frame_toggle_sync_I_0_2_lut.init = 16'h6666;
    CCU2D mic_cfg_hold_spi_39__I_0_add_2_17 (.A0(mic_cfg_hold_spi[39]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24368), .S0(mic_cfg_gap_w[15]), .S1(mic_cfg_gap_w[16]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[33:90])
    defparam mic_cfg_hold_spi_39__I_0_add_2_17.INIT0 = 16'h5555;
    defparam mic_cfg_hold_spi_39__I_0_add_2_17.INIT1 = 16'hffff;
    defparam mic_cfg_hold_spi_39__I_0_add_2_17.INJECT1_0 = "NO";
    defparam mic_cfg_hold_spi_39__I_0_add_2_17.INJECT1_1 = "NO";
    CCU2D mic_cfg_hold_spi_39__I_0_add_2_15 (.A0(mic_cfg_hold_spi[37]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_cfg_hold_spi[38]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24367), .COUT(n24368), .S0(mic_cfg_gap_w[13]), 
          .S1(mic_cfg_gap_w[14]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[33:90])
    defparam mic_cfg_hold_spi_39__I_0_add_2_15.INIT0 = 16'h5555;
    defparam mic_cfg_hold_spi_39__I_0_add_2_15.INIT1 = 16'h5555;
    defparam mic_cfg_hold_spi_39__I_0_add_2_15.INJECT1_0 = "NO";
    defparam mic_cfg_hold_spi_39__I_0_add_2_15.INJECT1_1 = "NO";
    LUT4 i2_3_lut_adj_238 (.A(mic_cfg_hold_spi[6]), .B(pll_clk_enable_589), 
         .C(n17014), .Z(n24733)) /* synthesis lut_function=(!(A+((C)+!B))) */ ;
    defparam i2_3_lut_adj_238.init = 16'h0404;
    CCU2D mic_cfg_hold_spi_39__I_0_add_2_13 (.A0(mic_cfg_hold_spi[35]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_cfg_hold_spi[36]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24366), .COUT(n24367), .S0(mic_cfg_gap_w[11]), 
          .S1(mic_cfg_gap_w[12]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[33:90])
    defparam mic_cfg_hold_spi_39__I_0_add_2_13.INIT0 = 16'h5555;
    defparam mic_cfg_hold_spi_39__I_0_add_2_13.INIT1 = 16'h5555;
    defparam mic_cfg_hold_spi_39__I_0_add_2_13.INJECT1_0 = "NO";
    defparam mic_cfg_hold_spi_39__I_0_add_2_13.INJECT1_1 = "NO";
    LUT4 i1_3_lut_4_lut_adj_239 (.A(mic_warm), .B(mic_ultrasonic), .C(n92), 
         .D(n10868), .Z(pll_clk_enable_488)) /* synthesis lut_function=(!(A+!(B (C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_3_lut_4_lut_adj_239.init = 16'h4000;
    LUT4 i6967_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[13]), 
         .D(n17911), .Z(n17912)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6967_3_lut_4_lut.init = 16'hf780;
    CCU2D mic_cfg_hold_spi_39__I_0_add_2_11 (.A0(mic_cfg_hold_spi[33]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_cfg_hold_spi[34]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24365), .COUT(n24366), .S0(mic_cfg_gap_w[9]), 
          .S1(mic_cfg_gap_w[10]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[33:90])
    defparam mic_cfg_hold_spi_39__I_0_add_2_11.INIT0 = 16'h5555;
    defparam mic_cfg_hold_spi_39__I_0_add_2_11.INIT1 = 16'h5555;
    defparam mic_cfg_hold_spi_39__I_0_add_2_11.INJECT1_0 = "NO";
    defparam mic_cfg_hold_spi_39__I_0_add_2_11.INJECT1_1 = "NO";
    CCU2D pcm_acc_9__I_0_9 (.A0(pcm_acc[7]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_acc[8]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24235), .COUT(n24236), .S0(pcm_acc_next[7]), 
          .S1(pcm_acc_next[8]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(219[31:59])
    defparam pcm_acc_9__I_0_9.INIT0 = 16'h5aaa;
    defparam pcm_acc_9__I_0_9.INIT1 = 16'h5aaa;
    defparam pcm_acc_9__I_0_9.INJECT1_0 = "NO";
    defparam pcm_acc_9__I_0_9.INJECT1_1 = "NO";
    FD1P3AX mic_cfg_start_i0_i1 (.D(mic_cfg_hold_spi[9]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i1.GSR = "DISABLED";
    CCU2D pcm_acc_9__I_0_7 (.A0(pcm_acc[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_acc[6]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24234), .COUT(n24235), .S0(pcm_acc_next[5]), 
          .S1(pcm_acc_next[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(219[31:59])
    defparam pcm_acc_9__I_0_7.INIT0 = 16'h5aaa;
    defparam pcm_acc_9__I_0_7.INIT1 = 16'h5aaa;
    defparam pcm_acc_9__I_0_7.INJECT1_0 = "NO";
    defparam pcm_acc_9__I_0_7.INJECT1_1 = "NO";
    CCU2D pcm_acc_9__I_0_5 (.A0(pcm_acc[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_acc[4]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24233), .COUT(n24234), .S0(pcm_acc_next[3]), 
          .S1(pcm_acc_next[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(219[31:59])
    defparam pcm_acc_9__I_0_5.INIT0 = 16'h5aaa;
    defparam pcm_acc_9__I_0_5.INIT1 = 16'h5aaa;
    defparam pcm_acc_9__I_0_5.INJECT1_0 = "NO";
    defparam pcm_acc_9__I_0_5.INJECT1_1 = "NO";
    CCU2D pcm_acc_9__I_0_3 (.A0(pcm_acc[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_acc[2]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24232), .COUT(n24233), .S0(pcm_acc_next[1]), 
          .S1(pcm_acc_next[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(219[31:59])
    defparam pcm_acc_9__I_0_3.INIT0 = 16'h5aaa;
    defparam pcm_acc_9__I_0_3.INIT1 = 16'h5aaa;
    defparam pcm_acc_9__I_0_3.INJECT1_0 = "NO";
    defparam pcm_acc_9__I_0_3.INJECT1_1 = "NO";
    CCU2D pcm_acc_9__I_0_1 (.A0(mic_data_1_c), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_acc[0]), .B1(mic_data_0_c), .C1(GND_net), 
          .D1(GND_net), .COUT(n24232), .S1(pcm_acc_next[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(219[31:59])
    defparam pcm_acc_9__I_0_1.INIT0 = 16'h5000;
    defparam pcm_acc_9__I_0_1.INIT1 = 16'h5666;
    defparam pcm_acc_9__I_0_1.INJECT1_0 = "NO";
    defparam pcm_acc_9__I_0_1.INJECT1_1 = "NO";
    CCU2D add_1592_cout (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(GND_net), .B1(GND_net), .C1(GND_net), .D1(GND_net), .CIN(n24231), 
          .S0(ev_sum[8]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(292[26:68])
    defparam add_1592_cout.INIT0 = 16'h0000;
    defparam add_1592_cout.INIT1 = 16'h0000;
    defparam add_1592_cout.INJECT1_0 = "NO";
    defparam add_1592_cout.INJECT1_1 = "NO";
    CCU2D add_1592_8 (.A0(rmw_slot[6]), .B0(build_level_eff[6]), .C0(GND_net), 
          .D0(GND_net), .A1(rmw_slot[7]), .B1(build_level_eff[7]), .C1(GND_net), 
          .D1(GND_net), .CIN(n24230), .COUT(n24231), .S0(ev_sum[6]), 
          .S1(ev_sum[7]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(292[26:68])
    defparam add_1592_8.INIT0 = 16'h5666;
    defparam add_1592_8.INIT1 = 16'h5666;
    defparam add_1592_8.INJECT1_0 = "NO";
    defparam add_1592_8.INJECT1_1 = "NO";
    CCU2D add_1592_6 (.A0(rmw_slot[4]), .B0(build_level_eff[4]), .C0(GND_net), 
          .D0(GND_net), .A1(rmw_slot[5]), .B1(build_level_eff[5]), .C1(GND_net), 
          .D1(GND_net), .CIN(n24229), .COUT(n24230), .S0(ev_sum[4]), 
          .S1(ev_sum[5]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(292[26:68])
    defparam add_1592_6.INIT0 = 16'h5666;
    defparam add_1592_6.INIT1 = 16'h5666;
    defparam add_1592_6.INJECT1_0 = "NO";
    defparam add_1592_6.INJECT1_1 = "NO";
    CCU2D add_1592_4 (.A0(rmw_slot[2]), .B0(build_level_eff[2]), .C0(GND_net), 
          .D0(GND_net), .A1(rmw_slot[3]), .B1(build_level_eff[3]), .C1(GND_net), 
          .D1(GND_net), .CIN(n24228), .COUT(n24229), .S0(ev_sum[2]), 
          .S1(ev_sum[3]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(292[26:68])
    defparam add_1592_4.INIT0 = 16'h5666;
    defparam add_1592_4.INIT1 = 16'h5666;
    defparam add_1592_4.INJECT1_0 = "NO";
    defparam add_1592_4.INJECT1_1 = "NO";
    CCU2D add_1592_2 (.A0(rmw_slot[0]), .B0(build_level_eff[0]), .C0(GND_net), 
          .D0(GND_net), .A1(rmw_slot[1]), .B1(build_level_eff[1]), .C1(GND_net), 
          .D1(GND_net), .COUT(n24228), .S1(ev_sum[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(292[26:68])
    defparam add_1592_2.INIT0 = 16'h7000;
    defparam add_1592_2.INIT1 = 16'h5666;
    defparam add_1592_2.INJECT1_0 = "NO";
    defparam add_1592_2.INJECT1_1 = "NO";
    CCU2D add_1591_25 (.A0(phase_frac[23]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24226), .S0(phase_frac_sum[23]), .S1(phase_frac_sum[24]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_25.INIT0 = 16'h5aaa;
    defparam add_1591_25.INIT1 = 16'h0000;
    defparam add_1591_25.INJECT1_0 = "NO";
    defparam add_1591_25.INJECT1_1 = "NO";
    CCU2D add_1591_23 (.A0(phase_frac[21]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[22]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24225), .COUT(n24226), .S0(phase_frac_sum[21]), 
          .S1(phase_frac_sum[22]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_23.INIT0 = 16'h5555;
    defparam add_1591_23.INIT1 = 16'h5aaa;
    defparam add_1591_23.INJECT1_0 = "NO";
    defparam add_1591_23.INJECT1_1 = "NO";
    CCU2D add_1591_21 (.A0(phase_frac[19]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[20]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24224), .COUT(n24225), .S0(phase_frac_sum[19]), 
          .S1(phase_frac_sum[20]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_21.INIT0 = 16'h5555;
    defparam add_1591_21.INIT1 = 16'h5aaa;
    defparam add_1591_21.INJECT1_0 = "NO";
    defparam add_1591_21.INJECT1_1 = "NO";
    LUT4 i10112_2_lut_4_lut (.A(n25522), .B(status_next_index[3]), .C(status_next_index[2]), 
         .D(status_hold[104]), .Z(n109_adj_3234)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;
    defparam i10112_2_lut_4_lut.init = 16'h2000;
    LUT4 i9658_2_lut_3_lut_4_lut (.A(spi_rgb_start[7]), .B(spi_command[0]), 
         .C(spi_command[1]), .D(n17181), .Z(n13128)) /* synthesis lut_function=(A (((D)+!C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(449[33] 450[80])
    defparam i9658_2_lut_3_lut_4_lut.init = 16'haa2a;
    LUT4 mic_cfg_width_6__I_0_1528_i14_3_lut (.A(n12_adj_3291), .B(mic_acc_last_N_2675[6]), 
         .C(mic_cfg_width[6]), .Z(mic_acc_last_N_2674)) /* synthesis lut_function=(A (B+!(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(970[34:73])
    defparam mic_cfg_width_6__I_0_1528_i14_3_lut.init = 16'h8e8e;
    LUT4 i9838_3_lut_4_lut (.A(frame_settle[1]), .B(frame_settle[0]), .C(n7), 
         .D(frame_settle[2]), .Z(n3424)) /* synthesis lut_function=(A (C (D))+!A (B (C (D))+!B !((D)+!C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(667[33:52])
    defparam i9838_3_lut_4_lut.init = 16'he010;
    LUT4 i1_2_lut_adj_240 (.A(mic_cfg_hold_spi[0]), .B(mic_cfg_hold_spi[6]), 
         .Z(mic_cfg_count_w_6__N_856[0])) /* synthesis lut_function=(!((B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(277[35:100])
    defparam i1_2_lut_adj_240.init = 16'h2222;
    CCU2D add_1591_19 (.A0(phase_frac[17]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[18]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24223), .COUT(n24224), .S0(phase_frac_sum[17]), 
          .S1(phase_frac_sum[18]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_19.INIT0 = 16'h5aaa;
    defparam add_1591_19.INIT1 = 16'h5aaa;
    defparam add_1591_19.INJECT1_0 = "NO";
    defparam add_1591_19.INJECT1_1 = "NO";
    FD1P3AX mic_cfg_start_i0_i2 (.D(mic_cfg_hold_spi[10]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i2.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i3 (.D(mic_cfg_hold_spi[11]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i3.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i4 (.D(mic_cfg_hold_spi[12]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i4.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i5 (.D(mic_cfg_hold_spi[13]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i5.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i6 (.D(mic_cfg_hold_spi[14]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i6.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i7 (.D(mic_cfg_hold_spi[15]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i7.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i8 (.D(mic_cfg_hold_spi[16]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i8.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i9 (.D(mic_cfg_hold_spi[17]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i9.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i10 (.D(mic_cfg_hold_spi[18]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i10.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i11 (.D(mic_cfg_hold_spi[19]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i11.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i12 (.D(mic_cfg_hold_spi[20]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i12.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i13 (.D(mic_cfg_hold_spi[21]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i13.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i14 (.D(mic_cfg_hold_spi[22]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i14.GSR = "DISABLED";
    FD1P3AX mic_cfg_start_i0_i15 (.D(mic_cfg_hold_spi[23]), .SP(pll_clk_enable_589), 
            .CK(pll_clk), .Q(mic_cfg_start[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_start_i0_i15.GSR = "DISABLED";
    FD1S3AX time_divider_3121__i1 (.D(n34), .CK(pll_clk), .Q(time_divider[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121__i1.GSR = "DISABLED";
    LUT4 i2_2_lut_3_lut_adj_241 (.A(n21141), .B(n17194), .C(spi_byte_count[3]), 
         .Z(n7_adj_3342)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i2_2_lut_3_lut_adj_241.init = 16'hfefe;
    FD1S3AX time_divider_3121__i2 (.D(n33), .CK(pll_clk), .Q(time_divider[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121__i2.GSR = "DISABLED";
    FD1S3AX time_divider_3121__i3 (.D(n32), .CK(pll_clk), .Q(time_divider[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121__i3.GSR = "DISABLED";
    FD1S3AX time_divider_3121__i4 (.D(n31_adj_3240), .CK(pll_clk), .Q(time_divider[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121__i4.GSR = "DISABLED";
    FD1S3AX time_divider_3121__i5 (.D(n30), .CK(pll_clk), .Q(time_divider[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121__i5.GSR = "DISABLED";
    FD1S3AX spi_bit_count_3118__i1 (.D(n19), .CK(spi1_sck_c), .Q(spi_bit_count[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(576[34:54])
    defparam spi_bit_count_3118__i1.GSR = "ENABLED";
    FD1S3AX spi_bit_count_3118__i2 (.D(n18), .CK(spi1_sck_c), .Q(spi_bit_count[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(576[34:54])
    defparam spi_bit_count_3118__i2.GSR = "ENABLED";
    FD1P3AX status_hold__i2 (.D(feed_fill[9]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i2.GSR = "DISABLED";
    CCU2D mic_cfg_hold_spi_39__I_0_add_2_9 (.A0(mic_cfg_hold_spi[31]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_cfg_hold_spi[32]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24364), .COUT(n24365), .S0(mic_cfg_gap_w[7]), 
          .S1(mic_cfg_gap_w[8]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[33:90])
    defparam mic_cfg_hold_spi_39__I_0_add_2_9.INIT0 = 16'h5555;
    defparam mic_cfg_hold_spi_39__I_0_add_2_9.INIT1 = 16'h5555;
    defparam mic_cfg_hold_spi_39__I_0_add_2_9.INJECT1_0 = "NO";
    defparam mic_cfg_hold_spi_39__I_0_add_2_9.INJECT1_1 = "NO";
    FD1P3IX mic_block_count_3130__i4 (.D(n81), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i4.GSR = "DISABLED";
    FD1P3IX mic_block_count_3130__i5 (.D(n80), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i5.GSR = "DISABLED";
    CCU2D add_1591_11 (.A0(phase_frac[9]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[10]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24219), .COUT(n24220), .S0(phase_frac_sum[9]), 
          .S1(phase_frac_sum[10]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_11.INIT0 = 16'h5aaa;
    defparam add_1591_11.INIT1 = 16'h5555;
    defparam add_1591_11.INJECT1_0 = "NO";
    defparam add_1591_11.INJECT1_1 = "NO";
    FD1P3IX mic_block_count_3130__i6 (.D(n79), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i6.GSR = "DISABLED";
    CCU2D add_1591_9 (.A0(phase_frac[7]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[8]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24218), .COUT(n24219), .S0(phase_frac_sum[7]), 
          .S1(phase_frac_sum[8]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_9.INIT0 = 16'h5555;
    defparam add_1591_9.INIT1 = 16'h5555;
    defparam add_1591_9.INJECT1_0 = "NO";
    defparam add_1591_9.INJECT1_1 = "NO";
    FD1P3IX mic_block_count_3130__i7 (.D(n78_adj_3319), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[7])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i7.GSR = "DISABLED";
    CCU2D add_1591_7 (.A0(phase_frac[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[6]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24217), .COUT(n24218), .S0(phase_frac_sum[5]), 
          .S1(phase_frac_sum[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_7.INIT0 = 16'h5aaa;
    defparam add_1591_7.INIT1 = 16'h5555;
    defparam add_1591_7.INJECT1_0 = "NO";
    defparam add_1591_7.INJECT1_1 = "NO";
    LUT4 i3_4_lut_4_lut (.A(mic_warm), .B(mic_ultrasonic), .C(mic_phase[2]), 
         .D(n25329), .Z(pll_clk_enable_363)) /* synthesis lut_function=(!(A+!(B (C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i3_4_lut_4_lut.init = 16'h4000;
    FD1P3IX mic_block_count_3130__i8 (.D(n77), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[8])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i8.GSR = "DISABLED";
    CCU2D add_1591_5 (.A0(phase_frac[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[4]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24216), .COUT(n24217), .S0(phase_frac_sum[3]), 
          .S1(phase_frac_sum[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_5.INIT0 = 16'h5aaa;
    defparam add_1591_5.INIT1 = 16'h5aaa;
    defparam add_1591_5.INJECT1_0 = "NO";
    defparam add_1591_5.INJECT1_1 = "NO";
    FD1P3IX mic_block_count_3130__i9 (.D(n76_adj_3320), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[9])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i9.GSR = "DISABLED";
    CCU2D add_1591_3 (.A0(phase_frac[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[2]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24215), .COUT(n24216), .S0(phase_frac_sum[1]), 
          .S1(phase_frac_sum[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_3.INIT0 = 16'h5555;
    defparam add_1591_3.INIT1 = 16'h5aaa;
    defparam add_1591_3.INJECT1_0 = "NO";
    defparam add_1591_3.INJECT1_1 = "NO";
    FD1P3IX mic_block_count_3130__i10 (.D(n75_adj_3321), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[10])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i10.GSR = "DISABLED";
    CCU2D add_1591_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(phase_frac[0]), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .COUT(n24215), .S1(phase_frac_sum[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_1.INIT0 = 16'hF000;
    defparam add_1591_1.INIT1 = 16'h5555;
    defparam add_1591_1.INJECT1_0 = "NO";
    defparam add_1591_1.INJECT1_1 = "NO";
    FD1P3IX mic_block_count_3130__i11 (.D(n74_adj_3322), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[11])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i11.GSR = "DISABLED";
    FD1P3IX mic_block_count_3130__i12 (.D(n73_adj_3323), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[12])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i12.GSR = "DISABLED";
    FD1P3IX mic_block_count_3130__i13 (.D(n72_adj_3324), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[13])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i13.GSR = "DISABLED";
    CCU2D add_1591_13 (.A0(phase_frac[11]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[12]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24220), .COUT(n24221), .S0(phase_frac_sum[11]), 
          .S1(phase_frac_sum[12]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_13.INIT0 = 16'h5aaa;
    defparam add_1591_13.INIT1 = 16'h5555;
    defparam add_1591_13.INJECT1_0 = "NO";
    defparam add_1591_13.INJECT1_1 = "NO";
    FD1P3IX mic_block_count_3130__i14 (.D(n71_adj_3325), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[14])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i14.GSR = "DISABLED";
    FD1P3IX mic_block_count_3130__i15 (.D(n70_adj_3326), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[15])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i15.GSR = "DISABLED";
    LUT4 mux_679_i14_3_lut_4_lut (.A(pending_sequence[13]), .B(accepted_sequence_spi[13]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[13])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i14_3_lut_4_lut.init = 16'hacaa;
    CCU2D mic_cfg_hold_spi_39__I_0_add_2_7 (.A0(mic_cfg_hold_spi[29]), .B0(mic_cfg_hold_spi[45]), 
          .C0(n17016), .D0(mic_cfg_hold_spi[46]), .A1(mic_cfg_hold_spi[30]), 
          .B1(mic_cfg_hold_spi[46]), .C1(GND_net), .D1(GND_net), .CIN(n24363), 
          .COUT(n24364), .S0(mic_cfg_gap_w[5]), .S1(mic_cfg_gap_w[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[33:90])
    defparam mic_cfg_hold_spi_39__I_0_add_2_7.INIT0 = 16'h5995;
    defparam mic_cfg_hold_spi_39__I_0_add_2_7.INIT1 = 16'h5999;
    defparam mic_cfg_hold_spi_39__I_0_add_2_7.INJECT1_0 = "NO";
    defparam mic_cfg_hold_spi_39__I_0_add_2_7.INJECT1_1 = "NO";
    LUT4 i2062_2_lut_3_lut (.A(link_timeout), .B(stop_toggle_sync), .C(stop_toggle_seen), 
         .Z(n13789)) /* synthesis lut_function=(A (B (C)+!B !(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(791[18] 804[12])
    defparam i2062_2_lut_3_lut.init = 16'h8282;
    LUT4 i2954_2_lut (.A(n24568), .B(n4_adj_3252), .Z(spi1_sck_c_enable_47)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(481[26] 531[20])
    defparam i2954_2_lut.init = 16'h4444;
    LUT4 i6965_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[12]), 
         .D(n17909), .Z(n17910)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6965_3_lut_4_lut.init = 16'hf780;
    LUT4 i1_2_lut_adj_242 (.A(ev_fall_N_2693), .B(pll_clk_enable_510), .Z(n17985)) /* synthesis lut_function=(!(A+!(B))) */ ;
    defparam i1_2_lut_adj_242.init = 16'h4444;
    LUT4 i2_3_lut_4_lut_adj_243 (.A(n21141), .B(n17194), .C(n20467), .D(n20978), 
         .Z(n13663)) /* synthesis lut_function=(A+(B+(C+!(D)))) */ ;
    defparam i2_3_lut_4_lut_adj_243.init = 16'hfeff;
    CCU2D add_1591_15 (.A0(phase_frac[13]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[14]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24221), .COUT(n24222), .S0(phase_frac_sum[13]), 
          .S1(phase_frac_sum[14]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_15.INIT0 = 16'h5555;
    defparam add_1591_15.INIT1 = 16'h5555;
    defparam add_1591_15.INJECT1_0 = "NO";
    defparam add_1591_15.INJECT1_1 = "NO";
    FD1P3IX ev_ch_3124__i0 (.D(n40_adj_3272), .SP(pll_clk_enable_165), .CD(n17985), 
            .CK(pll_clk), .Q(ev_ch[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124__i0.GSR = "DISABLED";
    FD1P3IX mic_warm_half_3125__i0 (.D(n45_adj_3279), .SP(pll_clk_enable_166), 
            .CD(n18060), .CK(pll_clk), .Q(mic_warm_half[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125__i0.GSR = "DISABLED";
    LUT4 i14468_3_lut_4_lut (.A(spi_byte_count[6]), .B(spi_byte_count[7]), 
         .C(spi_byte_count[3]), .D(spi_rgb_start[7]), .Z(n25363)) /* synthesis lut_function=(!(A+(B+(C+(D))))) */ ;
    defparam i14468_3_lut_4_lut.init = 16'h0001;
    FD1P3AX frame_toggle_spi_1239 (.D(frame_toggle_spi_N_2518), .SP(spi1_sck_c_enable_159), 
            .CK(spi1_sck_c), .Q(frame_toggle_spi)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam frame_toggle_spi_1239.GSR = "DISABLED";
    FD1P3AX stop_toggle_spi_1242 (.D(stop_toggle_spi_N_2529), .SP(spi1_sck_c_enable_160), 
            .CK(spi1_sck_c), .Q(stop_toggle_spi)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam stop_toggle_spi_1242.GSR = "DISABLED";
    LUT4 i3308_1_lut (.A(spi_extension_length[0]), .Z(n2)) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(551[34:64])
    defparam i3308_1_lut.init = 16'h5555;
    FD1P3IX rgb_values_complete_spi_1241 (.D(n16697), .SP(spi1_sck_c_enable_161), 
            .CD(n17981), .CK(spi1_sck_c), .Q(rgb_values_complete_spi)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam rgb_values_complete_spi_1241.GSR = "DISABLED";
    FD1P3AX ws2812_toggle_spi_1243 (.D(ws2812_toggle_spi_N_2565), .SP(spi1_sck_c_enable_162), 
            .CK(spi1_sck_c), .Q(ws2812_toggle_spi)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam ws2812_toggle_spi_1243.GSR = "DISABLED";
    FD1P3AX mic_cfg_toggle_spi_1244 (.D(mic_cfg_toggle_spi_N_2691), .SP(spi1_sck_c_enable_163), 
            .CK(spi1_sck_c), .Q(mic_cfg_toggle_spi)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam mic_cfg_toggle_spi_1244.GSR = "DISABLED";
    FD1P3JX build_mod_1305 (.D(mod_active), .SP(pll_clk_enable_510), .PD(n17978), 
            .CK(pll_clk), .Q(build_mod)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_mod_1305.GSR = "DISABLED";
    LUT4 i3440_2_lut_4_lut (.A(link_idle[3]), .B(link_idle[0]), .C(link_idle[1]), 
         .D(link_idle[2]), .Z(n3217)) /* synthesis lut_function=(!(A (B (C (D)))+!A !(B (C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(646[26:42])
    defparam i3440_2_lut_4_lut.init = 16'h6aaa;
    LUT4 i2_3_lut_adj_244 (.A(n31), .B(spi1_sck_c_enable_46), .C(n15097), 
         .Z(spi1_sck_c_enable_161)) /* synthesis lut_function=(A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i2_3_lut_adj_244.init = 16'h8080;
    PFUMX i16191 (.BLUT(n27924), .ALUT(n27925), .C0(n21149), .Z(n27926));
    FD1P3JX mic_lo_i_r_1315 (.D(mic_lo_i_r_N_2639), .SP(pll_clk_enable_169), 
            .PD(n22167), .CK(pll_clk), .Q(mic_lo_i_r)) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_lo_i_r_1315.GSR = "DISABLED";
    FD1P3JX mic_lo_q_r_1316 (.D(mic_lo_q_next), .SP(pll_clk_enable_169), 
            .PD(n22167), .CK(pll_clk), .Q(mic_lo_q_r)) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_lo_q_r_1316.GSR = "DISABLED";
    CCU2D add_2566_3 (.A0(\mic_acc_q[2] [0]), .B0(n71_adj_3239), .C0(n4628), 
          .D0(GND_net), .A1(\mic_acc_q[2] [1]), .B1(n71_adj_3239), .C1(n4628), 
          .D1(GND_net), .CIN(n24210), .COUT(n24211), .S0(n5766), .S1(n5765));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2566_3.INIT0 = 16'hd121;
    defparam add_2566_3.INIT1 = 16'hd212;
    defparam add_2566_3.INJECT1_0 = "NO";
    defparam add_2566_3.INJECT1_1 = "NO";
    LUT4 i4384_2_lut_3_lut (.A(build_idle_N_2724), .B(frame_req), .C(swap_pending), 
         .Z(n15319)) /* synthesis lut_function=(A ((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam i4384_2_lut_3_lut.init = 16'ha2a2;
    FD1P3IX mic_clock_reg_1309 (.D(mic_clk_N_2474), .SP(pll_clk_enable_171), 
            .CD(n25131), .CK(pll_clk), .Q(mic_clk_c)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_clock_reg_1309.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i15 (.D(mic_cfg_gap_w[15]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i15.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i14 (.D(mic_cfg_gap_w[14]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i14.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i13 (.D(mic_cfg_gap_w[13]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i13.GSR = "DISABLED";
    LUT4 ev_in_clear_I_0_2_lut (.A(ev_in_clear), .B(ev_fall_N_2693), .Z(ev_we)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(325[33:67])
    defparam ev_in_clear_I_0_2_lut.init = 16'heeee;
    LUT4 n20469_bdd_4_lut_16138 (.A(spi_audio_read_cmd), .B(spi_byte_count[2]), 
         .C(spi_byte_count[3]), .D(spi_byte_count[5]), .Z(n27798)) /* synthesis lut_function=(A+(((D)+!C)+!B)) */ ;
    defparam n20469_bdd_4_lut_16138.init = 16'hffbf;
    LUT4 i1_2_lut_adj_245 (.A(spi_extension_length[1]), .B(spi_extension_length[0]), 
         .Z(n16462)) /* synthesis lut_function=(A (B)+!A !(B)) */ ;
    defparam i1_2_lut_adj_245.init = 16'h9999;
    CCU2D mic_cfg_hold_spi_39__I_0_add_2_5 (.A0(mic_cfg_hold_spi[27]), .B0(mic_cfg_hold_spi[43]), 
          .C0(n17016), .D0(mic_cfg_hold_spi[46]), .A1(mic_cfg_hold_spi[28]), 
          .B1(mic_cfg_hold_spi[44]), .C1(n17016), .D1(mic_cfg_hold_spi[46]), 
          .CIN(n24362), .COUT(n24363), .S0(mic_cfg_gap_w[3]), .S1(mic_cfg_gap_w[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[33:90])
    defparam mic_cfg_hold_spi_39__I_0_add_2_5.INIT0 = 16'h5995;
    defparam mic_cfg_hold_spi_39__I_0_add_2_5.INIT1 = 16'h5995;
    defparam mic_cfg_hold_spi_39__I_0_add_2_5.INJECT1_0 = "NO";
    defparam mic_cfg_hold_spi_39__I_0_add_2_5.INJECT1_1 = "NO";
    LUT4 i1_2_lut_adj_246 (.A(mic_ultrasonic), .B(n100), .Z(pll_clk_enable_521)) /* synthesis lut_function=(A (B)) */ ;
    defparam i1_2_lut_adj_246.init = 16'h8888;
    FD1P3AX status_hold__i3 (.D(accepted_sequence[8]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[16])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i3.GSR = "DISABLED";
    FD1P3AX status_hold__i4 (.D(accepted_sequence[9]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[17])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i4.GSR = "DISABLED";
    FD1P3AX status_hold__i5 (.D(accepted_sequence[10]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[18])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i5.GSR = "DISABLED";
    FD1P3AX status_hold__i6 (.D(accepted_sequence[11]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[19])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i6.GSR = "DISABLED";
    FD1P3AX status_hold__i7 (.D(accepted_sequence[12]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[20])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i7.GSR = "DISABLED";
    FD1P3AX status_hold__i8 (.D(accepted_sequence[13]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[21])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i8.GSR = "DISABLED";
    FD1P3AX status_hold__i9 (.D(accepted_sequence[14]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[22])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i9.GSR = "DISABLED";
    FD1P3AX status_hold__i10 (.D(accepted_sequence[15]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[23])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i10.GSR = "DISABLED";
    FD1P3AX status_hold__i11 (.D(accepted_sequence[0]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[24])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i11.GSR = "DISABLED";
    FD1P3AX status_hold__i12 (.D(accepted_sequence[1]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[25])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i12.GSR = "DISABLED";
    FD1P3AX status_hold__i13 (.D(accepted_sequence[2]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[26])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i13.GSR = "DISABLED";
    FD1P3AX status_hold__i14 (.D(accepted_sequence[3]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[27])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i14.GSR = "DISABLED";
    FD1P3AX status_hold__i15 (.D(accepted_sequence[4]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[28])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i15.GSR = "DISABLED";
    FD1P3AX status_hold__i16 (.D(accepted_sequence[5]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[29])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i16.GSR = "DISABLED";
    FD1P3AX status_hold__i17 (.D(accepted_sequence[6]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[30])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i17.GSR = "DISABLED";
    FD1P3AX status_hold__i18 (.D(accepted_sequence[7]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[31])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i18.GSR = "DISABLED";
    FD1P3AX status_hold__i19 (.D(fpga_time[24]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[32])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i19.GSR = "DISABLED";
    FD1P3AX status_hold__i20 (.D(fpga_time[25]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[33])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i20.GSR = "DISABLED";
    FD1P3AX status_hold__i21 (.D(fpga_time[26]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[34])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i21.GSR = "DISABLED";
    FD1P3AX status_hold__i22 (.D(fpga_time[27]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[35])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i22.GSR = "DISABLED";
    FD1P3AX status_hold__i23 (.D(fpga_time[28]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[36])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i23.GSR = "DISABLED";
    FD1P3AX status_hold__i24 (.D(fpga_time[29]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[37])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i24.GSR = "DISABLED";
    FD1P3AX status_hold__i25 (.D(fpga_time[30]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[38])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i25.GSR = "DISABLED";
    FD1P3AX status_hold__i26 (.D(fpga_time[31]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[39])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i26.GSR = "DISABLED";
    FD1P3AX status_hold__i27 (.D(fpga_time[16]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[40])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i27.GSR = "DISABLED";
    FD1P3AX status_hold__i28 (.D(fpga_time[17]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[41])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i28.GSR = "DISABLED";
    FD1P3AX status_hold__i29 (.D(fpga_time[18]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[42])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i29.GSR = "DISABLED";
    FD1P3AX status_hold__i30 (.D(fpga_time[19]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[43])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i30.GSR = "DISABLED";
    FD1P3AX status_hold__i31 (.D(fpga_time[20]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[44])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i31.GSR = "DISABLED";
    FD1P3AX status_hold__i32 (.D(fpga_time[21]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[45])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i32.GSR = "DISABLED";
    FD1P3AX status_hold__i33 (.D(fpga_time[22]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[46])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i33.GSR = "DISABLED";
    FD1P3AX status_hold__i34 (.D(fpga_time[23]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[47])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i34.GSR = "DISABLED";
    FD1P3AX status_hold__i35 (.D(fpga_time[8]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[48])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i35.GSR = "DISABLED";
    FD1P3AX status_hold__i36 (.D(fpga_time[9]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[49])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i36.GSR = "DISABLED";
    FD1P3AX status_hold__i37 (.D(fpga_time[10]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[50])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i37.GSR = "DISABLED";
    FD1P3AX status_hold__i38 (.D(fpga_time[11]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[51])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i38.GSR = "DISABLED";
    FD1P3AX status_hold__i39 (.D(fpga_time[12]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[52])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i39.GSR = "DISABLED";
    FD1P3AX status_hold__i40 (.D(fpga_time[13]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[53])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i40.GSR = "DISABLED";
    FD1P3AX status_hold__i41 (.D(fpga_time[14]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[54])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i41.GSR = "DISABLED";
    FD1P3AX status_hold__i42 (.D(fpga_time[15]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[55])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i42.GSR = "DISABLED";
    FD1P3AX status_hold__i43 (.D(fpga_time[0]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[56])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i43.GSR = "DISABLED";
    FD1P3AX status_hold__i44 (.D(fpga_time[1]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[57])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i44.GSR = "DISABLED";
    FD1P3AX status_hold__i45 (.D(fpga_time[2]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[58])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i45.GSR = "DISABLED";
    FD1P3AX status_hold__i46 (.D(fpga_time[3]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[59])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i46.GSR = "DISABLED";
    FD1P3AX status_hold__i47 (.D(fpga_time[4]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[60])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i47.GSR = "DISABLED";
    FD1P3AX status_hold__i48 (.D(fpga_time[5]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[61])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i48.GSR = "DISABLED";
    FD1P3AX status_hold__i49 (.D(fpga_time[6]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[62])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i49.GSR = "DISABLED";
    FD1P3AX status_hold__i50 (.D(fpga_time[7]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[63])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i50.GSR = "DISABLED";
    FD1P3AX status_hold__i51 (.D(status_flags_wire_15__N_1365[13]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[69])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i51.GSR = "DISABLED";
    FD1P3AX status_hold__i52 (.D(mod_active), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[71])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i52.GSR = "DISABLED";
    FD1P3AX status_hold__i53 (.D(invalid_frame_sync), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[74])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i53.GSR = "DISABLED";
    FD1P3AX status_hold__i54 (.D(running), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[76])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i54.GSR = "DISABLED";
    FD1P3AX status_hold__i55 (.D(fifo_depth_wire[0]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[88])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i55.GSR = "DISABLED";
    FD1P3AX status_hold__i56 (.D(fifo_credit_wire[0]), .SP(fpga_cs_n_c), 
            .CK(pll_clk), .Q(status_hold[104])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i56.GSR = "DISABLED";
    FD1P3AX status_hold__i57 (.D(feed_fill[0]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[112])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i57.GSR = "DISABLED";
    FD1P3AX status_hold__i58 (.D(feed_fill[1]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[113])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i58.GSR = "DISABLED";
    FD1P3AX status_hold__i59 (.D(feed_fill[2]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[114])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i59.GSR = "DISABLED";
    FD1P3AX status_hold__i60 (.D(feed_fill[3]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[115])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i60.GSR = "DISABLED";
    FD1P3AX status_hold__i61 (.D(feed_fill[4]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[116])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i61.GSR = "DISABLED";
    FD1P3AX status_hold__i62 (.D(feed_fill[5]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[117])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i62.GSR = "DISABLED";
    FD1P3AX status_hold__i63 (.D(feed_fill[6]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[118])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i63.GSR = "DISABLED";
    FD1P3AX status_hold__i64 (.D(feed_fill[7]), .SP(fpga_cs_n_c), .CK(pll_clk), 
            .Q(status_hold[119])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam status_hold__i64.GSR = "DISABLED";
    FD1P3IX link_idle__i1 (.D(n3219), .SP(pll_clk_enable_179), .CD(cs_fall), 
            .CK(pll_clk), .Q(link_idle[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam link_idle__i1.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i12 (.D(mic_cfg_gap_w[12]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i12.GSR = "DISABLED";
    LUT4 n27047_bdd_4_lut (.A(n27047), .B(\mic_win_q[2] [4]), .C(\mic_win_i[2] [4]), 
         .D(mic_acc_word[0]), .Z(n27050)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27047_bdd_4_lut.init = 16'haad8;
    FD1P3IX mic_cfg_gap_i11 (.D(mic_cfg_gap_w[11]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i11.GSR = "DISABLED";
    LUT4 i6_4_lut_adj_247 (.A(feed_fill[7]), .B(feed_fill[3]), .C(feed_fill[4]), 
         .D(feed_fill[6]), .Z(n16)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(374[29:49])
    defparam i6_4_lut_adj_247.init = 16'hfffe;
    LUT4 i1_2_lut_3_lut_adj_248 (.A(swap_pending), .B(build_idle_N_2724), 
         .C(frame_req), .Z(fifo_credit_wire[0])) /* synthesis lut_function=(!(A+((C)+!B))) */ ;
    defparam i1_2_lut_3_lut_adj_248.init = 16'h0404;
    LUT4 n27077_bdd_4_lut_15974_else_3_lut (.A(n14301), .B(n14302), .C(status_bit_index[0]), 
         .Z(n27909)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27077_bdd_4_lut_15974_else_3_lut.init = 16'hacac;
    LUT4 i1629_1_lut_3_lut (.A(swap_pending), .B(build_idle_N_2724), .C(frame_req), 
         .Z(fifo_depth_wire[0])) /* synthesis lut_function=(A+((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(398[37:63])
    defparam i1629_1_lut_3_lut.init = 16'hfbfb;
    LUT4 i12897_2_lut_3_lut_4_lut (.A(mic_window_count[0]), .B(mic_warm), 
         .C(n10847), .D(n18965), .Z(n23793)) /* synthesis lut_function=(!((B (C+(D))+!B (D))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(876[41:64])
    defparam i12897_2_lut_3_lut_4_lut.init = 16'h002a;
    LUT4 i7_1_lut_2_lut_4_lut (.A(mic_warm), .B(n10847), .C(mic_phase[0]), 
         .D(n22321), .Z(n13537)) /* synthesis lut_function=(!(A (B+(C+(D)))+!A (C+(D)))) */ ;
    defparam i7_1_lut_2_lut_4_lut.init = 16'h0007;
    LUT4 i4215_2_lut_3_lut (.A(phase_step_s2), .B(wrap_s2), .C(swap_pending), 
         .Z(pll_clk_enable_260)) /* synthesis lut_function=(A+(B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(623[18] 628[12])
    defparam i4215_2_lut_3_lut.init = 16'heaea;
    LUT4 i14786_4_lut (.A(n26573), .B(n8_adj_3350), .C(pcm_read_count_latched_spi[4]), 
         .D(pcm_payload_bit[8]), .Z(n25712)) /* synthesis lut_function=(A (B (C+!(D))+!B !((D)+!C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(431[27] 434[114])
    defparam i14786_4_lut.init = 16'h80a8;
    LUT4 i1_4_lut_3_lut (.A(mic_warm), .B(mic_ultrasonic), .Z(n25131)) /* synthesis lut_function=(!(A+(B))) */ ;
    defparam i1_4_lut_3_lut.init = 16'h1111;
    LUT4 active_bank_I_0_1370_2_lut_3_lut (.A(active_bank), .B(wrap_s2), 
         .C(swap_pending), .Z(active_bank_N_899)) /* synthesis lut_function=(!(A (B (C))+!A !(B (C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(623[18] 628[12])
    defparam active_bank_I_0_1370_2_lut_3_lut.init = 16'h6a6a;
    LUT4 mic_acc_word_2__bdd_4_lut_15647 (.A(mic_acc_word[2]), .B(\mic_win_i[3] [4]), 
         .C(\mic_win_q[3] [4]), .D(mic_acc_word[0]), .Z(n27047)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15647.init = 16'he4aa;
    LUT4 i7103_2_lut_3_lut_3_lut (.A(mic_acc_state[0]), .B(mic_acc_state[2]), 
         .C(mic_acc_state[1]), .Z(n18035)) /* synthesis lut_function=(!((B+(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i7103_2_lut_3_lut_3_lut.init = 16'h0202;
    LUT4 i6963_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[11]), 
         .D(n17907), .Z(n17908)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6963_3_lut_4_lut.init = 16'hf780;
    CCU2D mic_cfg_hold_spi_39__I_0_add_2_3 (.A0(mic_cfg_hold_spi[25]), .B0(mic_cfg_hold_spi[41]), 
          .C0(n17016), .D0(mic_cfg_hold_spi[46]), .A1(mic_cfg_hold_spi[26]), 
          .B1(mic_cfg_hold_spi[42]), .C1(n17016), .D1(mic_cfg_hold_spi[46]), 
          .CIN(n24361), .COUT(n24362), .S0(mic_cfg_gap_w[1]), .S1(mic_cfg_gap_w[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[33:90])
    defparam mic_cfg_hold_spi_39__I_0_add_2_3.INIT0 = 16'h5995;
    defparam mic_cfg_hold_spi_39__I_0_add_2_3.INIT1 = 16'h5995;
    defparam mic_cfg_hold_spi_39__I_0_add_2_3.INJECT1_0 = "NO";
    defparam mic_cfg_hold_spi_39__I_0_add_2_3.INJECT1_1 = "NO";
    LUT4 staging_q_7__I_0_1380_i8_4_lut (.A(staging_q[7]), .B(build_level[7]), 
         .C(build_mod), .D(n15), .Z(event_level[7])) /* synthesis lut_function=(A (B ((D)+!C)+!B !(C))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(380[31] 382[40])
    defparam staging_q_7__I_0_1380_i8_4_lut.init = 16'hca0a;
    LUT4 i13247_2_lut_3_lut (.A(n17144), .B(n17166), .C(spi_rgb_captured[0]), 
         .Z(n15_adj_3260)) /* synthesis lut_function=(!(A (B (C)+!B !(C))+!A !(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i13247_2_lut_3_lut.init = 16'h7878;
    LUT4 staging_q_7__I_0_1380_i7_4_lut (.A(staging_q[6]), .B(build_level[6]), 
         .C(build_mod), .D(n15), .Z(event_level[6])) /* synthesis lut_function=(A (B ((D)+!C)+!B !(C))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(380[31] 382[40])
    defparam staging_q_7__I_0_1380_i7_4_lut.init = 16'hca0a;
    LUT4 i14990_4_lut_4_lut (.A(n13_adj_3231), .B(mic_lo_n_next_6__N_648[6]), 
         .C(n27811), .D(n25594), .Z(mic_lo_i_r_N_2639)) /* synthesis lut_function=(!(A (B (C+!(D))+!B (C)))) */ ;
    defparam i14990_4_lut_4_lut.init = 16'h5f57;
    LUT4 staging_q_7__I_0_1380_i6_4_lut (.A(staging_q[5]), .B(build_level[5]), 
         .C(build_mod), .D(n15), .Z(event_level[5])) /* synthesis lut_function=(A (B ((D)+!C)+!B !(C))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(380[31] 382[40])
    defparam staging_q_7__I_0_1380_i6_4_lut.init = 16'hca0a;
    CCU2D mic_cfg_hold_spi_39__I_0_add_2_1 (.A0(GND_net), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_cfg_hold_spi[24]), .B1(mic_cfg_hold_spi[40]), 
          .C1(n17016), .D1(mic_cfg_hold_spi[46]), .COUT(n24361), .S1(mic_cfg_gap_w[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(282[33:90])
    defparam mic_cfg_hold_spi_39__I_0_add_2_1.INIT0 = 16'h0000;
    defparam mic_cfg_hold_spi_39__I_0_add_2_1.INIT1 = 16'h599a;
    defparam mic_cfg_hold_spi_39__I_0_add_2_1.INJECT1_0 = "NO";
    defparam mic_cfg_hold_spi_39__I_0_add_2_1.INJECT1_1 = "NO";
    LUT4 i4993_2_lut (.A(spi_byte_count[0]), .B(n13657), .Z(spi1_sck_c_enable_64)) /* synthesis lut_function=(!((B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i4993_2_lut.init = 16'h2222;
    FD1P3IX link_idle__i2 (.D(n3218), .SP(pll_clk_enable_179), .CD(cs_fall), 
            .CK(pll_clk), .Q(link_idle[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam link_idle__i2.GSR = "DISABLED";
    FD1P3IX link_idle__i3 (.D(n3217), .SP(pll_clk_enable_179), .CD(cs_fall), 
            .CK(pll_clk), .Q(link_idle[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam link_idle__i3.GSR = "DISABLED";
    FD1P3IX mic_gate_index__i1 (.D(mic_done_N_2657[1]), .SP(pll_clk_enable_185), 
            .CD(n13795), .CK(pll_clk), .Q(mic_gate_index[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_index__i1.GSR = "DISABLED";
    FD1P3IX mic_gate_index__i2 (.D(mic_done_N_2657[2]), .SP(pll_clk_enable_185), 
            .CD(n13795), .CK(pll_clk), .Q(mic_gate_index[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_index__i2.GSR = "DISABLED";
    FD1P3IX mic_gate_index__i3 (.D(mic_done_N_2657[3]), .SP(pll_clk_enable_185), 
            .CD(n13795), .CK(pll_clk), .Q(mic_gate_index[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_index__i3.GSR = "DISABLED";
    FD1P3IX mic_gate_index__i4 (.D(mic_done_N_2657[4]), .SP(pll_clk_enable_185), 
            .CD(n13795), .CK(pll_clk), .Q(mic_gate_index[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_index__i4.GSR = "DISABLED";
    FD1P3IX mic_gate_index__i5 (.D(mic_done_N_2657[5]), .SP(pll_clk_enable_185), 
            .CD(n13795), .CK(pll_clk), .Q(mic_gate_index[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_index__i5.GSR = "DISABLED";
    FD1P3IX mic_gate_index__i6 (.D(mic_done_N_2657[6]), .SP(pll_clk_enable_185), 
            .CD(n13795), .CK(pll_clk), .Q(mic_gate_index[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_index__i6.GSR = "DISABLED";
    FD1P3IX mic_phase__i1 (.D(n25157), .SP(pll_clk_enable_188), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_phase[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_phase__i1.GSR = "DISABLED";
    FD1P3IX mic_phase__i2 (.D(n25163), .SP(pll_clk_enable_188), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_phase[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_phase__i2.GSR = "DISABLED";
    FD1P3IX mic_phase__i3 (.D(n27806), .SP(pll_clk_enable_188), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(mic_phase[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_phase__i3.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i2 (.D(n5773), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[3] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i2.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i3 (.D(n5772), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[3] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i3.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i4 (.D(n5771), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[3] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i4.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i5 (.D(n5770), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[3] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i5.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i6 (.D(n5769), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[3] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i6.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i7 (.D(n5768), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[3] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i7.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i8 (.D(n5767), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[3] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i8.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i9 (.D(n5766), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[2] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i9.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i10 (.D(n5765), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[2] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i10.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i11 (.D(n5764), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[2] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i11.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i12 (.D(n5763), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[2] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i12.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i13 (.D(n5762), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[2] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i13.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i14 (.D(n5761), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[2] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i14.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i15 (.D(n5760), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[2] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i15.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i16 (.D(n5759), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[2] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i16.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i17 (.D(n5758), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[1] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i17.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i18 (.D(n5757), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[1] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i18.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i19 (.D(n5756), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[1] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i19.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i20 (.D(n5755), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[1] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i20.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i21 (.D(n5754), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[1] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i21.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i22 (.D(n5753), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[1] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i22.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i23 (.D(n5752), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[1] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i23.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i24 (.D(n5751), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[1] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i24.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i25 (.D(n5750), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[0] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i25.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i26 (.D(n5749), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[0] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i26.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i27 (.D(n5748), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[0] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i27.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i28 (.D(n5747), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[0] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i28.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i29 (.D(n5746), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[0] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i29.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i30 (.D(n5745), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[0] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i30.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i31 (.D(n5744), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[0] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i31.GSR = "DISABLED";
    FD1P3IX mic_acc_q_3___i32 (.D(n5743), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_q[0] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_q_3___i32.GSR = "DISABLED";
    CCU2D fpga_time_3122_add_4_33 (.A0(fpga_time[31]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24360), .S0(n134));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_33.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_33.INIT1 = 16'h0000;
    defparam fpga_time_3122_add_4_33.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_33.INJECT1_1 = "NO";
    CCU2D fpga_time_3122_add_4_31 (.A0(fpga_time[29]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[30]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24359), .COUT(n24360), .S0(n136), .S1(n135));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_31.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_31.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_31.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_31.INJECT1_1 = "NO";
    LUT4 n26999_bdd_4_lut_4_lut (.A(status_next_index[5]), .B(n78), .C(n93), 
         .D(n26999), .Z(n27002)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n26999_bdd_4_lut_4_lut.init = 16'hf588;
    LUT4 staging_q_7__I_0_1380_i5_4_lut (.A(staging_q[4]), .B(build_level[4]), 
         .C(build_mod), .D(n15), .Z(event_level[4])) /* synthesis lut_function=(A (B ((D)+!C)+!B !(C))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(380[31] 382[40])
    defparam staging_q_7__I_0_1380_i5_4_lut.init = 16'hca0a;
    LUT4 i1_2_lut_adj_249 (.A(spi_byte_count[5]), .B(spi_byte_count[4]), 
         .Z(n25444)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(167[28:57])
    defparam i1_2_lut_adj_249.init = 16'heeee;
    CCU2D fpga_time_3122_add_4_29 (.A0(fpga_time[27]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[28]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24358), .COUT(n24359), .S0(n138), .S1(n137));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_29.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_29.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_29.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_29.INJECT1_1 = "NO";
    LUT4 frame_settle_3__bdd_2_lut_3_lut (.A(frame_toggle_sync), .B(frame_toggle_seen), 
         .C(n27352), .Z(n27353)) /* synthesis lut_function=(A ((C)+!B)+!A (B+(C))) */ ;
    defparam frame_settle_3__bdd_2_lut_3_lut.init = 16'hf6f6;
    LUT4 compact_end_I_0_2_lut_3_lut_4_lut (.A(compact_end), .B(spi_command[0]), 
         .C(spi_command[1]), .D(n17181), .Z(audio_reset_end)) /* synthesis lut_function=(!((B+(C+(D)))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(589[28:62])
    defparam compact_end_I_0_2_lut_3_lut_4_lut.init = 16'h0002;
    CCU2D fpga_time_3122_add_4_27 (.A0(fpga_time[25]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[26]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24357), .COUT(n24358), .S0(n140), .S1(n139));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_27.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_27.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_27.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_27.INJECT1_1 = "NO";
    PFUMX i16189 (.BLUT(n27921), .ALUT(n27922), .C0(pcm_spi_sample_15__N_1381[4]), 
          .Z(n27923));
    LUT4 i2_3_lut_adj_250 (.A(mic_cfg_settle[2]), .B(mic_cfg_settle[3]), 
         .C(mic_cfg_settle[1]), .Z(n17)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i2_3_lut_adj_250.init = 16'hfefe;
    LUT4 mux_679_i13_3_lut_4_lut (.A(pending_sequence[12]), .B(accepted_sequence_spi[12]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[12])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i13_3_lut_4_lut.init = 16'hacaa;
    CCU2D fpga_time_3122_add_4_25 (.A0(fpga_time[23]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[24]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24356), .COUT(n24357), .S0(n142), .S1(n141));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_25.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_25.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_25.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_25.INJECT1_1 = "NO";
    LUT4 i4133_2_lut_3_lut (.A(frame_toggle_sync), .B(frame_toggle_seen), 
         .C(n10838), .Z(n15067)) /* synthesis lut_function=(A ((C)+!B)+!A (B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i4133_2_lut_3_lut.init = 16'hf6f6;
    LUT4 i3_4_lut_adj_251 (.A(mic_lo_n[3]), .B(mic_lo_n[4]), .C(mic_lo_n[2]), 
         .D(n25604), .Z(n13_adj_3231)) /* synthesis lut_function=(A+(B+(C+!(D)))) */ ;
    defparam i3_4_lut_adj_251.init = 16'hfeff;
    CCU2D fpga_time_3122_add_4_23 (.A0(fpga_time[21]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[22]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24355), .COUT(n24356), .S0(n144), .S1(n143));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_23.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_23.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_23.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_23.INJECT1_1 = "NO";
    FD1P3IX mic_cfg_gap_i10 (.D(mic_cfg_gap_w[10]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i10.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i9 (.D(mic_cfg_gap_w[9]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i9.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i8 (.D(mic_cfg_gap_w[8]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i8.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i7 (.D(mic_cfg_gap_w[7]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i7.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i6 (.D(mic_cfg_gap_w[6]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i6.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i5 (.D(mic_cfg_gap_w[5]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i5.GSR = "DISABLED";
    LUT4 i4962_2_lut (.A(spi_byte_count[0]), .B(n13663), .Z(spi1_sck_c_enable_79)) /* synthesis lut_function=(!((B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i4962_2_lut.init = 16'h2222;
    LUT4 i14479_4_lut (.A(mic_lo_n[0]), .B(mic_lo_n[1]), .C(mic_lo_n[5]), 
         .D(mic_lo_n[6]), .Z(n25604)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i14479_4_lut.init = 16'h8000;
    FD1S3IX ev_run_hold_s5__i1 (.D(ev_rd_data[1]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i1.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i4 (.D(mic_cfg_gap_w[4]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i4.GSR = "DISABLED";
    LUT4 i5_2_lut (.A(mic_cfg_toggle_seen), .B(mic_cfg_toggle_sync), .Z(mic_cfg_settle_3__N_2146)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(274[58:77])
    defparam i5_2_lut.init = 16'h6666;
    LUT4 i14979_2_lut_3_lut (.A(n20429), .B(n21198), .C(spi1_sck_c_enable_159), 
         .Z(spi1_sck_c_enable_162)) /* synthesis lut_function=(A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14979_2_lut_3_lut.init = 16'h8080;
    LUT4 i3_4_lut_adj_252 (.A(mod_active), .B(n25352), .C(wrap_s2), .D(n25401), 
         .Z(feed_pop)) /* synthesis lut_function=(A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(373[28] 374[49])
    defparam i3_4_lut_adj_252.init = 16'h8000;
    LUT4 spi1_miso_N_2463_2__bdd_4_lut_4_lut_4_lut (.A(status_bit_index[3]), 
         .B(n27868), .C(n27872), .D(status_bit_index[2]), .Z(n27131)) /* synthesis lut_function=(!(A (D)+!A !(B (C+!(D))+!B (C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(431[27:54])
    defparam spi1_miso_N_2463_2__bdd_4_lut_4_lut_4_lut.init = 16'h50ee;
    LUT4 i8_4_lut (.A(spi_rx_shift[6]), .B(spi_rx_shift[5]), .C(spi_rx_shift[2]), 
         .D(expected_next_8__N_1406[3]), .Z(n19_adj_3236)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i8_4_lut.init = 16'hfffe;
    CCU2D fpga_time_3122_add_4_21 (.A0(fpga_time[19]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[20]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24354), .COUT(n24355), .S0(n146), .S1(n145));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_21.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_21.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_21.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_21.INJECT1_1 = "NO";
    L6MUX21 i16440 (.D0(n28339), .D1(n28336), .SD(status_bit_index[0]), 
            .Z(n28340));
    LUT4 i9_4_lut (.A(spi1_mosi_c_0), .B(n18_adj_3237), .C(spi_rgb_start[7]), 
         .D(spi_extension_length[5]), .Z(n20_adj_3235)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i9_4_lut.init = 16'hfffe;
    LUT4 i3475_2_lut (.A(pcm_rd_ptr_spi[0]), .B(pcm_payload_bit[4]), .Z(pcm_spi_sample_15__N_1381[0])) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(430[18:55])
    defparam i3475_2_lut.init = 16'h6666;
    LUT4 ev_run_hold_s5_83__I_0_i68_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_67), .D(ev_run_hold_s5[67]), .Z(us_tx_next[67])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i68_3_lut_4_lut.init = 16'hbf40;
    PFUMX i16187 (.BLUT(n27918), .ALUT(n27919), .C0(mic_acc_busy_N_2302), 
          .Z(mic_acc_state_2__N_2347[0]));
    FD1S3IX ev_run_hold_s5__i2 (.D(ev_rd_data[2]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i2.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i3 (.D(ev_rd_data[3]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i3.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i4 (.D(ev_rd_data[4]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i4.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i5 (.D(ev_rd_data[5]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i5.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i6 (.D(ev_rd_data[6]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i6.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i7 (.D(ev_rd_data[7]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i7.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i8 (.D(ev_rd_data[8]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i8.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i9 (.D(ev_rd_data[9]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i9.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i10 (.D(ev_rd_data[10]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i10.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i11 (.D(ev_rd_data[11]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i11.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i12 (.D(ev_rd_data[12]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i12.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i13 (.D(ev_rd_data[13]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i13.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i14 (.D(ev_rd_data[14]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i14.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i15 (.D(ev_rd_data[15]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i15.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i16 (.D(ev_rd_data[16]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[16])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i16.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i17 (.D(ev_rd_data[17]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[17])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i17.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i18 (.D(ev_rd_data[18]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[18])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i18.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i19 (.D(ev_rd_data[19]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[19])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i19.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i20 (.D(ev_rd_data[20]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[20])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i20.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i21 (.D(ev_rd_data[21]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[21])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i21.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i22 (.D(ev_rd_data[22]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[22])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i22.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i23 (.D(ev_rd_data[23]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[23])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i23.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i24 (.D(ev_rd_data[24]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[24])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i24.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i25 (.D(ev_rd_data[25]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[25])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i25.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i26 (.D(ev_rd_data[26]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[26])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i26.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i27 (.D(ev_rd_data[27]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[27])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i27.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i28 (.D(ev_rd_data[28]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[28])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i28.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i29 (.D(ev_rd_data[29]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[29])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i29.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i30 (.D(ev_rd_data[30]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[30])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i30.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i31 (.D(ev_rd_data[31]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[31])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i31.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i32 (.D(ev_rd_data[32]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[32])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i32.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i33 (.D(ev_rd_data[33]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[33])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i33.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i34 (.D(ev_rd_data[34]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[34])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i34.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i35 (.D(ev_rd_data[35]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[35])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i35.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i36 (.D(ev_rd_data[36]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[36])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i36.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i37 (.D(ev_rd_data[37]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[37])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i37.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i38 (.D(ev_rd_data[38]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[38])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i38.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i39 (.D(ev_rd_data[39]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[39])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i39.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i40 (.D(ev_rd_data[40]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[40])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i40.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i41 (.D(ev_rd_data[41]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[41])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i41.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i42 (.D(ev_rd_data[42]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[42])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i42.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i43 (.D(ev_rd_data[43]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[43])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i43.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i44 (.D(ev_rd_data[44]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[44])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i44.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i45 (.D(ev_rd_data[45]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[45])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i45.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i46 (.D(ev_rd_data[46]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[46])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i46.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i47 (.D(ev_rd_data[47]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[47])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i47.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i48 (.D(ev_rd_data[48]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[48])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i48.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i49 (.D(ev_rd_data[49]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[49])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i49.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i50 (.D(ev_rd_data[50]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[50])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i50.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i51 (.D(ev_rd_data[51]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[51])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i51.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i52 (.D(ev_rd_data[52]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[52])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i52.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i53 (.D(ev_rd_data[53]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[53])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i53.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i54 (.D(ev_rd_data[54]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[54])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i54.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i55 (.D(ev_rd_data[55]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[55])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i55.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i56 (.D(ev_rd_data[56]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[56])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i56.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i57 (.D(ev_rd_data[57]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[57])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i57.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i58 (.D(ev_rd_data[58]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[58])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i58.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i59 (.D(ev_rd_data[59]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[59])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i59.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i60 (.D(ev_rd_data[60]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[60])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i60.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i61 (.D(ev_rd_data[61]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[61])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i61.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i62 (.D(ev_rd_data[62]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[62])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i62.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i63 (.D(ev_rd_data[63]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[63])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i63.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i64 (.D(ev_rd_data[64]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[64])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i64.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i65 (.D(ev_rd_data[65]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[65])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i65.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i66 (.D(ev_rd_data[66]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[66])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i66.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i67 (.D(ev_rd_data[67]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[67])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i67.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i68 (.D(ev_rd_data[68]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[68])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i68.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i69 (.D(ev_rd_data[69]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[69])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i69.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i70 (.D(ev_rd_data[70]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[70])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i70.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i71 (.D(ev_rd_data[71]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[71])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i71.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i72 (.D(ev_rd_data[72]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[72])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i72.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i73 (.D(ev_rd_data[73]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[73])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i73.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i74 (.D(ev_rd_data[74]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[74])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i74.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i75 (.D(ev_rd_data[75]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[75])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i75.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i76 (.D(ev_rd_data[76]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[76])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i76.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i77 (.D(ev_rd_data[77]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[77])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i77.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i78 (.D(ev_rd_data[78]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[78])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i78.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i79 (.D(ev_rd_data[79]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[79])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i79.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i80 (.D(ev_rd_data[80]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[80])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i80.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i81 (.D(ev_rd_data[81]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[81])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i81.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i82 (.D(ev_rd_data[82]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[82])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i82.GSR = "DISABLED";
    FD1S3IX ev_run_hold_s5__i83 (.D(ev_rd_data[83]), .CK(pll_clk), .CD(ev_run_hold_s5_83__N_1649), 
            .Q(ev_run_hold_s5[83])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ev_run_hold_s5__i83.GSR = "DISABLED";
    FD1P3IX frame_settle__i1 (.D(n3425), .SP(ws2812_enable_N_2601), .CD(n15067), 
            .CK(pll_clk), .Q(frame_settle[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam frame_settle__i1.GSR = "DISABLED";
    PFUMX i16438 (.BLUT(n28338), .ALUT(n28337), .C0(status_bit_index[2]), 
          .Z(n28339));
    FD1P3IX frame_settle__i2 (.D(n3424), .SP(ws2812_enable_N_2601), .CD(n15067), 
            .CK(pll_clk), .Q(frame_settle[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam frame_settle__i2.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i1 (.D(n164), .CK(pll_clk), .Q(fpga_time[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i1.GSR = "DISABLED";
    FD1P3IX frame_req_mod_1288 (.D(frame_req_mod_N_2752), .SP(pll_clk_enable_227), 
            .CD(n16386), .CK(pll_clk), .Q(frame_req_mod)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam frame_req_mod_1288.GSR = "DISABLED";
    FD1P3JX ws2812_settle_i0_i1 (.D(n25929), .SP(pll_clk_enable_234), .PD(ws2812_settle_3__N_1717), 
            .CK(pll_clk), .Q(ws2812_settle[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_settle_i0_i1.GSR = "DISABLED";
    FD1P3JX ws2812_settle_i0_i2 (.D(n27793), .SP(pll_clk_enable_234), .PD(ws2812_settle_3__N_1717), 
            .CK(pll_clk), .Q(ws2812_settle[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_settle_i0_i2.GSR = "DISABLED";
    FD1P3JX ws2812_settle_i0_i3 (.D(n27791), .SP(pll_clk_enable_234), .PD(ws2812_settle_3__N_1717), 
            .CK(pll_clk), .Q(ws2812_settle[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_settle_i0_i3.GSR = "DISABLED";
    FD1P3IX pcm_decim_count_3127__i0 (.D(n45_adj_3302), .SP(pll_clk_enable_363), 
            .CD(n18958), .CK(pll_clk), .Q(pcm_decim_count[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(865[40:62])
    defparam pcm_decim_count_3127__i0.GSR = "DISABLED";
    FD1P3IX mic_gate_active_1347 (.D(mic_gate_active_N_2306), .SP(pll_clk_enable_232), 
            .CD(mic_acc_busy_N_2292), .CK(pll_clk), .Q(mic_gate_active)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_active_1347.GSR = "DISABLED";
    FD1P3IX pcm_read_count_latched_spi_i0_i0 (.D(pcm_count_spi[0]), .SP(spi1_sck_c_enable_164), 
            .CD(n18006), .CK(spi1_sck_c), .Q(pcm_read_count_latched_spi[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam pcm_read_count_latched_spi_i0_i0.GSR = "DISABLED";
    FD1P3JX ws2812_settle_i0_i0 (.D(n1), .SP(pll_clk_enable_234), .PD(ws2812_settle_3__N_1717), 
            .CK(pll_clk), .Q(ws2812_settle[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam ws2812_settle_i0_i0.GSR = "DISABLED";
    FD1S3IX wrap_s2_1255 (.D(wrap_s2_N_2608), .CK(pll_clk), .CD(n17921), 
            .Q(wrap_s2)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam wrap_s2_1255.GSR = "DISABLED";
    FD1P3IX mic_block_count_3130__i0 (.D(n85), .SP(pll_clk_enable_236), 
            .CD(n17992), .CK(pll_clk), .Q(mic_block_count[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam mic_block_count_3130__i0.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i3 (.D(mic_cfg_gap_w[3]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i3.GSR = "DISABLED";
    LUT4 i6974_2_lut_3_lut (.A(pll_clk_enable_589), .B(mic_acc_busy_N_2292), 
         .C(n18737), .Z(n17992)) /* synthesis lut_function=(A ((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam i6974_2_lut_3_lut.init = 16'ha2a2;
    LUT4 i1_4_lut_adj_253 (.A(mic_acc_busy_N_2293), .B(mic_ram_we_N_2683), 
         .C(n21149), .D(n5_adj_3316), .Z(pll_clk_enable_522)) /* synthesis lut_function=(A+(B ((D)+!C))) */ ;
    defparam i1_4_lut_adj_253.init = 16'heeae;
    CCU2D fpga_time_3122_add_4_19 (.A0(fpga_time[17]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[18]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24353), .COUT(n24354), .S0(n148), .S1(n147));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_19.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_19.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_19.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_19.INJECT1_1 = "NO";
    LUT4 i1_4_lut_adj_254 (.A(mic_acc_state[2]), .B(pll_clk_enable_522), 
         .C(mic_acc_state[0]), .D(n21149), .Z(n18757)) /* synthesis lut_function=(A (B)+!A (B ((D)+!C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(248[17:30])
    defparam i1_4_lut_adj_254.init = 16'hcc8c;
    LUT4 i1_2_lut_3_lut_4_lut_adj_255 (.A(spi_channel_page), .B(spi_command[0]), 
         .C(spi_command[1]), .D(n17181), .Z(spi_channel_page_N_2499)) /* synthesis lut_function=(!(A (((D)+!C)+!B)+!A !(((D)+!C)+!B))) */ ;
    defparam i1_2_lut_3_lut_4_lut_adj_255.init = 16'h5595;
    CCU2D fpga_time_3122_add_4_17 (.A0(fpga_time[15]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[16]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24352), .COUT(n24353), .S0(n150), .S1(n149));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_17.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_17.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_17.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_17.INJECT1_1 = "NO";
    LUT4 i1_2_lut_adj_256 (.A(mic_acc_state[0]), .B(mic_acc_state[2]), .Z(mic_ram_we_N_2683)) /* synthesis lut_function=(!((B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_adj_256.init = 16'h2222;
    LUT4 i6961_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[10]), 
         .D(n17905), .Z(n17906)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6961_3_lut_4_lut.init = 16'hf780;
    FD1S3AX fpga_time_3122__i2 (.D(n163), .CK(pll_clk), .Q(fpga_time[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i2.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i3 (.D(n162), .CK(pll_clk), .Q(fpga_time[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i3.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i4 (.D(n161), .CK(pll_clk), .Q(fpga_time[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i4.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i5 (.D(n160), .CK(pll_clk), .Q(fpga_time[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i5.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i6 (.D(n159), .CK(pll_clk), .Q(fpga_time[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i6.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i7 (.D(n158), .CK(pll_clk), .Q(fpga_time[7])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i7.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i8 (.D(n157), .CK(pll_clk), .Q(fpga_time[8])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i8.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i9 (.D(n156), .CK(pll_clk), .Q(fpga_time[9])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i9.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i10 (.D(n155), .CK(pll_clk), .Q(fpga_time[10])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i10.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i11 (.D(n154), .CK(pll_clk), .Q(fpga_time[11])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i11.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i12 (.D(n153), .CK(pll_clk), .Q(fpga_time[12])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i12.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i13 (.D(n152), .CK(pll_clk), .Q(fpga_time[13])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i13.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i14 (.D(n151), .CK(pll_clk), .Q(fpga_time[14])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i14.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i15 (.D(n150), .CK(pll_clk), .Q(fpga_time[15])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i15.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i16 (.D(n149), .CK(pll_clk), .Q(fpga_time[16])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i16.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i17 (.D(n148), .CK(pll_clk), .Q(fpga_time[17])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i17.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i18 (.D(n147), .CK(pll_clk), .Q(fpga_time[18])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i18.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i19 (.D(n146), .CK(pll_clk), .Q(fpga_time[19])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i19.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i20 (.D(n145), .CK(pll_clk), .Q(fpga_time[20])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i20.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i21 (.D(n144), .CK(pll_clk), .Q(fpga_time[21])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i21.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i22 (.D(n143), .CK(pll_clk), .Q(fpga_time[22])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i22.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i23 (.D(n142), .CK(pll_clk), .Q(fpga_time[23])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i23.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i24 (.D(n141), .CK(pll_clk), .Q(fpga_time[24])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i24.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i25 (.D(n140), .CK(pll_clk), .Q(fpga_time[25])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i25.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i26 (.D(n139), .CK(pll_clk), .Q(fpga_time[26])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i26.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i27 (.D(n138), .CK(pll_clk), .Q(fpga_time[27])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i27.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i28 (.D(n137), .CK(pll_clk), .Q(fpga_time[28])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i28.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i29 (.D(n136), .CK(pll_clk), .Q(fpga_time[29])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i29.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i30 (.D(n135), .CK(pll_clk), .Q(fpga_time[30])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i30.GSR = "DISABLED";
    FD1S3AX fpga_time_3122__i31 (.D(n134), .CK(pll_clk), .Q(fpga_time[31])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122__i31.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i1 (.D(accepted_sequence_15__N_1001[1]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i1.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i2 (.D(accepted_sequence_15__N_1001[2]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i2.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i3 (.D(accepted_sequence_15__N_1001[3]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i3.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i4 (.D(accepted_sequence_15__N_1001[4]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i4.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i5 (.D(accepted_sequence_15__N_1001[5]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i5.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i6 (.D(accepted_sequence_15__N_1001[6]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i6.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i7 (.D(accepted_sequence_15__N_1001[7]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i7.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i8 (.D(accepted_sequence_15__N_1001[8]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i8.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i9 (.D(accepted_sequence_15__N_1001[9]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i9.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i10 (.D(accepted_sequence_15__N_1001[10]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i10.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i11 (.D(accepted_sequence_15__N_1001[11]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i11.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i12 (.D(accepted_sequence_15__N_1001[12]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i12.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i13 (.D(accepted_sequence_15__N_1001[13]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i13.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i14 (.D(accepted_sequence_15__N_1001[14]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i14.GSR = "DISABLED";
    FD1P3AX accepted_sequence_i15 (.D(accepted_sequence_15__N_1001[15]), .SP(pll_clk_enable_252), 
            .CK(pll_clk), .Q(accepted_sequence[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam accepted_sequence_i15.GSR = "DISABLED";
    FD1P3AX run_addr_s3_i1 (.D(global_phase_s2[1]), .SP(pll_clk_enable_260), 
            .CK(pll_clk), .Q(run_addr_s3[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam run_addr_s3_i1.GSR = "DISABLED";
    FD1P3AX run_addr_s3_i2 (.D(global_phase_s2[2]), .SP(pll_clk_enable_260), 
            .CK(pll_clk), .Q(run_addr_s3[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam run_addr_s3_i2.GSR = "DISABLED";
    FD1P3AX run_addr_s3_i3 (.D(global_phase_s2[3]), .SP(pll_clk_enable_260), 
            .CK(pll_clk), .Q(run_addr_s3[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam run_addr_s3_i3.GSR = "DISABLED";
    FD1P3AX run_addr_s3_i4 (.D(global_phase_s2[4]), .SP(pll_clk_enable_260), 
            .CK(pll_clk), .Q(run_addr_s3[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam run_addr_s3_i4.GSR = "DISABLED";
    FD1P3AX run_addr_s3_i5 (.D(global_phase_s2[5]), .SP(pll_clk_enable_260), 
            .CK(pll_clk), .Q(run_addr_s3[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam run_addr_s3_i5.GSR = "DISABLED";
    FD1P3AX run_addr_s3_i6 (.D(global_phase_s2[6]), .SP(pll_clk_enable_260), 
            .CK(pll_clk), .Q(run_addr_s3[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam run_addr_s3_i6.GSR = "DISABLED";
    FD1P3AX run_addr_s3_i7 (.D(global_phase_s2[7]), .SP(pll_clk_enable_260), 
            .CK(pll_clk), .Q(run_addr_s3[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam run_addr_s3_i7.GSR = "DISABLED";
    FD1P3AX run_addr_s3_i8 (.D(active_bank_N_899), .SP(pll_clk_enable_260), 
            .CK(pll_clk), .Q(run_addr_s3[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam run_addr_s3_i8.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i1 (.D(feed_wr_spi[1]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i1.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i2 (.D(feed_wr_spi[2]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i2.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i3 (.D(feed_wr_spi[3]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i3.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i4 (.D(feed_wr_spi[4]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i4.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i5 (.D(feed_wr_spi[5]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i5.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i6 (.D(feed_wr_spi[6]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i6.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i7 (.D(feed_wr_spi[7]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i7.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i8 (.D(feed_wr_spi[8]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i8.GSR = "DISABLED";
    FD1P3AX feed_wr_i0_i9 (.D(feed_wr_spi[9]), .SP(cs_rise), .CK(pll_clk), 
            .Q(feed_wr[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam feed_wr_i0_i9.GSR = "DISABLED";
    LUT4 i1_2_lut_3_lut_adj_257 (.A(pll_clk_enable_589), .B(mic_acc_busy_N_2292), 
         .C(n18737), .Z(pll_clk_enable_236)) /* synthesis lut_function=(A+!((C)+!B)) */ ;
    defparam i1_2_lut_3_lut_adj_257.init = 16'haeae;
    FD1P3AX rmw_slot_i0_i1 (.D(n25221), .SP(pll_clk_enable_267), .CK(pll_clk), 
            .Q(rmw_slot[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rmw_slot_i0_i1.GSR = "DISABLED";
    FD1P3AX rmw_slot_i0_i2 (.D(n25209), .SP(pll_clk_enable_267), .CK(pll_clk), 
            .Q(rmw_slot[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rmw_slot_i0_i2.GSR = "DISABLED";
    FD1P3AX rmw_slot_i0_i3 (.D(n15619), .SP(pll_clk_enable_267), .CK(pll_clk), 
            .Q(rmw_slot[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rmw_slot_i0_i3.GSR = "DISABLED";
    FD1P3AX rmw_slot_i0_i4 (.D(n15621), .SP(pll_clk_enable_267), .CK(pll_clk), 
            .Q(rmw_slot[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rmw_slot_i0_i4.GSR = "DISABLED";
    FD1P3AX rmw_slot_i0_i5 (.D(n15623), .SP(pll_clk_enable_267), .CK(pll_clk), 
            .Q(rmw_slot[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rmw_slot_i0_i5.GSR = "DISABLED";
    FD1P3AX rmw_slot_i0_i6 (.D(n15625), .SP(pll_clk_enable_267), .CK(pll_clk), 
            .Q(rmw_slot[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rmw_slot_i0_i6.GSR = "DISABLED";
    FD1P3AX rmw_slot_i0_i7 (.D(n15627), .SP(pll_clk_enable_267), .CK(pll_clk), 
            .Q(rmw_slot[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rmw_slot_i0_i7.GSR = "DISABLED";
    FD1P3IX rgb_hold__i1 (.D(rgb_values[1]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i1.GSR = "DISABLED";
    FD1P3IX rgb_hold__i2 (.D(rgb_values[2]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i2.GSR = "DISABLED";
    FD1P3IX rgb_hold__i3 (.D(rgb_values[3]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i3.GSR = "DISABLED";
    FD1P3IX rgb_hold__i4 (.D(rgb_values[4]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i4.GSR = "DISABLED";
    FD1P3IX rgb_hold__i5 (.D(rgb_values[5]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i5.GSR = "DISABLED";
    FD1P3IX rgb_hold__i6 (.D(rgb_values[6]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i6.GSR = "DISABLED";
    FD1P3IX rgb_hold__i7 (.D(rgb_values[7]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i7.GSR = "DISABLED";
    FD1P3IX rgb_hold__i8 (.D(rgb_values[8]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i8.GSR = "DISABLED";
    FD1P3IX rgb_hold__i9 (.D(rgb_values[9]), .SP(pll_clk_enable_290), .CD(n13789), 
            .CK(pll_clk), .Q(rgb_hold[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i9.GSR = "DISABLED";
    FD1P3IX rgb_hold__i10 (.D(rgb_values[10]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i10.GSR = "DISABLED";
    FD1P3IX rgb_hold__i11 (.D(rgb_values[11]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i11.GSR = "DISABLED";
    FD1P3IX rgb_hold__i12 (.D(rgb_values[12]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i12.GSR = "DISABLED";
    FD1P3IX rgb_hold__i13 (.D(rgb_values[13]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i13.GSR = "DISABLED";
    FD1P3IX rgb_hold__i14 (.D(rgb_values[14]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i14.GSR = "DISABLED";
    FD1P3IX rgb_hold__i15 (.D(rgb_values[15]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i15.GSR = "DISABLED";
    FD1P3IX rgb_hold__i16 (.D(rgb_values[16]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[16])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i16.GSR = "DISABLED";
    FD1P3IX rgb_hold__i17 (.D(rgb_values[17]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[17])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i17.GSR = "DISABLED";
    FD1P3IX rgb_hold__i18 (.D(rgb_values[18]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[18])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i18.GSR = "DISABLED";
    FD1P3IX rgb_hold__i19 (.D(rgb_values[19]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[19])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i19.GSR = "DISABLED";
    FD1P3IX rgb_hold__i20 (.D(rgb_values[20]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[20])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i20.GSR = "DISABLED";
    FD1P3IX rgb_hold__i21 (.D(rgb_values[21]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[21])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i21.GSR = "DISABLED";
    FD1P3IX rgb_hold__i22 (.D(rgb_values[22]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[22])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i22.GSR = "DISABLED";
    FD1P3IX rgb_hold__i23 (.D(rgb_values[23]), .SP(pll_clk_enable_290), 
            .CD(n13789), .CK(pll_clk), .Q(rgb_hold[23])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam rgb_hold__i23.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i1 (.D(accepted_sequence_spi[1]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i1.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i2 (.D(accepted_sequence_spi[2]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i2.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i3 (.D(accepted_sequence_spi[3]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i3.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i4 (.D(accepted_sequence_spi[4]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i4.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i5 (.D(accepted_sequence_spi[5]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i5.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i6 (.D(accepted_sequence_spi[6]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i6.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i7 (.D(accepted_sequence_spi[7]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i7.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i8 (.D(accepted_sequence_spi[8]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i8.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i9 (.D(accepted_sequence_spi[9]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i9.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i10 (.D(accepted_sequence_spi[10]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i10.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i11 (.D(accepted_sequence_spi[11]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i11.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i12 (.D(accepted_sequence_spi[12]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i12.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i13 (.D(accepted_sequence_spi[13]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i13.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i14 (.D(accepted_sequence_spi[14]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i14.GSR = "DISABLED";
    FD1P3AX pending_sequence_i0_i15 (.D(accepted_sequence_spi[15]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(pending_sequence[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pending_sequence_i0_i15.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i1 (.D(mic_shift_0_l[0]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i1.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i2 (.D(mic_shift_0_l[1]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i2.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i3 (.D(mic_shift_0_l[2]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i3.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i4 (.D(mic_shift_0_l[3]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i4.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i5 (.D(mic_shift_0_l[4]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i5.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i6 (.D(mic_shift_0_l[5]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i6.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i7 (.D(mic_shift_0_l[6]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i7.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i8 (.D(mic_shift_0_l[7]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i8.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i9 (.D(mic_shift_0_l[8]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i9.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i10 (.D(mic_shift_0_l[9]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i10.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i11 (.D(mic_shift_0_l[10]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i11.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i12 (.D(mic_shift_0_l[11]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i12.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i13 (.D(mic_shift_0_l[12]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i13.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i14 (.D(mic_shift_0_l[13]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i14.GSR = "DISABLED";
    FD1P3AX mic_shift_0_l_i0_i15 (.D(mic_shift_0_l[14]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_0_l[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_l_i0_i15.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i1 (.D(mic_shift_1_l[0]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i1.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i2 (.D(mic_shift_1_l[1]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i2.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i3 (.D(mic_shift_1_l[2]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i3.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i4 (.D(mic_shift_1_l[3]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i4.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i5 (.D(mic_shift_1_l[4]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i5.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i6 (.D(mic_shift_1_l[5]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i6.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i7 (.D(mic_shift_1_l[6]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i7.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i8 (.D(mic_shift_1_l[7]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i8.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i9 (.D(mic_shift_1_l[8]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i9.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i10 (.D(mic_shift_1_l[9]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i10.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i11 (.D(mic_shift_1_l[10]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i11.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i12 (.D(mic_shift_1_l[11]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i12.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i13 (.D(mic_shift_1_l[12]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i13.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i14 (.D(mic_shift_1_l[13]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i14.GSR = "DISABLED";
    FD1P3AX mic_shift_1_l_i0_i15 (.D(mic_shift_1_l[14]), .SP(pll_clk_enable_335), 
            .CK(pll_clk), .Q(mic_shift_1_l[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_l_i0_i15.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i2 (.D(mic_shift_0_r[0]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i2.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i3 (.D(mic_shift_0_r[1]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i3.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i4 (.D(mic_shift_0_r[2]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i4.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i5 (.D(mic_shift_0_r[3]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i5.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i6 (.D(mic_shift_0_r[4]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i6.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i7 (.D(mic_shift_0_r[5]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i7.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i8 (.D(mic_shift_0_r[6]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i8.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i9 (.D(mic_shift_0_r[7]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i9.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i10 (.D(mic_shift_0_r[8]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i10.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i11 (.D(mic_shift_0_r[9]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i11.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i12 (.D(mic_shift_0_r[10]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i12.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i13 (.D(mic_shift_0_r[11]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i13.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i14 (.D(mic_shift_0_r[12]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i14.GSR = "DISABLED";
    FD1P3AX mic_shift_0_r__i15 (.D(mic_shift_0_r[13]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_0_r[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_0_r__i15.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i2 (.D(mic_shift_1_r[0]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i2.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i3 (.D(mic_shift_1_r[1]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i3.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i4 (.D(mic_shift_1_r[2]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i4.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i5 (.D(mic_shift_1_r[3]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i5.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i6 (.D(mic_shift_1_r[4]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i6.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i7 (.D(mic_shift_1_r[5]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i7.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i8 (.D(mic_shift_1_r[6]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i8.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i9 (.D(mic_shift_1_r[7]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i9.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i10 (.D(mic_shift_1_r[8]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i10.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i11 (.D(mic_shift_1_r[9]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i11.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i12 (.D(mic_shift_1_r[10]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i12.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i13 (.D(mic_shift_1_r[11]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i13.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i14 (.D(mic_shift_1_r[12]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i14.GSR = "DISABLED";
    FD1P3AX mic_shift_1_r__i15 (.D(mic_shift_1_r[13]), .SP(pll_clk_enable_363), 
            .CK(pll_clk), .Q(mic_shift_1_r[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_shift_1_r__i15.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i1 (.D(mic_shift_1_r[0]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i1.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i2 (.D(mic_shift_1_r[1]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i2.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i3 (.D(mic_shift_1_r[2]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i3.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i4 (.D(mic_shift_1_r[3]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i4.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i5 (.D(mic_shift_1_r[4]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i5.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i6 (.D(mic_shift_1_r[5]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i6.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i7 (.D(mic_shift_1_r[6]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i7.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i8 (.D(mic_shift_1_r[7]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i8.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i9 (.D(mic_shift_1_r[8]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i9.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i10 (.D(mic_shift_1_r[9]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i10.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i11 (.D(mic_shift_1_r[10]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i11.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i12 (.D(mic_shift_1_r[11]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i12.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i13 (.D(mic_shift_1_r[12]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i13.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i14 (.D(mic_shift_1_r[13]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i14.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i15 (.D(mic_shift_1_r[14]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i15.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i16 (.D(mic_shift_1_l[0]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[16])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i16.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i17 (.D(mic_shift_1_l[1]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[17])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i17.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i18 (.D(mic_shift_1_l[2]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[18])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i18.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i19 (.D(mic_shift_1_l[3]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[19])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i19.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i20 (.D(mic_shift_1_l[4]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[20])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i20.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i21 (.D(mic_shift_1_l[5]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[21])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i21.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i22 (.D(mic_shift_1_l[6]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[22])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i22.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i23 (.D(mic_shift_1_l[7]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[23])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i23.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i24 (.D(mic_shift_1_l[8]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[24])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i24.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i25 (.D(mic_shift_1_l[9]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[25])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i25.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i26 (.D(mic_shift_1_l[10]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[26])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i26.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i27 (.D(mic_shift_1_l[11]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[27])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i27.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i28 (.D(mic_shift_1_l[12]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[28])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i28.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i29 (.D(mic_shift_1_l[13]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[29])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i29.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i30 (.D(mic_shift_1_l[14]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[30])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i30.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i31 (.D(mic_shift_1_l[15]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[31])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i31.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i32 (.D(mic_data_0_c), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[32])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i32.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i33 (.D(mic_shift_0_r[0]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[33])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i33.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i34 (.D(mic_shift_0_r[1]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[34])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i34.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i35 (.D(mic_shift_0_r[2]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[35])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i35.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i36 (.D(mic_shift_0_r[3]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[36])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i36.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i37 (.D(mic_shift_0_r[4]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[37])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i37.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i38 (.D(mic_shift_0_r[5]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[38])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i38.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i39 (.D(mic_shift_0_r[6]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[39])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i39.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i40 (.D(mic_shift_0_r[7]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[40])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i40.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i41 (.D(mic_shift_0_r[8]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[41])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i41.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i42 (.D(mic_shift_0_r[9]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[42])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i42.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i43 (.D(mic_shift_0_r[10]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[43])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i43.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i44 (.D(mic_shift_0_r[11]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[44])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i44.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i45 (.D(mic_shift_0_r[12]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[45])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i45.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i46 (.D(mic_shift_0_r[13]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[46])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i46.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i47 (.D(mic_shift_0_r[14]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[47])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i47.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i48 (.D(mic_shift_0_l[0]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[48])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i48.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i49 (.D(mic_shift_0_l[1]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[49])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i49.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i50 (.D(mic_shift_0_l[2]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[50])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i50.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i51 (.D(mic_shift_0_l[3]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[51])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i51.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i52 (.D(mic_shift_0_l[4]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[52])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i52.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i53 (.D(mic_shift_0_l[5]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[53])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i53.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i54 (.D(mic_shift_0_l[6]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[54])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i54.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i55 (.D(mic_shift_0_l[7]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[55])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i55.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i56 (.D(mic_shift_0_l[8]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[56])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i56.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i57 (.D(mic_shift_0_l[9]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[57])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i57.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i58 (.D(mic_shift_0_l[10]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[58])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i58.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i59 (.D(mic_shift_0_l[11]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[59])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i59.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i60 (.D(mic_shift_0_l[12]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[60])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i60.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i61 (.D(mic_shift_0_l[13]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[61])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i61.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i62 (.D(mic_shift_0_l[14]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[62])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i62.GSR = "DISABLED";
    FD1P3AX mic_latest_i0_i63 (.D(mic_shift_0_l[15]), .SP(pll_clk_enable_426), 
            .CK(pll_clk), .Q(mic_latest[63])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_latest_i0_i63.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i2 (.D(\mic_acc_i[3] [1]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[3] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i2.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i3 (.D(\mic_acc_i[3] [2]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[3] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i3.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i4 (.D(\mic_acc_i[3] [3]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[3] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i4.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i5 (.D(\mic_acc_i[3] [4]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[3] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i5.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i6 (.D(\mic_acc_i[3] [5]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[3] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i6.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i7 (.D(\mic_acc_i[3] [6]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[3] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i7.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i8 (.D(\mic_acc_i[3] [7]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[3] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i8.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i9 (.D(\mic_acc_i[2] [0]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[2] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i9.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i10 (.D(\mic_acc_i[2] [1]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[2] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i10.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i11 (.D(\mic_acc_i[2] [2]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[2] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i11.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i12 (.D(\mic_acc_i[2] [3]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[2] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i12.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i13 (.D(\mic_acc_i[2] [4]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[2] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i13.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i14 (.D(\mic_acc_i[2] [5]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[2] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i14.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i15 (.D(\mic_acc_i[2] [6]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[2] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i15.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i16 (.D(\mic_acc_i[2] [7]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[2] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i16.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i17 (.D(\mic_acc_i[1] [0]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[1] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i17.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i18 (.D(\mic_acc_i[1] [1]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[1] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i18.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i19 (.D(\mic_acc_i[1] [2]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[1] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i19.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i20 (.D(\mic_acc_i[1] [3]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[1] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i20.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i21 (.D(\mic_acc_i[1] [4]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[1] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i21.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i22 (.D(\mic_acc_i[1] [5]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[1] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i22.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i23 (.D(\mic_acc_i[1] [6]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[1] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i23.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i24 (.D(\mic_acc_i[1] [7]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[1] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i24.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i25 (.D(\mic_acc_i[0] [0]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[0] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i25.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i26 (.D(\mic_acc_i[0] [1]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[0] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i26.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i27 (.D(\mic_acc_i[0] [2]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[0] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i27.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i28 (.D(\mic_acc_i[0] [3]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[0] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i28.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i29 (.D(\mic_acc_i[0] [4]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[0] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i29.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i30 (.D(\mic_acc_i[0] [5]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[0] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i30.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i31 (.D(\mic_acc_i[0] [6]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[0] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i31.GSR = "DISABLED";
    FD1P3AX mic_win_i_3___i32 (.D(\mic_acc_i[0] [7]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_i[0] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_i_3___i32.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i2 (.D(\mic_acc_q[3] [1]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[3] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i2.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i3 (.D(\mic_acc_q[3] [2]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[3] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i3.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i4 (.D(\mic_acc_q[3] [3]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[3] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i4.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i5 (.D(\mic_acc_q[3] [4]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[3] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i5.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i6 (.D(\mic_acc_q[3] [5]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[3] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i6.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i7 (.D(\mic_acc_q[3] [6]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[3] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i7.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i8 (.D(\mic_acc_q[3] [7]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[3] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i8.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i9 (.D(\mic_acc_q[2] [0]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[2] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i9.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i10 (.D(\mic_acc_q[2] [1]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[2] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i10.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i11 (.D(\mic_acc_q[2] [2]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[2] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i11.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i12 (.D(\mic_acc_q[2] [3]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[2] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i12.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i13 (.D(\mic_acc_q[2] [4]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[2] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i13.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i14 (.D(\mic_acc_q[2] [5]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[2] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i14.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i15 (.D(\mic_acc_q[2] [6]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[2] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i15.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i16 (.D(\mic_acc_q[2] [7]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[2] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i16.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i17 (.D(\mic_acc_q[1] [0]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[1] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i17.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i18 (.D(\mic_acc_q[1] [1]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[1] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i18.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i19 (.D(\mic_acc_q[1] [2]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[1] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i19.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i20 (.D(\mic_acc_q[1] [3]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[1] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i20.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i21 (.D(\mic_acc_q[1] [4]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[1] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i21.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i22 (.D(\mic_acc_q[1] [5]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[1] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i22.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i23 (.D(\mic_acc_q[1] [6]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[1] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i23.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i24 (.D(\mic_acc_q[1] [7]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[1] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i24.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i25 (.D(\mic_acc_q[0] [0]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[0] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i25.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i26 (.D(\mic_acc_q[0] [1]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[0] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i26.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i27 (.D(\mic_acc_q[0] [2]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[0] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i27.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i28 (.D(\mic_acc_q[0] [3]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[0] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i28.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i29 (.D(\mic_acc_q[0] [4]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[0] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i29.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i30 (.D(\mic_acc_q[0] [5]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[0] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i30.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i31 (.D(\mic_acc_q[0] [6]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[0] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i31.GSR = "DISABLED";
    FD1P3AX mic_win_q_3___i32 (.D(\mic_acc_q[0] [7]), .SP(pll_clk_enable_488), 
            .CK(pll_clk), .Q(\mic_win_q[0] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_win_q_3___i32.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i1 (.D(n17888), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i1.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i2 (.D(n17890), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i2.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i3 (.D(n17892), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i3.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i4 (.D(n17894), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i4.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i5 (.D(n17896), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i5.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i6 (.D(n17898), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i6.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i7 (.D(n17900), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i7.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i8 (.D(n17902), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i8.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i9 (.D(n17904), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[9])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i9.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i10 (.D(n17906), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[10])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i10.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i11 (.D(n17908), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[11])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i11.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i12 (.D(n17910), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[12])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i12.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i13 (.D(n17912), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i13.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i14 (.D(n17914), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[14])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i14.GSR = "DISABLED";
    FD1P3AX mic_gate_wait_i0_i15 (.D(n17916), .SP(pll_clk_enable_503), .CK(pll_clk), 
            .Q(mic_gate_wait[15])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_wait_i0_i15.GSR = "DISABLED";
    FD1P3IX mic_cfg_settle_i1 (.D(n25923), .SP(mic_acc_busy_N_2299), .CD(mic_cfg_settle_3__N_2146), 
            .CK(pll_clk), .Q(mic_cfg_settle[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_settle_i1.GSR = "DISABLED";
    FD1P3IX mic_cfg_settle_i3 (.D(n25925), .SP(mic_acc_busy_N_2299), .CD(mic_cfg_settle_3__N_2146), 
            .CK(pll_clk), .Q(mic_cfg_settle[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_settle_i3.GSR = "DISABLED";
    FD1P3AX mic_ram_wr_addr_i0_i1 (.D(mic_acc_word[1]), .SP(mic_ram_we_N_2683), 
            .CK(pll_clk), .Q(mic_ram_wr_addr[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_addr_i0_i1.GSR = "DISABLED";
    FD1P3AX mic_ram_wr_addr_i0_i2 (.D(mic_acc_word[2]), .SP(mic_ram_we_N_2683), 
            .CK(pll_clk), .Q(mic_ram_wr_addr[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_addr_i0_i2.GSR = "DISABLED";
    FD1P3AX mic_ram_wr_addr_i0_i3 (.D(mic_acc_gate[0]), .SP(mic_ram_we_N_2683), 
            .CK(pll_clk), .Q(mic_ram_wr_addr[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_addr_i0_i3.GSR = "DISABLED";
    FD1P3AX mic_ram_wr_addr_i0_i4 (.D(mic_acc_gate[1]), .SP(mic_ram_we_N_2683), 
            .CK(pll_clk), .Q(mic_ram_wr_addr[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_addr_i0_i4.GSR = "DISABLED";
    FD1P3AX mic_ram_wr_addr_i0_i5 (.D(mic_acc_gate[2]), .SP(mic_ram_we_N_2683), 
            .CK(pll_clk), .Q(mic_ram_wr_addr[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_addr_i0_i5.GSR = "DISABLED";
    FD1P3AX mic_ram_wr_addr_i0_i6 (.D(mic_acc_gate[3]), .SP(mic_ram_we_N_2683), 
            .CK(pll_clk), .Q(mic_ram_wr_addr[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_addr_i0_i6.GSR = "DISABLED";
    FD1P3AX mic_ram_wr_addr_i0_i7 (.D(mic_acc_gate[4]), .SP(mic_ram_we_N_2683), 
            .CK(pll_clk), .Q(mic_ram_wr_addr[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_addr_i0_i7.GSR = "DISABLED";
    FD1P3AX mic_ram_wr_addr_i0_i8 (.D(mic_acc_gate[5]), .SP(mic_ram_we_N_2683), 
            .CK(pll_clk), .Q(mic_ram_wr_addr[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_addr_i0_i8.GSR = "DISABLED";
    LUT4 i6959_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[9]), 
         .D(n17903), .Z(n17904)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6959_3_lut_4_lut.init = 16'hf780;
    FD1S3AX mic_acc_state_i1 (.D(mic_acc_state_2__N_750[1]), .CK(pll_clk), 
            .Q(mic_acc_state[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_state_i1.GSR = "DISABLED";
    LUT4 i1_2_lut_adj_258 (.A(build_idle_N_2724), .B(frame_req), .Z(n25401)) /* synthesis lut_function=(!((B)+!A)) */ ;
    defparam i1_2_lut_adj_258.init = 16'h2222;
    LUT4 i3519_2_lut (.A(mic_acc_word[1]), .B(mic_acc_word[0]), .Z(n7026)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(983[37:56])
    defparam i3519_2_lut.init = 16'h6666;
    LUT4 active_bank_I_0_1_lut (.A(active_bank), .Z(active_bank_N_898)) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(323[34:46])
    defparam active_bank_I_0_1_lut.init = 16'h5555;
    LUT4 i2_3_lut_adj_259 (.A(n4_adj_3354), .B(pcm_payload_bit[6]), .C(pcm_rd_ptr_spi[2]), 
         .Z(pcm_spi_sample_15__N_1381[2])) /* synthesis lut_function=(A (B (C)+!B !(C))+!A !(B (C)+!B !(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(430[18:55])
    defparam i2_3_lut_adj_259.init = 16'h9696;
    CCU2D fpga_time_3122_add_4_15 (.A0(fpga_time[13]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[14]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24351), .COUT(n24352), .S0(n152), .S1(n151));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_15.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_15.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_15.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_15.INJECT1_1 = "NO";
    FD1P3AX build_level_i0_i1 (.D(pending_mod_level[1]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(build_level[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_i0_i1.GSR = "DISABLED";
    FD1P3AX build_level_i0_i2 (.D(pending_mod_level[2]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(build_level[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_i0_i2.GSR = "DISABLED";
    FD1P3AX build_level_i0_i3 (.D(pending_mod_level[3]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(build_level[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_i0_i3.GSR = "DISABLED";
    FD1P3AX build_level_i0_i4 (.D(pending_mod_level[4]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(build_level[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_i0_i4.GSR = "DISABLED";
    FD1P3AX build_level_i0_i5 (.D(pending_mod_level[5]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(build_level[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_i0_i5.GSR = "DISABLED";
    FD1P3AX build_level_i0_i6 (.D(pending_mod_level[6]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(build_level[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_i0_i6.GSR = "DISABLED";
    FD1P3AX build_level_i0_i7 (.D(pending_mod_level[7]), .SP(pll_clk_enable_510), 
            .CK(pll_clk), .Q(build_level[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam build_level_i0_i7.GSR = "DISABLED";
    FD1S3AX us_tx_i2 (.D(us_tx_next[1]), .CK(pll_clk), .Q(us_tx_c_1)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i2.GSR = "DISABLED";
    FD1S3AX us_tx_i3 (.D(us_tx_next[2]), .CK(pll_clk), .Q(us_tx_c_2)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i3.GSR = "DISABLED";
    FD1S3AX us_tx_i4 (.D(us_tx_next[3]), .CK(pll_clk), .Q(us_tx_c_3)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i4.GSR = "DISABLED";
    FD1S3AX us_tx_i5 (.D(us_tx_next[4]), .CK(pll_clk), .Q(us_tx_c_4)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i5.GSR = "DISABLED";
    FD1S3AX us_tx_i6 (.D(us_tx_next[5]), .CK(pll_clk), .Q(us_tx_c_5)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i6.GSR = "DISABLED";
    FD1S3AX us_tx_i7 (.D(us_tx_next[6]), .CK(pll_clk), .Q(us_tx_c_6)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i7.GSR = "DISABLED";
    FD1S3AX us_tx_i8 (.D(us_tx_next[7]), .CK(pll_clk), .Q(us_tx_c_7)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i8.GSR = "DISABLED";
    FD1S3AX us_tx_i9 (.D(us_tx_next[8]), .CK(pll_clk), .Q(us_tx_c_8)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i9.GSR = "DISABLED";
    FD1S3AX us_tx_i10 (.D(us_tx_next[9]), .CK(pll_clk), .Q(us_tx_c_9)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i10.GSR = "DISABLED";
    FD1S3AX us_tx_i11 (.D(us_tx_next[10]), .CK(pll_clk), .Q(us_tx_c_10)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i11.GSR = "DISABLED";
    FD1S3AX us_tx_i12 (.D(us_tx_next[11]), .CK(pll_clk), .Q(us_tx_c_11)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i12.GSR = "DISABLED";
    FD1S3AX us_tx_i13 (.D(us_tx_next[12]), .CK(pll_clk), .Q(us_tx_c_12)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i13.GSR = "DISABLED";
    FD1S3AX us_tx_i14 (.D(us_tx_next[13]), .CK(pll_clk), .Q(us_tx_c_13)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i14.GSR = "DISABLED";
    FD1S3AX us_tx_i15 (.D(us_tx_next[14]), .CK(pll_clk), .Q(us_tx_c_14)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i15.GSR = "DISABLED";
    FD1S3AX us_tx_i16 (.D(us_tx_next[15]), .CK(pll_clk), .Q(us_tx_c_15)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i16.GSR = "DISABLED";
    FD1S3AX us_tx_i17 (.D(us_tx_next[16]), .CK(pll_clk), .Q(us_tx_c_16)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i17.GSR = "DISABLED";
    FD1S3AX us_tx_i18 (.D(us_tx_next[17]), .CK(pll_clk), .Q(us_tx_c_17)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i18.GSR = "DISABLED";
    FD1S3AX us_tx_i19 (.D(us_tx_next[18]), .CK(pll_clk), .Q(us_tx_c_18)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i19.GSR = "DISABLED";
    FD1S3AX us_tx_i20 (.D(us_tx_next[19]), .CK(pll_clk), .Q(us_tx_c_19)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i20.GSR = "DISABLED";
    FD1S3AX us_tx_i21 (.D(us_tx_next[20]), .CK(pll_clk), .Q(us_tx_c_20)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i21.GSR = "DISABLED";
    FD1S3AX us_tx_i22 (.D(us_tx_next[21]), .CK(pll_clk), .Q(us_tx_c_21)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i22.GSR = "DISABLED";
    FD1S3AX us_tx_i23 (.D(us_tx_next[22]), .CK(pll_clk), .Q(us_tx_c_22)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i23.GSR = "DISABLED";
    FD1S3AX us_tx_i24 (.D(us_tx_next[23]), .CK(pll_clk), .Q(us_tx_c_23)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i24.GSR = "DISABLED";
    FD1S3AX us_tx_i25 (.D(us_tx_next[24]), .CK(pll_clk), .Q(us_tx_c_24)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i25.GSR = "DISABLED";
    FD1S3AX us_tx_i26 (.D(us_tx_next[25]), .CK(pll_clk), .Q(us_tx_c_25)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i26.GSR = "DISABLED";
    FD1S3AX us_tx_i27 (.D(us_tx_next[26]), .CK(pll_clk), .Q(us_tx_c_26)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i27.GSR = "DISABLED";
    FD1S3AX us_tx_i28 (.D(us_tx_next[27]), .CK(pll_clk), .Q(us_tx_c_27)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i28.GSR = "DISABLED";
    FD1S3AX us_tx_i29 (.D(us_tx_next[28]), .CK(pll_clk), .Q(us_tx_c_28)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i29.GSR = "DISABLED";
    FD1S3AX us_tx_i30 (.D(us_tx_next[29]), .CK(pll_clk), .Q(us_tx_c_29)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i30.GSR = "DISABLED";
    FD1S3AX us_tx_i31 (.D(us_tx_next[30]), .CK(pll_clk), .Q(us_tx_c_30)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i31.GSR = "DISABLED";
    FD1S3AX us_tx_i32 (.D(us_tx_next[31]), .CK(pll_clk), .Q(us_tx_c_31)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i32.GSR = "DISABLED";
    FD1S3AX us_tx_i33 (.D(us_tx_next[32]), .CK(pll_clk), .Q(us_tx_c_32)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i33.GSR = "DISABLED";
    FD1S3AX us_tx_i34 (.D(us_tx_next[33]), .CK(pll_clk), .Q(us_tx_c_33)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i34.GSR = "DISABLED";
    FD1S3AX us_tx_i35 (.D(us_tx_next[34]), .CK(pll_clk), .Q(us_tx_c_34)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i35.GSR = "DISABLED";
    FD1S3AX us_tx_i36 (.D(us_tx_next[35]), .CK(pll_clk), .Q(us_tx_c_35)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i36.GSR = "DISABLED";
    FD1S3AX us_tx_i37 (.D(us_tx_next[36]), .CK(pll_clk), .Q(us_tx_c_36)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i37.GSR = "DISABLED";
    FD1S3AX us_tx_i38 (.D(us_tx_next[37]), .CK(pll_clk), .Q(us_tx_c_37)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i38.GSR = "DISABLED";
    FD1S3AX us_tx_i39 (.D(us_tx_next[38]), .CK(pll_clk), .Q(us_tx_c_38)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i39.GSR = "DISABLED";
    FD1S3AX us_tx_i40 (.D(us_tx_next[39]), .CK(pll_clk), .Q(us_tx_c_39)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i40.GSR = "DISABLED";
    FD1S3AX us_tx_i41 (.D(us_tx_next[40]), .CK(pll_clk), .Q(us_tx_c_40)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i41.GSR = "DISABLED";
    FD1S3AX us_tx_i42 (.D(us_tx_next[41]), .CK(pll_clk), .Q(us_tx_c_41)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i42.GSR = "DISABLED";
    FD1S3AX us_tx_i43 (.D(us_tx_next[42]), .CK(pll_clk), .Q(us_tx_c_42)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i43.GSR = "DISABLED";
    FD1S3AX us_tx_i44 (.D(us_tx_next[43]), .CK(pll_clk), .Q(us_tx_c_43)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i44.GSR = "DISABLED";
    FD1S3AX us_tx_i45 (.D(us_tx_next[44]), .CK(pll_clk), .Q(us_tx_c_44)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i45.GSR = "DISABLED";
    FD1S3AX us_tx_i46 (.D(us_tx_next[45]), .CK(pll_clk), .Q(us_tx_c_45)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i46.GSR = "DISABLED";
    FD1S3AX us_tx_i47 (.D(us_tx_next[46]), .CK(pll_clk), .Q(us_tx_c_46)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i47.GSR = "DISABLED";
    FD1S3AX us_tx_i48 (.D(us_tx_next[47]), .CK(pll_clk), .Q(us_tx_c_47)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i48.GSR = "DISABLED";
    FD1S3AX us_tx_i49 (.D(us_tx_next[48]), .CK(pll_clk), .Q(us_tx_c_48)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i49.GSR = "DISABLED";
    FD1S3AX us_tx_i50 (.D(us_tx_next[49]), .CK(pll_clk), .Q(us_tx_c_49)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i50.GSR = "DISABLED";
    FD1S3AX us_tx_i51 (.D(us_tx_next[50]), .CK(pll_clk), .Q(us_tx_c_50)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i51.GSR = "DISABLED";
    FD1S3AX us_tx_i52 (.D(us_tx_next[51]), .CK(pll_clk), .Q(us_tx_c_51)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i52.GSR = "DISABLED";
    FD1S3AX us_tx_i53 (.D(us_tx_next[52]), .CK(pll_clk), .Q(us_tx_c_52)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i53.GSR = "DISABLED";
    FD1S3AX us_tx_i54 (.D(us_tx_next[53]), .CK(pll_clk), .Q(us_tx_c_53)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i54.GSR = "DISABLED";
    FD1S3AX us_tx_i55 (.D(us_tx_next[54]), .CK(pll_clk), .Q(us_tx_c_54)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i55.GSR = "DISABLED";
    FD1S3AX us_tx_i56 (.D(us_tx_next[55]), .CK(pll_clk), .Q(us_tx_c_55)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i56.GSR = "DISABLED";
    FD1S3AX us_tx_i57 (.D(us_tx_next[56]), .CK(pll_clk), .Q(us_tx_c_56)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i57.GSR = "DISABLED";
    FD1S3AX us_tx_i58 (.D(us_tx_next[57]), .CK(pll_clk), .Q(us_tx_c_57)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i58.GSR = "DISABLED";
    FD1S3AX us_tx_i59 (.D(us_tx_next[58]), .CK(pll_clk), .Q(us_tx_c_58)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i59.GSR = "DISABLED";
    FD1S3AX us_tx_i60 (.D(us_tx_next[59]), .CK(pll_clk), .Q(us_tx_c_59)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i60.GSR = "DISABLED";
    FD1S3AX us_tx_i61 (.D(us_tx_next[60]), .CK(pll_clk), .Q(us_tx_c_60)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i61.GSR = "DISABLED";
    FD1S3AX us_tx_i62 (.D(us_tx_next[61]), .CK(pll_clk), .Q(us_tx_c_61)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i62.GSR = "DISABLED";
    FD1S3AX us_tx_i63 (.D(us_tx_next[62]), .CK(pll_clk), .Q(us_tx_c_62)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i63.GSR = "DISABLED";
    FD1S3AX us_tx_i64 (.D(us_tx_next[63]), .CK(pll_clk), .Q(us_tx_c_63)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i64.GSR = "DISABLED";
    FD1S3AX us_tx_i65 (.D(us_tx_next[64]), .CK(pll_clk), .Q(us_tx_c_64)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i65.GSR = "DISABLED";
    FD1S3AX us_tx_i66 (.D(us_tx_next[65]), .CK(pll_clk), .Q(us_tx_c_65)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i66.GSR = "DISABLED";
    FD1S3AX us_tx_i67 (.D(us_tx_next[66]), .CK(pll_clk), .Q(us_tx_c_66)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i67.GSR = "DISABLED";
    FD1S3AX us_tx_i68 (.D(us_tx_next[67]), .CK(pll_clk), .Q(us_tx_c_67)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i68.GSR = "DISABLED";
    FD1S3AX us_tx_i69 (.D(us_tx_next[68]), .CK(pll_clk), .Q(us_tx_c_68)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i69.GSR = "DISABLED";
    FD1S3AX us_tx_i70 (.D(us_tx_next[69]), .CK(pll_clk), .Q(us_tx_c_69)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i70.GSR = "DISABLED";
    FD1S3AX us_tx_i71 (.D(us_tx_next[70]), .CK(pll_clk), .Q(us_tx_c_70)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i71.GSR = "DISABLED";
    FD1S3AX us_tx_i72 (.D(us_tx_next[71]), .CK(pll_clk), .Q(us_tx_c_71)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i72.GSR = "DISABLED";
    FD1S3AX us_tx_i73 (.D(us_tx_next[72]), .CK(pll_clk), .Q(us_tx_c_72)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i73.GSR = "DISABLED";
    FD1S3AX us_tx_i74 (.D(us_tx_next[73]), .CK(pll_clk), .Q(us_tx_c_73)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i74.GSR = "DISABLED";
    FD1S3AX us_tx_i75 (.D(us_tx_next[74]), .CK(pll_clk), .Q(us_tx_c_74)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i75.GSR = "DISABLED";
    FD1S3AX us_tx_i76 (.D(us_tx_next[75]), .CK(pll_clk), .Q(us_tx_c_75)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i76.GSR = "DISABLED";
    FD1S3AX us_tx_i77 (.D(us_tx_next[76]), .CK(pll_clk), .Q(us_tx_c_76)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i77.GSR = "DISABLED";
    FD1S3AX us_tx_i78 (.D(us_tx_next[77]), .CK(pll_clk), .Q(us_tx_c_77)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i78.GSR = "DISABLED";
    FD1S3AX us_tx_i79 (.D(us_tx_next[78]), .CK(pll_clk), .Q(us_tx_c_78)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i79.GSR = "DISABLED";
    FD1S3AX us_tx_i80 (.D(us_tx_next[79]), .CK(pll_clk), .Q(us_tx_c_79)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i80.GSR = "DISABLED";
    FD1S3AX us_tx_i81 (.D(us_tx_next[80]), .CK(pll_clk), .Q(us_tx_c_80)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i81.GSR = "DISABLED";
    FD1S3AX us_tx_i82 (.D(us_tx_next[81]), .CK(pll_clk), .Q(us_tx_c_81)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i82.GSR = "DISABLED";
    FD1S3AX us_tx_i83 (.D(us_tx_next[82]), .CK(pll_clk), .Q(us_tx_c_82)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i83.GSR = "DISABLED";
    FD1S3AX us_tx_i84 (.D(us_tx_next[83]), .CK(pll_clk), .Q(us_tx_c_83)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1022[12:52])
    defparam us_tx_i84.GSR = "DISABLED";
    FD1S3AX pll_lock_sync_i1 (.D(pll_lock_sync[0]), .CK(pll_clk), .Q(status_flags_wire_15__N_1365[13])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(119[12:77])
    defparam pll_lock_sync_i1.GSR = "DISABLED";
    LUT4 n27053_bdd_4_lut (.A(n27053), .B(\mic_win_q[0] [1]), .C(\mic_win_i[0] [1]), 
         .D(mic_acc_word[0]), .Z(n27056)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27053_bdd_4_lut.init = 16'haad8;
    LUT4 status_next_bit_N_2770_2__bdd_4_lut_15652_4_lut (.A(status_next_index[2]), 
         .B(n26905), .C(n26984), .D(status_next_index[3]), .Z(n26987)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;
    defparam status_next_bit_N_2770_2__bdd_4_lut_15652_4_lut.init = 16'h55d8;
    LUT4 i1_3_lut_4_lut_adj_260 (.A(n16_adj_3349), .B(n25404), .C(spi_byte_count[2]), 
         .D(spi_byte_count[3]), .Z(n6)) /* synthesis lut_function=(!(A+((C+(D))+!B))) */ ;
    defparam i1_3_lut_4_lut_adj_260.init = 16'h0004;
    LUT4 mic_acc_word_2__bdd_4_lut_15657 (.A(mic_acc_word[2]), .B(\mic_win_i[1] [1]), 
         .C(\mic_win_q[1] [1]), .D(mic_acc_word[0]), .Z(n27053)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15657.init = 16'he4aa;
    LUT4 i1_2_lut_3_lut_adj_261 (.A(pll_clk_enable_589), .B(mic_run_state_1__N_2410[1]), 
         .C(mic_acc_busy_N_2292), .Z(pll_clk_enable_185)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i1_2_lut_3_lut_adj_261.init = 16'hfefe;
    LUT4 n27107_bdd_4_lut_4_lut (.A(status_next_index[5]), .B(n24696), .C(n27062), 
         .D(n27107), .Z(n27110)) /* synthesis lut_function=(A (B (C+!(D))+!B (C (D)))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam n27107_bdd_4_lut_4_lut.init = 16'hf588;
    LUT4 i2_3_lut_4_lut_adj_262 (.A(n10838), .B(mod_settle[0]), .C(n17225), 
         .D(feed_rd_9__N_1712), .Z(pll_clk_enable_102)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i2_3_lut_4_lut_adj_262.init = 16'hfffe;
    LUT4 i1_2_lut_3_lut_4_lut_adj_263 (.A(pll_clk_enable_510), .B(link_timeout), 
         .C(stop_toggle_sync), .D(stop_toggle_seen), .Z(n16386)) /* synthesis lut_function=(A+(B+!(C (D)+!C !(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_3_lut_4_lut_adj_263.init = 16'heffe;
    LUT4 status_next_bit_N_2770_4__bdd_4_lut_4_lut_4_lut (.A(status_next_index[4]), 
         .B(n26990), .C(n26588), .D(status_next_index[5]), .Z(n27107)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_4__bdd_4_lut_4_lut_4_lut.init = 16'h55d8;
    LUT4 i1_2_lut_3_lut_adj_264 (.A(mod_settle[2]), .B(mod_settle[1]), .C(mod_settle[0]), 
         .Z(n16476)) /* synthesis lut_function=(A (B+(C))+!A !(B+(C))) */ ;
    defparam i1_2_lut_3_lut_adj_264.init = 16'ha9a9;
    LUT4 i1_2_lut_3_lut_4_lut_adj_265 (.A(feed_pop), .B(mod_settle[0]), 
         .C(n17225), .D(n21020), .Z(frame_req_mod_N_2752)) /* synthesis lut_function=(A+!(B (D)+!B ((D)+!C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(694[18] 704[12])
    defparam i1_2_lut_3_lut_4_lut_adj_265.init = 16'haafe;
    LUT4 i14961_2_lut_3_lut_4_lut (.A(spi_byte_count[0]), .B(n8), .C(spi_byte_count[2]), 
         .D(spi_byte_count[1]), .Z(spi1_sck_c_enable_101)) /* synthesis lut_function=(!(A+!(B (C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14961_2_lut_3_lut_4_lut.init = 16'h4000;
    LUT4 i2_2_lut_3_lut_4_lut (.A(spi_byte_count[8]), .B(spi_byte_count[6]), 
         .C(spi_byte_count[7]), .D(n38), .Z(n6_adj_3247)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;
    defparam i2_2_lut_3_lut_4_lut.init = 16'h0100;
    LUT4 i7_4_lut_adj_266 (.A(spi_rx_shift[3]), .B(spi_rx_shift[0]), .C(spi_rx_shift[4]), 
         .D(spi_rx_shift[1]), .Z(n18_adj_3237)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i7_4_lut_adj_266.init = 16'hfffe;
    LUT4 spi_version_5__bdd_4_lut_15896 (.A(spi_version[3]), .B(spi_version[1]), 
         .C(spi_version[6]), .D(n27406), .Z(n27407)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;
    defparam spi_version_5__bdd_4_lut_15896.init = 16'h0100;
    LUT4 i14369_4_lut (.A(spi_byte_count[3]), .B(spi_byte_count[6]), .C(spi_expected_last[3]), 
         .D(spi_expected_last[6]), .Z(n25492)) /* synthesis lut_function=(!(A (B (C (D))+!B !((D)+!C))+!A !(B (C+!(D))+!B (C+(D))))) */ ;
    defparam i14369_4_lut.init = 16'h7bde;
    LUT4 i1_2_lut_4_lut_adj_267 (.A(spi_byte_count[1]), .B(spi_byte_count[0]), 
         .C(n8), .D(spi_byte_count[2]), .Z(spi1_sck_c_enable_109)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i1_2_lut_4_lut_adj_267.init = 16'h8000;
    LUT4 status_next_bit_N_2770_4__bdd_4_lut_15690_4_lut_4_lut (.A(status_next_index[4]), 
         .B(n109_adj_3234), .C(n124), .D(status_next_index[5]), .Z(n26999)) /* synthesis lut_function=(!(A ((D)+!B)+!A !(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_N_2770_4__bdd_4_lut_15690_4_lut_4_lut.init = 16'h55d8;
    LUT4 i7013_3_lut (.A(pll_clk_enable_589), .B(n17014), .C(mic_cfg_hold_spi[6]), 
         .Z(n17956)) /* synthesis lut_function=(A (B (C)+!B !(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i7013_3_lut.init = 16'h8282;
    LUT4 i5_3_lut_adj_268 (.A(mic_cfg_hold_spi[3]), .B(n10_adj_3332), .C(mic_cfg_hold_spi[5]), 
         .Z(n17014)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i5_3_lut_adj_268.init = 16'hfefe;
    LUT4 i4_4_lut_adj_269 (.A(mic_cfg_hold_spi[4]), .B(mic_cfg_hold_spi[2]), 
         .C(mic_cfg_hold_spi[0]), .D(mic_cfg_hold_spi[1]), .Z(n10_adj_3332)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i4_4_lut_adj_269.init = 16'hfffe;
    LUT4 i1_2_lut_3_lut_4_lut_adj_270 (.A(spi_byte_count[8]), .B(spi_byte_count[6]), 
         .C(spi_byte_count[7]), .D(spi_byte_count[5]), .Z(n13_adj_3225)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;
    defparam i1_2_lut_3_lut_4_lut_adj_270.init = 16'h0100;
    LUT4 i13335_2_lut_3_lut_4_lut (.A(feed_wr[6]), .B(mod_settle[0]), .C(n17225), 
         .D(n21020), .Z(n23623)) /* synthesis lut_function=(!((B (D)+!B ((D)+!C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i13335_2_lut_3_lut_4_lut.init = 16'h00a8;
    LUT4 i10219_2_lut_3_lut_4_lut (.A(spi_byte_count[8]), .B(spi_byte_count[6]), 
         .C(spi_byte_count[7]), .D(spi_byte_count[5]), .Z(n21141)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i10219_2_lut_3_lut_4_lut.init = 16'hfffe;
    LUT4 n27059_bdd_4_lut (.A(n27059), .B(n26825), .C(n26821), .D(status_next_bit_N_2770[3]), 
         .Z(n27062)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27059_bdd_4_lut.init = 16'haad8;
    LUT4 i13336_2_lut_3_lut_4_lut (.A(feed_wr[7]), .B(mod_settle[0]), .C(n17225), 
         .D(n21020), .Z(n23621)) /* synthesis lut_function=(!((B (D)+!B ((D)+!C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i13336_2_lut_3_lut_4_lut.init = 16'h00a8;
    LUT4 i3_4_lut_adj_271 (.A(spi_extension_length[3]), .B(spi_extension_length[4]), 
         .C(spi_extension_length[0]), .D(n25436), .Z(n21157)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i3_4_lut_adj_271.init = 16'hfffe;
    LUT4 i10084_2_lut (.A(spi_extension_length[6]), .B(spi_extension_length[7]), 
         .Z(n21005)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i10084_2_lut.init = 16'heeee;
    LUT4 i1_2_lut_adj_272 (.A(spi_extension_length[1]), .B(spi_extension_length[2]), 
         .Z(n25436)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i1_2_lut_adj_272.init = 16'heeee;
    LUT4 n28244_bdd_3_lut (.A(n28244), .B(n28241), .C(status_bit_index[1]), 
         .Z(n28245)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam n28244_bdd_3_lut.init = 16'hcaca;
    LUT4 mic_cfg_count_1__bdd_3_lut (.A(mic_cfg_count[1]), .B(mic_cfg_count[3]), 
         .C(status_bit_index[1]), .Z(n28337)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam mic_cfg_count_1__bdd_3_lut.init = 16'hacac;
    LUT4 n27071_bdd_4_lut_then_3_lut (.A(mic_block_count[0]), .B(mic_block_count[2]), 
         .C(status_bit_index[1]), .Z(n27913)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27071_bdd_4_lut_then_3_lut.init = 16'hacac;
    LUT4 i1_3_lut_adj_273 (.A(spi_bit_count_2__N_1425), .B(n21121), .C(n27801), 
         .Z(compact_end)) /* synthesis lut_function=(!((B+(C))+!A)) */ ;
    defparam i1_3_lut_adj_273.init = 16'h0202;
    LUT4 i14959_2_lut_3_lut_4_lut (.A(n21845), .B(n17144), .C(spi_byte_count[1]), 
         .D(spi_byte_count[0]), .Z(spi1_sck_c_enable_139)) /* synthesis lut_function=(!(((C+(D))+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14959_2_lut_3_lut_4_lut.init = 16'h0008;
    LUT4 n27071_bdd_4_lut_else_3_lut (.A(mic_block_count[1]), .B(mic_block_count[3]), 
         .C(status_bit_index[1]), .Z(n27912)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27071_bdd_4_lut_else_3_lut.init = 16'hacac;
    LUT4 spi_command_7__I_0_i9_2_lut (.A(spi_command[0]), .B(spi_command[1]), 
         .Z(n9_adj_3314)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(157[61:83])
    defparam spi_command_7__I_0_i9_2_lut.init = 16'heeee;
    LUT4 i14997_3_lut_4_lut (.A(n21845), .B(n17144), .C(spi_byte_count[0]), 
         .D(spi_byte_count[1]), .Z(spi1_sck_c_enable_131)) /* synthesis lut_function=(!(((C+!(D))+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14997_3_lut_4_lut.init = 16'h0800;
    LUT4 i2_3_lut_4_lut_adj_274 (.A(n21845), .B(n17144), .C(spi_byte_count[0]), 
         .D(spi_byte_count[1]), .Z(spi1_sck_c_enable_147)) /* synthesis lut_function=(!((((D)+!C)+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i2_3_lut_4_lut_adj_274.init = 16'h0080;
    LUT4 i9735_4_lut (.A(ev_rd_data[58]), .B(ev_in_clear), .C(ev_ch_hi_7), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[58])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9735_4_lut.init = 16'h1222;
    LUT4 mux_3392_i1_3_lut (.A(n14272), .B(n14273), .C(n14271), .Z(rd_data_7__N_2913[0])) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mux_3392_i1_3_lut.init = 16'hcaca;
    LUT4 i10_4_lut (.A(n25574), .B(n25568), .C(n25570), .D(n18_adj_3346), 
         .Z(n14271)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;
    defparam i10_4_lut.init = 16'h0100;
    LUT4 i3_4_lut_adj_275 (.A(n20469), .B(spi_byte_count[4]), .C(n8_adj_3339), 
         .D(n17216), .Z(n24568)) /* synthesis lut_function=((B+(C+(D)))+!A) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(492[25:31])
    defparam i3_4_lut_adj_275.init = 16'hfffd;
    LUT4 i9549_2_lut (.A(spi_byte_count[1]), .B(spi_byte_count[0]), .Z(n20469)) /* synthesis lut_function=(A (B)) */ ;
    defparam i9549_2_lut.init = 16'h8888;
    LUT4 i14449_4_lut (.A(n14255), .B(n14257), .C(n14256), .D(n14258), 
         .Z(n25574)) /* synthesis lut_function=(!(A (B (C (D))+!B !((D)+!C))+!A !(B (C+!(D))+!B (C+(D))))) */ ;
    defparam i14449_4_lut.init = 16'h7bde;
    LUT4 n27041_bdd_4_lut_then_3_lut (.A(n14313), .B(n14314), .C(status_bit_index[0]), 
         .Z(n27916)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27041_bdd_4_lut_then_3_lut.init = 16'hacac;
    LUT4 n27065_bdd_4_lut (.A(n27065), .B(\mic_win_q[0] [3]), .C(\mic_win_i[0] [3]), 
         .D(mic_acc_word[0]), .Z(n27068)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27065_bdd_4_lut.init = 16'haad8;
    LUT4 mic_acc_word_2__bdd_4_lut_15671 (.A(mic_acc_word[2]), .B(\mic_win_i[1] [3]), 
         .C(\mic_win_q[1] [3]), .D(mic_acc_word[0]), .Z(n27065)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15671.init = 16'he4aa;
    LUT4 i1686_3_lut_3_lut (.A(ev_fall), .B(ev_fall_N_2693), .C(ev_wrap), 
         .Z(n10134)) /* synthesis lut_function=(A (B (C))+!A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(757[21:29])
    defparam i1686_3_lut_3_lut.init = 16'hc4c4;
    LUT4 n27041_bdd_4_lut_else_3_lut (.A(n14297), .B(n14298), .C(status_bit_index[0]), 
         .Z(n27915)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27041_bdd_4_lut_else_3_lut.init = 16'hacac;
    LUT4 i14443_3_lut (.A(n14263), .B(n25526), .C(n14264), .Z(n25568)) /* synthesis lut_function=(A (B+!(C))+!A (B+(C))) */ ;
    defparam i14443_3_lut.init = 16'hdede;
    LUT4 i14761_2_lut_2_lut (.A(ev_fall), .B(ev_sum[7]), .Z(n25796)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(757[21:29])
    defparam i14761_2_lut_2_lut.init = 16'h4444;
    LUT4 i14445_4_lut (.A(n14251), .B(n14253), .C(n14252), .D(n14254), 
         .Z(n25570)) /* synthesis lut_function=(!(A (B (C (D))+!B !((D)+!C))+!A !(B (C+!(D))+!B (C+(D))))) */ ;
    defparam i14445_4_lut.init = 16'h7bde;
    LUT4 i7_4_lut_adj_276 (.A(n14259), .B(n25576), .C(n14270), .D(n14260), 
         .Z(n18_adj_3346)) /* synthesis lut_function=(!(A (B+!(C (D)))+!A (B+((D)+!C)))) */ ;
    defparam i7_4_lut_adj_276.init = 16'h2010;
    LUT4 mux_679_i12_3_lut_4_lut (.A(pending_sequence[11]), .B(accepted_sequence_spi[11]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[11])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i12_3_lut_4_lut.init = 16'hacaa;
    LUT4 i14402_4_lut (.A(n14261), .B(n14267), .C(n14262), .D(n14268), 
         .Z(n25526)) /* synthesis lut_function=(!(A (B (C (D))+!B !((D)+!C))+!A !(B (C+!(D))+!B (C+(D))))) */ ;
    defparam i14402_4_lut.init = 16'h7bde;
    LUT4 i14451_4_lut (.A(n14249), .B(n14265), .C(n14250), .D(n14266), 
         .Z(n25576)) /* synthesis lut_function=(!(A (B (C (D))+!B !((D)+!C))+!A !(B (C+!(D))+!B (C+(D))))) */ ;
    defparam i14451_4_lut.init = 16'h7bde;
    LUT4 mic_cfg_count_1__bdd_2_lut (.A(mic_cfg_count[5]), .B(status_bit_index[1]), 
         .Z(n28338)) /* synthesis lut_function=(A (B)) */ ;
    defparam mic_cfg_count_1__bdd_2_lut.init = 16'h8888;
    LUT4 i9734_4_lut (.A(ev_rd_data[59]), .B(ev_in_clear), .C(ev_ch_hi_7), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[59])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9734_4_lut.init = 16'h1222;
    LUT4 i14767_2_lut_2_lut (.A(ev_fall), .B(ev_sum[2]), .Z(n25730)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(757[21:29])
    defparam i14767_2_lut_2_lut.init = 16'h4444;
    LUT4 i14732_2_lut_2_lut (.A(ev_fall), .B(ev_sum[3]), .Z(n25788)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(757[21:29])
    defparam i14732_2_lut_2_lut.init = 16'h4444;
    LUT4 i14758_2_lut_2_lut (.A(ev_fall), .B(ev_sum[4]), .Z(n25790)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(757[21:29])
    defparam i14758_2_lut_2_lut.init = 16'h4444;
    LUT4 i2_4_lut_adj_277 (.A(n21143), .B(n10_adj_3333), .C(n14_adj_3313), 
         .D(n20403), .Z(invalid_frame_spi_N_2556)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;
    defparam i2_4_lut_adj_277.init = 16'h0100;
    LUT4 i14759_2_lut_2_lut (.A(ev_fall), .B(ev_sum[5]), .Z(n25792)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(757[21:29])
    defparam i14759_2_lut_2_lut.init = 16'h4444;
    LUT4 i10273_4_lut (.A(n9_adj_3314), .B(n21143), .C(spi_phase_only_N_2792), 
         .D(n17219), .Z(n21198)) /* synthesis lut_function=(A (B+(C))+!A (B+(C (D)))) */ ;
    defparam i10273_4_lut.init = 16'hfcec;
    LUT4 i14701_2_lut_2_lut (.A(ev_fall), .B(ev_sum[1]), .Z(n25725)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(757[21:29])
    defparam i14701_2_lut_2_lut.init = 16'h4444;
    LUT4 i14760_2_lut_2_lut (.A(ev_fall), .B(ev_sum[6]), .Z(n25794)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(757[21:29])
    defparam i14760_2_lut_2_lut.init = 16'h4444;
    LUT4 mux_679_i11_3_lut_4_lut (.A(pending_sequence[10]), .B(accepted_sequence_spi[10]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[10])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i11_3_lut_4_lut.init = 16'hacaa;
    LUT4 mux_1049_i1_4_lut_then_4_lut (.A(n10975), .B(mic_acc_state[0]), 
         .C(mic_gate_active), .D(mic_acc_gate_6__N_2283), .Z(n27919)) /* synthesis lut_function=(!(((C (D))+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(952[9] 972[12])
    defparam mux_1049_i1_4_lut_then_4_lut.init = 16'h0888;
    LUT4 mux_1049_i1_4_lut_else_4_lut (.A(n10975), .B(mic_acc_state[0]), 
         .C(mic_gate_active), .D(mic_acc_gate_6__N_2283), .Z(n27918)) /* synthesis lut_function=(!(A (B (C (D))+!B (C+!(D)))+!A (C+!(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(952[9] 972[12])
    defparam mux_1049_i1_4_lut_else_4_lut.init = 16'h0f88;
    LUT4 mic_cfg_count_0__bdd_3_lut_16456 (.A(mic_cfg_count[4]), .B(status_bit_index[1]), 
         .C(mic_cfg_count[6]), .Z(n28335)) /* synthesis lut_function=(A (B+(C))+!A !(B+!(C))) */ ;
    defparam mic_cfg_count_0__bdd_3_lut_16456.init = 16'hb8b8;
    LUT4 i4385_3_lut_4_lut (.A(ev_ch_lo_3), .B(ev_ch_hi_10), .C(n13601), 
         .D(n15319), .Z(n15320)) /* synthesis lut_function=(A (B (C+(D))+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(767[25:39])
    defparam i4385_3_lut_4_lut.init = 16'hff80;
    LUT4 mic_cfg_count_0__bdd_3_lut_16435 (.A(mic_cfg_count[0]), .B(mic_cfg_count[2]), 
         .C(status_bit_index[1]), .Z(n28334)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam mic_cfg_count_0__bdd_3_lut_16435.init = 16'hacac;
    LUT4 i3_4_lut_adj_278 (.A(n24603), .B(spi_rgb_start[7]), .C(n25407), 
         .D(n25449), .Z(n8_adj_3248)) /* synthesis lut_function=(!(A ((C+!(D))+!B)+!A !(B (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(142[36] 145[83])
    defparam i3_4_lut_adj_278.init = 16'h4c00;
    LUT4 i1_4_lut_adj_279 (.A(n8_adj_3339), .B(n25447), .C(spi_byte_count[5]), 
         .D(spi_byte_count[4]), .Z(n25449)) /* synthesis lut_function=(A (B+(C))+!A (B+(C (D)))) */ ;
    defparam i1_4_lut_adj_279.init = 16'hfcec;
    LUT4 i1_2_lut_adj_280 (.A(spi_byte_count[6]), .B(spi_byte_count[7]), 
         .Z(n25407)) /* synthesis lut_function=(A (B)) */ ;
    defparam i1_2_lut_adj_280.init = 16'h8888;
    LUT4 n27005_bdd_4_lut_then_3_lut (.A(n14315), .B(n14316), .C(status_bit_index[0]), 
         .Z(n27922)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27005_bdd_4_lut_then_3_lut.init = 16'hacac;
    LUT4 i1_4_lut_adj_281 (.A(n25436), .B(n25450), .C(spi_extension_length[5]), 
         .D(n4_adj_3249), .Z(n21143)) /* synthesis lut_function=(A (B+(C))+!A (B+(C (D)))) */ ;
    defparam i1_4_lut_adj_281.init = 16'hfcec;
    LUT4 i1_2_lut_3_lut_adj_282 (.A(ev_ch_lo_3), .B(ev_ch_hi_10), .C(n13601), 
         .Z(n17132)) /* synthesis lut_function=(!(A (B+!(C))+!A !(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(767[25:39])
    defparam i1_2_lut_3_lut_adj_282.init = 16'h7070;
    LUT4 i9733_4_lut (.A(ev_rd_data[60]), .B(ev_in_clear), .C(ev_ch_hi_7), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[60])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9733_4_lut.init = 16'h1222;
    LUT4 mux_679_i1_3_lut_4_lut (.A(pending_sequence[0]), .B(accepted_sequence_spi[0]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[0])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i1_3_lut_4_lut.init = 16'hacaa;
    umh_toggle_ram84 event_ram (.pll_clk(pll_clk), .ev_we(ev_we), .VCC_net(VCC_net), 
            .GND_net(GND_net), .rmw_slot({rmw_slot}), .event_rd_addr({event_rd_addr}), 
            .active_bank_N_898(active_bank_N_898), .ev_wr_data({ev_wr_data}), 
            .ev_rd_data({ev_rd_data})) /* synthesis syn_module_defined=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(328[22] 332[6])
    LUT4 spi1_miso_I_24_3_lut_4_lut (.A(status_bit_index[7]), .B(status_bit_index[8]), 
         .C(status_miso_bit), .D(spi1_miso_N_2454), .Z(spi1_miso_N_2453)) /* synthesis lut_function=(A (D)+!A (B (D)+!B (C))) */ ;
    defparam spi1_miso_I_24_3_lut_4_lut.init = 16'hfe10;
    FD1P3IX mic_cfg_gap_i2 (.D(mic_cfg_gap_w[2]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[2])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i2.GSR = "DISABLED";
    LUT4 spi_byte_count_8__I_0_i11_2_lut (.A(spi_byte_count[2]), .B(spi_byte_count[3]), 
         .Z(n8_adj_3339)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(458[57:94])
    defparam spi_byte_count_8__I_0_i11_2_lut.init = 16'heeee;
    PFUMX i16185 (.BLUT(n27915), .ALUT(n27916), .C0(pcm_spi_sample_15__N_1381[4]), 
          .Z(n27917));
    LUT4 i6957_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[8]), 
         .D(n17901), .Z(n17902)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6957_3_lut_4_lut.init = 16'hf780;
    LUT4 n27005_bdd_4_lut_else_3_lut (.A(n14299), .B(n14300), .C(status_bit_index[0]), 
         .Z(n27921)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n27005_bdd_4_lut_else_3_lut.init = 16'hacac;
    FD1P3IX mic_cfg_gap_i1 (.D(mic_cfg_gap_w[1]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i1.GSR = "DISABLED";
    LUT4 i9763_4_lut (.A(ev_rd_data[30]), .B(ev_in_clear), .C(ev_ch_hi_3), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[30])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9763_4_lut.init = 16'h1222;
    LUT4 mux_1625_i1_3_lut_4_lut (.A(status_bit_index[7]), .B(status_bit_index[8]), 
         .C(status_miso_bit), .D(n11_adj_3337), .Z(pcm_audio_miso_N_2783[0])) /* synthesis lut_function=(A (D)+!A (B (D)+!B (C))) */ ;
    defparam mux_1625_i1_3_lut_4_lut.init = 16'hfe10;
    LUT4 i13311_2_lut (.A(phase_step_s1), .B(global_phase_s2[0]), .Z(n45)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;
    defparam i13311_2_lut.init = 16'h6666;
    FD1P3AX mic_sample_count_3128__i1 (.D(n24), .SP(pll_clk_enable_528), 
            .CK(pll_clk), .Q(mic_sample_count[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(869[37:60])
    defparam mic_sample_count_3128__i1.GSR = "DISABLED";
    LUT4 ev_run_hold_s5_83__I_0_i73_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_72), .D(ev_run_hold_s5[72]), .Z(us_tx_next[72])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i73_3_lut_4_lut.init = 16'hbf40;
    LUT4 i2_3_lut_adj_283 (.A(n6_adj_3352), .B(pcm_payload_bit[7]), .C(pcm_rd_ptr_spi[3]), 
         .Z(pcm_spi_sample_15__N_1381[3])) /* synthesis lut_function=(A (B (C)+!B !(C))+!A !(B (C)+!B !(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(430[18:55])
    defparam i2_3_lut_adj_283.init = 16'h9696;
    LUT4 n10975_bdd_3_lut_4_lut (.A(pll_clk_enable_589), .B(mic_run_state_1__N_2410[1]), 
         .C(n10989), .D(n28090), .Z(pll_clk_enable_77)) /* synthesis lut_function=(A+(B+((D)+!C))) */ ;
    defparam n10975_bdd_3_lut_4_lut.init = 16'hffef;
    PFUMX i16183 (.BLUT(n27912), .ALUT(n27913), .C0(status_bit_index[0]), 
          .Z(n27914));
    FD1P3JX mic_lo_n_i1 (.D(mic_lo_n_next[1]), .SP(pll_clk_enable_587), 
            .PD(n22167), .CK(pll_clk), .Q(mic_lo_n[1])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_lo_n_i1.GSR = "DISABLED";
    FD1P3IX pcm_acc_i8 (.D(pcm_acc_next[8]), .SP(pll_clk_enable_521), .CD(n18950), 
            .CK(pll_clk), .Q(pcm_acc[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i8.GSR = "DISABLED";
    FD1P3IX pcm_acc_i7 (.D(pcm_acc_next[7]), .SP(pll_clk_enable_521), .CD(n18950), 
            .CK(pll_clk), .Q(pcm_acc[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i7.GSR = "DISABLED";
    FD1P3IX pcm_acc_i6 (.D(pcm_acc_next[6]), .SP(pll_clk_enable_521), .CD(n18950), 
            .CK(pll_clk), .Q(pcm_acc[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i6.GSR = "DISABLED";
    FD1P3IX pcm_acc_i5 (.D(pcm_acc_next[5]), .SP(pll_clk_enable_521), .CD(n18950), 
            .CK(pll_clk), .Q(pcm_acc[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i5.GSR = "DISABLED";
    FD1P3IX pcm_acc_i4 (.D(pcm_acc_next[4]), .SP(pll_clk_enable_521), .CD(n18950), 
            .CK(pll_clk), .Q(pcm_acc[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i4.GSR = "DISABLED";
    FD1P3IX pcm_acc_i1 (.D(pcm_acc_next[1]), .SP(pll_clk_enable_521), .CD(n18950), 
            .CK(pll_clk), .Q(pcm_acc[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i1.GSR = "DISABLED";
    FD1P3IX pcm_acc_i0 (.D(pcm_acc_next[0]), .SP(pll_clk_enable_521), .CD(n18950), 
            .CK(pll_clk), .Q(pcm_acc[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam pcm_acc_i0.GSR = "DISABLED";
    FD1P3IX mic_acc_word_i0 (.D(mic_acc_word_2__N_2332[0]), .SP(pll_clk_enable_522), 
            .CD(n27926), .CK(pll_clk), .Q(mic_acc_word[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_word_i0.GSR = "DISABLED";
    FD1P3IX mic_ram_wr_data_i0_i0 (.D(mic_ram_wr_data_15__N_2316[0]), .SP(mic_ram_we_N_2683), 
            .CD(n18035), .CK(pll_clk), .Q(mic_ram_wr_data[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_ram_wr_data_i0_i0.GSR = "DISABLED";
    FD1P3IX mic_acc_busy_1348 (.D(mic_acc_busy_N_2293), .SP(pll_clk_enable_523), 
            .CD(n16173), .CK(pll_clk), .Q(mic_acc_busy)) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_busy_1348.GSR = "DISABLED";
    FD1P3IX mic_gate_fill_i0 (.D(mic_acc_last_N_2675[0]), .SP(pll_clk_enable_524), 
            .CD(n18028), .CK(pll_clk), .Q(mic_gate_fill[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_gate_fill_i0.GSR = "DISABLED";
    FD1P3IX mic_cfg_gap_i0 (.D(mic_cfg_gap_w[0]), .SP(pll_clk_enable_589), 
            .CD(n17960), .CK(pll_clk), .Q(mic_cfg_gap[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_gap_i0.GSR = "DISABLED";
    FD1P3JX mic_run_state_i0 (.D(mic_run_state_1__N_2410[0]), .SP(pll_clk_enable_526), 
            .PD(mic_done_N_2650), .CK(pll_clk), .Q(mic_run_state[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_run_state_i0.GSR = "DISABLED";
    LUT4 i9762_4_lut (.A(ev_rd_data[31]), .B(ev_in_clear), .C(ev_ch_hi_3), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[31])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9762_4_lut.init = 16'h1222;
    FD1P3AX mic_sample_count_3128__i2 (.D(n23_adj_3241), .SP(pll_clk_enable_528), 
            .CK(pll_clk), .Q(mic_sample_count[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(869[37:60])
    defparam mic_sample_count_3128__i2.GSR = "DISABLED";
    FD1P3AX mic_sample_count_3128__i3 (.D(n22), .SP(pll_clk_enable_528), 
            .CK(pll_clk), .Q(mic_sample_count[3]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(869[37:60])
    defparam mic_sample_count_3128__i3.GSR = "DISABLED";
    FD1S3IX ev_state_FSM_i2 (.D(n15318), .CK(pll_clk), .CD(n10838), .Q(ev_in_clear));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam ev_state_FSM_i2.GSR = "DISABLED";
    FD1S3IX ev_state_FSM_i3 (.D(n17132), .CK(pll_clk), .CD(n10838), .Q(n10097));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam ev_state_FSM_i3.GSR = "DISABLED";
    FD1S3IX ev_state_FSM_i4 (.D(n10131), .CK(pll_clk), .CD(n10838), .Q(staging_rd_page_N_2728));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam ev_state_FSM_i4.GSR = "DISABLED";
    FD1S3IX ev_state_FSM_i5 (.D(n25337), .CK(pll_clk), .CD(n10838), .Q(staging_rd_page_N_2729));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam ev_state_FSM_i5.GSR = "DISABLED";
    FD1S3IX ev_state_FSM_i6 (.D(ev_rd_grant), .CK(pll_clk), .CD(n10838), 
            .Q(ev_fall_N_2693));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(724[9] 777[16])
    defparam ev_state_FSM_i6.GSR = "DISABLED";
    PFUMX i16436 (.BLUT(n28335), .ALUT(n28334), .C0(status_bit_index[2]), 
          .Z(n28336));
    CCU2D fpga_time_3122_add_4_13 (.A0(fpga_time[11]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[12]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24350), .COUT(n24351), .S0(n154), .S1(n153));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_13.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_13.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_13.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_13.INJECT1_1 = "NO";
    CCU2D fpga_time_3122_add_4_11 (.A0(fpga_time[9]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[10]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24349), .COUT(n24350), .S0(n156), .S1(n155));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_11.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_11.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_11.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_11.INJECT1_1 = "NO";
    CCU2D fpga_time_3122_add_4_9 (.A0(fpga_time[7]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[8]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24348), .COUT(n24349), .S0(n158), .S1(n157));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_9.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_9.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_9.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_9.INJECT1_1 = "NO";
    CCU2D fpga_time_3122_add_4_7 (.A0(fpga_time[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[6]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24347), .COUT(n24348), .S0(n160), .S1(n159));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_7.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_7.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_7.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_7.INJECT1_1 = "NO";
    LUT4 i6955_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[7]), 
         .D(n17899), .Z(n17900)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6955_3_lut_4_lut.init = 16'hf780;
    LUT4 i3495_3_lut (.A(pcm_rd_ptr_spi[2]), .B(pcm_payload_bit[6]), .C(n4_adj_3354), 
         .Z(n6_adj_3352)) /* synthesis lut_function=(A (B+(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(430[18:55])
    defparam i3495_3_lut.init = 16'he8e8;
    LUT4 i1_3_lut_adj_284 (.A(n15097), .B(spi1_sck_c_enable_46), .C(n31), 
         .Z(spi1_sck_c_enable_34)) /* synthesis lut_function=(A (B)+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i1_3_lut_adj_284.init = 16'h8c8c;
    LUT4 i6953_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[6]), 
         .D(n17897), .Z(n17898)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6953_3_lut_4_lut.init = 16'hf780;
    LUT4 i1_2_lut_3_lut_adj_285 (.A(fpga_cs_n_c), .B(spi_bit_count_2__N_1425), 
         .C(frame_end), .Z(spi1_sck_c_enable_46)) /* synthesis lut_function=(!(A+!(B (C)))) */ ;
    defparam i1_2_lut_3_lut_adj_285.init = 16'h4040;
    LUT4 i6951_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[5]), 
         .D(n17895), .Z(n17896)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6951_3_lut_4_lut.init = 16'hf780;
    LUT4 pwr_bdd_2_lut_16139 (.A(n27798), .B(n20469), .Z(n27799)) /* synthesis lut_function=(A+!(B)) */ ;
    defparam pwr_bdd_2_lut_16139.init = 16'hbbbb;
    FD1P3AX status_bit_index_i0_i1 (.D(status_next_index[1]), .SP(spi1_sck_N_161_enable_9), 
            .CK(spi1_sck_N_161), .Q(status_bit_index[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(444[14:90])
    defparam status_bit_index_i0_i1.GSR = "ENABLED";
    FD1P3AX status_bit_index_i0_i2 (.D(status_next_index[2]), .SP(spi1_sck_N_161_enable_9), 
            .CK(spi1_sck_N_161), .Q(status_bit_index[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(444[14:90])
    defparam status_bit_index_i0_i2.GSR = "ENABLED";
    FD1P3AX status_bit_index_i0_i3 (.D(status_next_index[3]), .SP(spi1_sck_N_161_enable_9), 
            .CK(spi1_sck_N_161), .Q(status_bit_index[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(444[14:90])
    defparam status_bit_index_i0_i3.GSR = "ENABLED";
    FD1P3AX status_bit_index_i0_i4 (.D(status_next_index[4]), .SP(spi1_sck_N_161_enable_9), 
            .CK(spi1_sck_N_161), .Q(status_bit_index[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(444[14:90])
    defparam status_bit_index_i0_i4.GSR = "ENABLED";
    FD1P3AX status_bit_index_i0_i5 (.D(status_next_index[5]), .SP(spi1_sck_N_161_enable_9), 
            .CK(spi1_sck_N_161), .Q(status_bit_index[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(444[14:90])
    defparam status_bit_index_i0_i5.GSR = "ENABLED";
    FD1P3AX status_bit_index_i0_i6 (.D(status_next_index[6]), .SP(spi1_sck_N_161_enable_9), 
            .CK(spi1_sck_N_161), .Q(status_bit_index[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(444[14:90])
    defparam status_bit_index_i0_i6.GSR = "ENABLED";
    FD1P3AX status_bit_index_i0_i7 (.D(status_bit_index_8__N_1387[7]), .SP(spi1_sck_N_161_enable_9), 
            .CK(spi1_sck_N_161), .Q(status_bit_index[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(444[14:90])
    defparam status_bit_index_i0_i7.GSR = "ENABLED";
    FD1P3AX status_bit_index_i0_i8 (.D(status_bit_index_8__N_1387[8]), .SP(spi1_sck_N_161_enable_9), 
            .CK(spi1_sck_N_161), .Q(status_bit_index[8])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(444[14:90])
    defparam status_bit_index_i0_i8.GSR = "ENABLED";
    FD1P3AX mic_acc_gate__i2 (.D(mic_gate_index[1]), .SP(mic_acc_busy_N_2293), 
            .CK(pll_clk), .Q(mic_acc_gate[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_gate__i2.GSR = "DISABLED";
    FD1P3AX mic_acc_gate__i3 (.D(mic_gate_index[2]), .SP(mic_acc_busy_N_2293), 
            .CK(pll_clk), .Q(mic_acc_gate[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_gate__i3.GSR = "DISABLED";
    FD1P3AX mic_acc_gate__i4 (.D(mic_gate_index[3]), .SP(mic_acc_busy_N_2293), 
            .CK(pll_clk), .Q(mic_acc_gate[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_gate__i4.GSR = "DISABLED";
    FD1P3AX mic_acc_gate__i5 (.D(mic_gate_index[4]), .SP(mic_acc_busy_N_2293), 
            .CK(pll_clk), .Q(mic_acc_gate[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_gate__i5.GSR = "DISABLED";
    FD1P3AX mic_acc_gate__i6 (.D(mic_gate_index[5]), .SP(mic_acc_busy_N_2293), 
            .CK(pll_clk), .Q(mic_acc_gate[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_gate__i6.GSR = "DISABLED";
    LUT4 i6949_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[4]), 
         .D(n17893), .Z(n17894)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6949_3_lut_4_lut.init = 16'hf780;
    L6MUX21 i16392 (.D0(n27917), .D1(n28243), .SD(status_bit_index[2]), 
            .Z(n28244));
    FD1P3IX mic_cfg_count_i5 (.D(mic_cfg_hold_spi[5]), .SP(pll_clk_enable_589), 
            .CD(n17956), .CK(pll_clk), .Q(mic_cfg_count[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_count_i5.GSR = "DISABLED";
    LUT4 i9761_4_lut (.A(ev_rd_data[32]), .B(ev_in_clear), .C(ev_ch_hi_4), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[32])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9761_4_lut.init = 16'h1222;
    FD1P3IX mic_cfg_count_i4 (.D(mic_cfg_hold_spi[4]), .SP(pll_clk_enable_589), 
            .CD(n17956), .CK(pll_clk), .Q(mic_cfg_count[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_count_i4.GSR = "DISABLED";
    CCU2D fpga_time_3122_add_4_5 (.A0(fpga_time[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[4]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24346), .COUT(n24347), .S0(n162), .S1(n161));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_5.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_5.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_5.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_5.INJECT1_1 = "NO";
    FD1P3IX mic_cfg_count_i3 (.D(mic_cfg_hold_spi[3]), .SP(pll_clk_enable_589), 
            .CD(n17956), .CK(pll_clk), .Q(mic_cfg_count[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_count_i3.GSR = "DISABLED";
    LUT4 i4_3_lut_4_lut (.A(fpga_cs_n_c), .B(spi_bit_count_2__N_1425), .C(n8_adj_3248), 
         .D(spi_byte_count[8]), .Z(spi_payload_byte)) /* synthesis lut_function=(!(A+(((D)+!C)+!B))) */ ;
    defparam i4_3_lut_4_lut.init = 16'h0040;
    LUT4 i14987_3_lut_4_lut (.A(fpga_cs_n_c), .B(spi_bit_count_2__N_1425), 
         .C(frame_end), .D(n31), .Z(spi1_sck_c_enable_159)) /* synthesis lut_function=(!(A+!(B (C (D))))) */ ;
    defparam i14987_3_lut_4_lut.init = 16'h4000;
    LUT4 i10218_2_lut_3_lut (.A(n17016), .B(mic_cfg_hold_spi[46]), .C(mic_cfg_hold_spi[41]), 
         .Z(mic_cfg_width_w[1])) /* synthesis lut_function=(!(A (B+!(C))+!A !(B (C)))) */ ;
    defparam i10218_2_lut_3_lut.init = 16'h6060;
    FD1P3IX mic_acc_i_3___i2 (.D(n5740), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[3] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i2.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i3 (.D(n5739), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[3] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i3.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i4 (.D(n5738), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[3] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i4.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i5 (.D(n5737), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[3] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i5.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i6 (.D(n5736), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[3] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i6.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i7 (.D(n5735), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[3] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i7.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i8 (.D(n5734), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[3] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i8.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i9 (.D(n5733), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[2] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i9.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i10 (.D(n5732), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[2] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i10.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i11 (.D(n5731), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[2] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i11.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i12 (.D(n5730), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[2] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i12.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i13 (.D(n5729), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[2] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i13.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i14 (.D(n5728), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[2] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i14.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i15 (.D(n5727), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[2] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i15.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i16 (.D(n5726), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[2] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i16.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i17 (.D(n5725), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[1] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i17.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i18 (.D(n5724), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[1] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i18.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i19 (.D(n5723), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[1] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i19.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i20 (.D(n5722), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[1] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i20.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i21 (.D(n5721), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[1] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i21.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i22 (.D(n5720), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[1] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i22.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i23 (.D(n5719), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[1] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i23.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i24 (.D(n5718), .SP(pll_clk_enable_577), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[1] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i24.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i25 (.D(n5717), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[0] [0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i25.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i26 (.D(n5716), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[0] [1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i26.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i27 (.D(n5715), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[0] [2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i27.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i28 (.D(n5714), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[0] [3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i28.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i29 (.D(n5713), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[0] [4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i29.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i30 (.D(n5712), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[0] [5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i30.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i31 (.D(n5711), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[0] [6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i31.GSR = "DISABLED";
    FD1P3IX mic_acc_i_3___i32 (.D(n5710), .SP(pll_clk_enable_585), .CD(mic_run_state_1__N_2410[1]), 
            .CK(pll_clk), .Q(\mic_acc_i[0] [7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_acc_i_3___i32.GSR = "DISABLED";
    FD1S3AX feed_rd_3123__i1 (.D(n77_adj_3330), .CK(pll_clk), .Q(feed_rd[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i1.GSR = "DISABLED";
    FD1P3IX mic_cfg_count_i2 (.D(mic_cfg_hold_spi[2]), .SP(pll_clk_enable_589), 
            .CD(n17956), .CK(pll_clk), .Q(mic_cfg_count[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_count_i2.GSR = "DISABLED";
    LUT4 n1032_bdd_2_lut_16396 (.A(n28235), .B(n10868), .Z(n28236)) /* synthesis lut_function=(A (B)) */ ;
    defparam n1032_bdd_2_lut_16396.init = 16'h8888;
    CCU2D fpga_time_3122_add_4_3 (.A0(fpga_time[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(fpga_time[2]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24345), .COUT(n24346), .S0(n164), .S1(n163));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_3.INIT0 = 16'hfaaa;
    defparam fpga_time_3122_add_4_3.INIT1 = 16'hfaaa;
    defparam fpga_time_3122_add_4_3.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_3.INJECT1_1 = "NO";
    LUT4 i9760_4_lut (.A(ev_rd_data[33]), .B(ev_in_clear), .C(ev_ch_hi_4), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[33])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9760_4_lut.init = 16'h1222;
    LUT4 i10083_2_lut_3_lut (.A(n17016), .B(mic_cfg_hold_spi[46]), .C(mic_cfg_hold_spi[42]), 
         .Z(mic_cfg_width_w[2])) /* synthesis lut_function=(!(A (B+!(C))+!A !(B (C)))) */ ;
    defparam i10083_2_lut_3_lut.init = 16'h6060;
    CCU2D fpga_time_3122_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(n20980), .B1(n24518), .C1(fpga_time[0]), 
          .D1(GND_net), .COUT(n24345), .S1(n165));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(640[35:52])
    defparam fpga_time_3122_add_4_1.INIT0 = 16'hF000;
    defparam fpga_time_3122_add_4_1.INIT1 = 16'h7878;
    defparam fpga_time_3122_add_4_1.INJECT1_0 = "NO";
    defparam fpga_time_3122_add_4_1.INJECT1_1 = "NO";
    LUT4 i9759_4_lut (.A(ev_rd_data[34]), .B(ev_in_clear), .C(ev_ch_hi_4), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[34])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9759_4_lut.init = 16'h1222;
    LUT4 i4163_3_lut (.A(invalid_frame_spi_N_2556), .B(n21198), .C(n20429), 
         .Z(n15097)) /* synthesis lut_function=(A ((C)+!B)+!A !(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(547[30] 572[24])
    defparam i4163_3_lut.init = 16'hb3b3;
    PFUMX i15894 (.BLUT(n27405), .ALUT(n27404), .C0(spi_command[2]), .Z(n27406));
    CCU2D add_2593_9 (.A0(\mic_acc_i[3] [6]), .B0(n46_adj_3223), .C0(n4599), 
          .D0(GND_net), .A1(\mic_acc_i[3] [7]), .B1(n46_adj_3223), .C1(n4599), 
          .D1(GND_net), .CIN(n24343), .S0(n5735), .S1(n5734));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2593_9.INIT0 = 16'hd212;
    defparam add_2593_9.INIT1 = 16'hd212;
    defparam add_2593_9.INJECT1_0 = "NO";
    defparam add_2593_9.INJECT1_1 = "NO";
    MUX21 i1547298_i1 (.D0(n27086), .D1(n27236), .SD(mic_acc_word[1]), 
          .Z(mic_acc_win[5]));
    PFUMX mux_1617_i1 (.BLUT(pcm_audio_miso_N_2783[0]), .ALUT(n25712), .C0(n21171), 
          .Z(pcm_audio_miso));
    LUT4 stop_toggle_sync_I_0_2_lut (.A(stop_toggle_sync), .B(stop_toggle_seen), 
         .Z(stop_event)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(383[23:61])
    defparam stop_toggle_sync_I_0_2_lut.init = 16'h6666;
    INV i16600 (.A(spi_mic_sck_c), .Z(sck_N_3068));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(85[24:35])
    LUT4 i9758_4_lut (.A(ev_rd_data[35]), .B(ev_in_clear), .C(ev_ch_hi_4), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[35])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9758_4_lut.init = 16'h1222;
    CCU2D add_2593_7 (.A0(\mic_acc_i[3] [4]), .B0(n46_adj_3223), .C0(n4599), 
          .D0(GND_net), .A1(\mic_acc_i[3] [5]), .B1(n46_adj_3223), .C1(n4599), 
          .D1(GND_net), .CIN(n24342), .COUT(n24343), .S0(n5737), .S1(n5736));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2593_7.INIT0 = 16'hd212;
    defparam add_2593_7.INIT1 = 16'hd212;
    defparam add_2593_7.INJECT1_0 = "NO";
    defparam add_2593_7.INJECT1_1 = "NO";
    LUT4 i15_4_lut (.A(n25), .B(n27_adj_3317), .C(n26), .D(n28), .Z(mic_acc_busy_N_2302)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(954[21:43])
    defparam i15_4_lut.init = 16'hfffe;
    FD1S3AX feed_rd_3123__i2 (.D(n76), .CK(pll_clk), .Q(feed_rd[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i2.GSR = "DISABLED";
    FD1S3AX feed_rd_3123__i3 (.D(n75), .CK(pll_clk), .Q(feed_rd[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i3.GSR = "DISABLED";
    FD1S3AX feed_rd_3123__i4 (.D(n74), .CK(pll_clk), .Q(feed_rd[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i4.GSR = "DISABLED";
    FD1S3AX feed_rd_3123__i5 (.D(n73), .CK(pll_clk), .Q(feed_rd[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i5.GSR = "DISABLED";
    FD1S3AX feed_rd_3123__i6 (.D(n72), .CK(pll_clk), .Q(feed_rd[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i6.GSR = "DISABLED";
    FD1S3AX feed_rd_3123__i7 (.D(n71), .CK(pll_clk), .Q(feed_rd[7])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i7.GSR = "DISABLED";
    FD1S3AX feed_rd_3123__i8 (.D(n70), .CK(pll_clk), .Q(feed_rd[8])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i8.GSR = "DISABLED";
    FD1S3AX feed_rd_3123__i9 (.D(n69), .CK(pll_clk), .Q(feed_rd[9])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam feed_rd_3123__i9.GSR = "DISABLED";
    FD1P3AX spi_command_i0_i1 (.D(spi_rx_shift[0]), .SP(spi1_sck_c_enable_171), 
            .CK(spi1_sck_c), .Q(spi_command[1])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_command_i0_i1.GSR = "ENABLED";
    LUT4 i1_3_lut_adj_286 (.A(n23), .B(n25319), .C(n21005), .Z(n25450)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i1_3_lut_adj_286.init = 16'hfefe;
    CCU2D add_2566_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n4628), .B1(n71_adj_3239), .C1(GND_net), .D1(GND_net), 
          .COUT(n24210));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(848[17:43])
    defparam add_2566_1.INIT0 = 16'hF000;
    defparam add_2566_1.INIT1 = 16'hdddd;
    defparam add_2566_1.INJECT1_0 = "NO";
    defparam add_2566_1.INJECT1_1 = "NO";
    CCU2D global_phase_s2_3120_add_4_8 (.A0(global_phase_s2[6]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(global_phase_s2[7]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24269), .S0(n39), .S1(n38_adj_3233));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120_add_4_8.INIT0 = 16'hfaaa;
    defparam global_phase_s2_3120_add_4_8.INIT1 = 16'hfaaa;
    defparam global_phase_s2_3120_add_4_8.INJECT1_0 = "NO";
    defparam global_phase_s2_3120_add_4_8.INJECT1_1 = "NO";
    CCU2D global_phase_s2_3120_add_4_6 (.A0(global_phase_s2[4]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(global_phase_s2[5]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24268), .COUT(n24269), .S0(n41), 
          .S1(n40));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120_add_4_6.INIT0 = 16'hfaaa;
    defparam global_phase_s2_3120_add_4_6.INIT1 = 16'hfaaa;
    defparam global_phase_s2_3120_add_4_6.INJECT1_0 = "NO";
    defparam global_phase_s2_3120_add_4_6.INJECT1_1 = "NO";
    CCU2D global_phase_s2_3120_add_4_4 (.A0(global_phase_s2[2]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(global_phase_s2[3]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24267), .COUT(n24268), .S0(n43), 
          .S1(n42));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120_add_4_4.INIT0 = 16'hfaaa;
    defparam global_phase_s2_3120_add_4_4.INIT1 = 16'hfaaa;
    defparam global_phase_s2_3120_add_4_4.INJECT1_0 = "NO";
    defparam global_phase_s2_3120_add_4_4.INJECT1_1 = "NO";
    CCU2D add_1591_17 (.A0(phase_frac[15]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(phase_frac[16]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24222), .COUT(n24223), .S0(phase_frac_sum[15]), 
          .S1(phase_frac_sum[16]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(185[34:66])
    defparam add_1591_17.INIT0 = 16'h5555;
    defparam add_1591_17.INIT1 = 16'h5aaa;
    defparam add_1591_17.INJECT1_0 = "NO";
    defparam add_1591_17.INJECT1_1 = "NO";
    CCU2D global_phase_s2_3120_add_4_2 (.A0(phase_step_s1), .B0(global_phase_s2[0]), 
          .C0(GND_net), .D0(GND_net), .A1(global_phase_s2[1]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .COUT(n24267), .S1(n44));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(607[32:54])
    defparam global_phase_s2_3120_add_4_2.INIT0 = 16'h7000;
    defparam global_phase_s2_3120_add_4_2.INIT1 = 16'hfaaa;
    defparam global_phase_s2_3120_add_4_2.INJECT1_0 = "NO";
    defparam global_phase_s2_3120_add_4_2.INJECT1_1 = "NO";
    LUT4 i9504_4_lut (.A(compact_end), .B(spi_mod_feed_N_2490), .C(n25720), 
         .D(n21121), .Z(frame_end)) /* synthesis lut_function=(A (B (C+!(D)))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(462[29] 463[90])
    defparam i9504_4_lut.init = 16'hc088;
    PFUMX i14553 (.BLUT(n25678), .ALUT(n25679), .C0(mic_done_N_2657[5]), 
          .Z(n18737));
    LUT4 i10082_2_lut_3_lut (.A(n17016), .B(mic_cfg_hold_spi[46]), .C(mic_cfg_hold_spi[43]), 
         .Z(mic_cfg_width_w[3])) /* synthesis lut_function=(!(A (B+!(C))+!A !(B (C)))) */ ;
    defparam i10082_2_lut_3_lut.init = 16'h6060;
    LUT4 i10081_2_lut_3_lut (.A(n17016), .B(mic_cfg_hold_spi[46]), .C(mic_cfg_hold_spi[44]), 
         .Z(mic_cfg_width_w[4])) /* synthesis lut_function=(!(A (B+!(C))+!A !(B (C)))) */ ;
    defparam i10081_2_lut_3_lut.init = 16'h6060;
    CCU2D add_2593_5 (.A0(\mic_acc_i[3] [2]), .B0(n46_adj_3223), .C0(n4599), 
          .D0(GND_net), .A1(\mic_acc_i[3] [3]), .B1(n46_adj_3223), .C1(n4599), 
          .D1(GND_net), .CIN(n24341), .COUT(n24342), .S0(n5739), .S1(n5738));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2593_5.INIT0 = 16'hd212;
    defparam add_2593_5.INIT1 = 16'hd212;
    defparam add_2593_5.INJECT1_0 = "NO";
    defparam add_2593_5.INJECT1_1 = "NO";
    CCU2D add_2593_3 (.A0(\mic_acc_i[3] [0]), .B0(n46_adj_3223), .C0(n4599), 
          .D0(GND_net), .A1(\mic_acc_i[3] [1]), .B1(n46_adj_3223), .C1(n4599), 
          .D1(GND_net), .CIN(n24340), .COUT(n24341), .S0(n5741), .S1(n5740));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2593_3.INIT0 = 16'hd121;
    defparam add_2593_3.INIT1 = 16'hd212;
    defparam add_2593_3.INJECT1_0 = "NO";
    defparam add_2593_3.INJECT1_1 = "NO";
    LUT4 spi_command_7__I_0_1465_i10_2_lut (.A(spi_command[2]), .B(spi_command[3]), 
         .Z(n10_adj_3333)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(570[34:54])
    defparam spi_command_7__I_0_1465_i10_2_lut.init = 16'heeee;
    LUT4 i9757_4_lut (.A(ev_rd_data[36]), .B(ev_in_clear), .C(ev_ch_hi_4), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[36])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9757_4_lut.init = 16'h1222;
    LUT4 i10080_2_lut_3_lut (.A(n17016), .B(mic_cfg_hold_spi[46]), .C(mic_cfg_hold_spi[45]), 
         .Z(mic_cfg_width_w[5])) /* synthesis lut_function=(!(A (B+!(C))+!A !(B (C)))) */ ;
    defparam i10080_2_lut_3_lut.init = 16'h6060;
    CCU2D add_2593_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n4599), .B1(n46_adj_3223), .C1(GND_net), .D1(GND_net), 
          .COUT(n24340));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2593_1.INIT0 = 16'hF000;
    defparam add_2593_1.INIT1 = 16'hdddd;
    defparam add_2593_1.INJECT1_0 = "NO";
    defparam add_2593_1.INJECT1_1 = "NO";
    LUT4 i9_4_lut_adj_287 (.A(mic_gate_wait[0]), .B(mic_gate_wait[1]), .C(mic_gate_wait[6]), 
         .D(mic_gate_wait[4]), .Z(n25)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(954[21:43])
    defparam i9_4_lut_adj_287.init = 16'hfffe;
    LUT4 i1_2_lut_adj_288 (.A(ws2812_frames_left[1]), .B(ws2812_frames_left[0]), 
         .Z(n16482)) /* synthesis lut_function=(A (B)+!A !(B)) */ ;
    defparam i1_2_lut_adj_288.init = 16'h9999;
    LUT4 i1_4_lut_adj_289 (.A(n17_adj_3356), .B(mod_fast), .C(n18_adj_3355), 
         .D(swap_pending), .Z(n25352)) /* synthesis lut_function=(A (B+!(D))+!A (B (C)+!B !((D)+!C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(373[28] 374[49])
    defparam i1_4_lut_adj_289.init = 16'hc8fa;
    LUT4 i12742_3_lut (.A(pcm_rd_ptr_spi[4]), .B(pcm_wr_sync2_spi[4]), .C(audio_reset_end), 
         .Z(n23606)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(597[31:74])
    defparam i12742_3_lut.init = 16'hcaca;
    PFUMX i16179 (.BLUT(n27906), .ALUT(n27907), .C0(pcm_spi_sample_15__N_1381[4]), 
          .Z(n27908));
    CCU2D add_1067_7 (.A0(mic_gate_index[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_index[6]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24335), .S0(mic_done_N_2657[5]), .S1(mic_done_N_2657[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam add_1067_7.INIT0 = 16'h5aaa;
    defparam add_1067_7.INIT1 = 16'h5aaa;
    defparam add_1067_7.INJECT1_0 = "NO";
    defparam add_1067_7.INJECT1_1 = "NO";
    LUT4 i9732_4_lut (.A(ev_rd_data[61]), .B(ev_in_clear), .C(ev_ch_hi_7), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[61])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9732_4_lut.init = 16'h1222;
    CCU2D add_1067_5 (.A0(mic_gate_index[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_index[4]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24334), .COUT(n24335), .S0(mic_done_N_2657[3]), 
          .S1(mic_done_N_2657[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam add_1067_5.INIT0 = 16'h5aaa;
    defparam add_1067_5.INIT1 = 16'h5aaa;
    defparam add_1067_5.INJECT1_0 = "NO";
    defparam add_1067_5.INJECT1_1 = "NO";
    CCU2D add_1067_3 (.A0(mic_gate_index[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_index[2]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24333), .COUT(n24334), .S0(mic_done_N_2657[1]), 
          .S1(mic_done_N_2657[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam add_1067_3.INIT0 = 16'h5aaa;
    defparam add_1067_3.INIT1 = 16'h5aaa;
    defparam add_1067_3.INJECT1_0 = "NO";
    defparam add_1067_3.INJECT1_1 = "NO";
    CCU2D add_1067_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(mic_gate_index[0]), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .COUT(n24333), .S1(mic_done_N_2657[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1012[17:33])
    defparam add_1067_1.INIT0 = 16'hF000;
    defparam add_1067_1.INIT1 = 16'h5555;
    defparam add_1067_1.INJECT1_0 = "NO";
    defparam add_1067_1.INJECT1_1 = "NO";
    LUT4 n27137_bdd_4_lut (.A(n27137), .B(\mic_win_q[0] [2]), .C(\mic_win_i[0] [2]), 
         .D(mic_acc_word[0]), .Z(n27140)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27137_bdd_4_lut.init = 16'haad8;
    LUT4 i6947_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[3]), 
         .D(n17891), .Z(n17892)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6947_3_lut_4_lut.init = 16'hf780;
    CCU2D add_1058_7 (.A0(mic_gate_fill[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_fill[6]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24331), .S0(mic_acc_last_N_2675[5]), .S1(mic_acc_last_N_2675[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1000[42:62])
    defparam add_1058_7.INIT0 = 16'h5aaa;
    defparam add_1058_7.INIT1 = 16'h5aaa;
    defparam add_1058_7.INJECT1_0 = "NO";
    defparam add_1058_7.INJECT1_1 = "NO";
    LUT4 i16002_then_4_lut (.A(n10989), .B(mic_acc_state[0]), .C(mic_acc_state[2]), 
         .D(mic_acc_state[1]), .Z(n27925)) /* synthesis lut_function=(!(A+!((C+(D))+!B))) */ ;
    defparam i16002_then_4_lut.init = 16'h5551;
    LUT4 i6945_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[2]), 
         .D(n17889), .Z(n17890)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6945_3_lut_4_lut.init = 16'hf780;
    LUT4 i7_4_lut_adj_290 (.A(spi_extension_length[9]), .B(n14), .C(n10), 
         .D(spi_extension_length[11]), .Z(n25319)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i7_4_lut_adj_290.init = 16'hfffe;
    LUT4 mic_acc_word_2__bdd_4_lut_15743 (.A(mic_acc_word[2]), .B(\mic_win_i[1] [2]), 
         .C(\mic_win_q[1] [2]), .D(mic_acc_word[0]), .Z(n27137)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15743.init = 16'he4aa;
    LUT4 i9756_4_lut (.A(ev_rd_data[37]), .B(ev_in_clear), .C(ev_ch_hi_4), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[37])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9756_4_lut.init = 16'h1222;
    LUT4 i11_4_lut (.A(mic_gate_wait[10]), .B(mic_gate_wait[2]), .C(mic_gate_wait[12]), 
         .D(mic_gate_wait[7]), .Z(n27_adj_3317)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(954[21:43])
    defparam i11_4_lut.init = 16'hfffe;
    PFUMX i16177 (.BLUT(n27903), .ALUT(n27904), .C0(pcm_spi_sample_15__N_1381[4]), 
          .Z(n27905));
    CCU2D add_1058_5 (.A0(mic_gate_fill[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_fill[4]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24330), .COUT(n24331), .S0(mic_acc_last_N_2675[3]), 
          .S1(mic_acc_last_N_2675[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1000[42:62])
    defparam add_1058_5.INIT0 = 16'h5aaa;
    defparam add_1058_5.INIT1 = 16'h5aaa;
    defparam add_1058_5.INJECT1_0 = "NO";
    defparam add_1058_5.INJECT1_1 = "NO";
    CCU2D add_1058_3 (.A0(mic_gate_fill[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_fill[2]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24329), .COUT(n24330), .S0(mic_acc_last_N_2675[1]), 
          .S1(mic_acc_last_N_2675[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1000[42:62])
    defparam add_1058_3.INIT0 = 16'h5aaa;
    defparam add_1058_3.INIT1 = 16'h5aaa;
    defparam add_1058_3.INJECT1_0 = "NO";
    defparam add_1058_3.INJECT1_1 = "NO";
    CCU2D add_1058_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(mic_gate_fill[0]), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .COUT(n24329), .S1(mic_acc_last_N_2675[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1000[42:62])
    defparam add_1058_1.INIT0 = 16'hF000;
    defparam add_1058_1.INIT1 = 16'h5555;
    defparam add_1058_1.INJECT1_0 = "NO";
    defparam add_1058_1.INJECT1_1 = "NO";
    CCU2D add_1056_16 (.A0(mic_ram_rd_data[14]), .B0(mic_acc_win[7]), .C0(GND_net), 
          .D0(GND_net), .A1(mic_ram_rd_data[15]), .B1(mic_acc_win[7]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24327), .S0(mic_ram_wr_data_15__N_2316[14]), 
          .S1(mic_ram_wr_data_15__N_2316[15]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(993[36:68])
    defparam add_1056_16.INIT0 = 16'h5666;
    defparam add_1056_16.INIT1 = 16'h5666;
    defparam add_1056_16.INJECT1_0 = "NO";
    defparam add_1056_16.INJECT1_1 = "NO";
    LUT4 i6943_3_lut_4_lut (.A(mic_acc_busy_N_2292), .B(n18737), .C(mic_cfg_gap[1]), 
         .D(n17887), .Z(n17888)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i6943_3_lut_4_lut.init = 16'hf780;
    LUT4 equal_3101_i31_3_lut (.A(n23), .B(n20403), .C(n17198), .Z(n31)) /* synthesis lut_function=(A+((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(535[25:53])
    defparam equal_3101_i31_3_lut.init = 16'hfbfb;
    PFUMX i4691 (.BLUT(n15626), .ALUT(n25796), .C0(ev_fall_N_2693), .Z(n15627));
    CCU2D add_1056_14 (.A0(mic_ram_rd_data[12]), .B0(mic_acc_win[7]), .C0(GND_net), 
          .D0(GND_net), .A1(mic_ram_rd_data[13]), .B1(mic_acc_win[7]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24326), .COUT(n24327), .S0(mic_ram_wr_data_15__N_2316[12]), 
          .S1(mic_ram_wr_data_15__N_2316[13]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(993[36:68])
    defparam add_1056_14.INIT0 = 16'h5666;
    defparam add_1056_14.INIT1 = 16'h5666;
    defparam add_1056_14.INJECT1_0 = "NO";
    defparam add_1056_14.INJECT1_1 = "NO";
    LUT4 i9755_4_lut (.A(ev_rd_data[38]), .B(ev_in_clear), .C(ev_ch_hi_4), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[38])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9755_4_lut.init = 16'h1222;
    CCU2D add_1056_12 (.A0(mic_ram_rd_data[10]), .B0(mic_acc_win[7]), .C0(GND_net), 
          .D0(GND_net), .A1(mic_ram_rd_data[11]), .B1(mic_acc_win[7]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24325), .COUT(n24326), .S0(mic_ram_wr_data_15__N_2316[10]), 
          .S1(mic_ram_wr_data_15__N_2316[11]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(993[36:68])
    defparam add_1056_12.INIT0 = 16'h5666;
    defparam add_1056_12.INIT1 = 16'h5666;
    defparam add_1056_12.INJECT1_0 = "NO";
    defparam add_1056_12.INJECT1_1 = "NO";
    LUT4 i820_2_lut (.A(mic_data_0_c), .B(mic_lo_i_r), .Z(n4541)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(853[17:43])
    defparam i820_2_lut.init = 16'h6666;
    LUT4 i1_4_lut_adj_291 (.A(mic_ram_we_N_2683), .B(n25441), .C(mic_acc_busy_N_2292), 
         .D(n4_adj_3312), .Z(pll_clk_enable_524)) /* synthesis lut_function=(A (B+(C+(D)))+!A (B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(956[26] 964[20])
    defparam i1_4_lut_adj_291.init = 16'hfefc;
    CCU2D add_1056_10 (.A0(mic_ram_rd_data[8]), .B0(mic_acc_win[7]), .C0(GND_net), 
          .D0(GND_net), .A1(mic_ram_rd_data[9]), .B1(mic_acc_win[7]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24324), .COUT(n24325), .S0(mic_ram_wr_data_15__N_2316[8]), 
          .S1(mic_ram_wr_data_15__N_2316[9]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(993[36:68])
    defparam add_1056_10.INIT0 = 16'h5666;
    defparam add_1056_10.INIT1 = 16'h5666;
    defparam add_1056_10.INJECT1_0 = "NO";
    defparam add_1056_10.INJECT1_1 = "NO";
    LUT4 i9754_4_lut (.A(ev_rd_data[39]), .B(ev_in_clear), .C(ev_ch_hi_4), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[39])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9754_4_lut.init = 16'h1222;
    LUT4 i16002_else_4_lut (.A(n10989), .B(mic_acc_state[0]), .C(mic_acc_state[2]), 
         .Z(n27924)) /* synthesis lut_function=(!(A+!((C)+!B))) */ ;
    defparam i16002_else_4_lut.init = 16'h5151;
    LUT4 i1_2_lut_adj_292 (.A(mod_settle[0]), .B(n17225), .Z(frame_req_N_2710)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(694[22:40])
    defparam i1_2_lut_adj_292.init = 16'heeee;
    LUT4 i6_4_lut_adj_293 (.A(spi_extension_length[13]), .B(spi_extension_length[12]), 
         .C(spi_extension_length[14]), .D(spi_extension_length[15]), .Z(n14)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i6_4_lut_adj_293.init = 16'hfffe;
    CCU2D add_1056_8 (.A0(mic_ram_rd_data[6]), .B0(mic_acc_win[6]), .C0(GND_net), 
          .D0(GND_net), .A1(mic_ram_rd_data[7]), .B1(mic_acc_win[7]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24323), .COUT(n24324), .S0(mic_ram_wr_data_15__N_2316[6]), 
          .S1(mic_ram_wr_data_15__N_2316[7]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(993[36:68])
    defparam add_1056_8.INIT0 = 16'h5666;
    defparam add_1056_8.INIT1 = 16'h5666;
    defparam add_1056_8.INJECT1_0 = "NO";
    defparam add_1056_8.INJECT1_1 = "NO";
    LUT4 i2_2_lut_adj_294 (.A(spi_extension_length[10]), .B(spi_extension_length[8]), 
         .Z(n10)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i2_2_lut_adj_294.init = 16'heeee;
    LUT4 i9753_4_lut (.A(ev_rd_data[40]), .B(ev_in_clear), .C(ev_ch_hi_5), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[40])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9753_4_lut.init = 16'h1222;
    CCU2D add_1056_6 (.A0(mic_ram_rd_data[4]), .B0(mic_acc_win[4]), .C0(GND_net), 
          .D0(GND_net), .A1(mic_ram_rd_data[5]), .B1(mic_acc_win[5]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24322), .COUT(n24323), .S0(mic_ram_wr_data_15__N_2316[4]), 
          .S1(mic_ram_wr_data_15__N_2316[5]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(993[36:68])
    defparam add_1056_6.INIT0 = 16'h5666;
    defparam add_1056_6.INIT1 = 16'h5666;
    defparam add_1056_6.INJECT1_0 = "NO";
    defparam add_1056_6.INJECT1_1 = "NO";
    PFUMX i4689 (.BLUT(n15624), .ALUT(n25794), .C0(ev_fall_N_2693), .Z(n15625));
    LUT4 i9752_4_lut (.A(ev_rd_data[41]), .B(ev_in_clear), .C(ev_ch_hi_5), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[41])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9752_4_lut.init = 16'h1222;
    CCU2D add_1056_4 (.A0(mic_ram_rd_data[2]), .B0(mic_acc_win[2]), .C0(GND_net), 
          .D0(GND_net), .A1(mic_ram_rd_data[3]), .B1(mic_acc_win[3]), 
          .C1(GND_net), .D1(GND_net), .CIN(n24321), .COUT(n24322), .S0(mic_ram_wr_data_15__N_2316[2]), 
          .S1(mic_ram_wr_data_15__N_2316[3]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(993[36:68])
    defparam add_1056_4.INIT0 = 16'h5666;
    defparam add_1056_4.INIT1 = 16'h5666;
    defparam add_1056_4.INJECT1_0 = "NO";
    defparam add_1056_4.INJECT1_1 = "NO";
    CCU2D add_1056_2 (.A0(mic_ram_rd_data[0]), .B0(mic_acc_win[0]), .C0(GND_net), 
          .D0(GND_net), .A1(mic_ram_rd_data[1]), .B1(mic_acc_win[1]), 
          .C1(GND_net), .D1(GND_net), .COUT(n24321), .S1(mic_ram_wr_data_15__N_2316[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(993[36:68])
    defparam add_1056_2.INIT0 = 16'h7000;
    defparam add_1056_2.INIT1 = 16'h5666;
    defparam add_1056_2.INJECT1_0 = "NO";
    defparam add_1056_2.INJECT1_1 = "NO";
    LUT4 i2_3_lut_4_lut_adj_295 (.A(mic_acc_busy_N_2292), .B(n18737), .C(n17882), 
         .D(n10975), .Z(pll_clk_enable_503)) /* synthesis lut_function=(A (B+(C+!(D)))+!A (C+!(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i2_3_lut_4_lut_adj_295.init = 16'hf8ff;
    PFUMX spi1_miso_I_28_i63 (.BLUT(n62), .ALUT(n25758), .C0(status_bit_index[5]), 
          .Z(spi1_miso_N_2462));
    PFUMX i4687 (.BLUT(n15622), .ALUT(n25792), .C0(ev_fall_N_2693), .Z(n15623));
    LUT4 i2_3_lut_adj_296 (.A(mic_ultrasonic), .B(n22299), .C(n86), .Z(n18950)) /* synthesis lut_function=(A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i2_3_lut_adj_296.init = 16'h8080;
    MUX21 i1545087_i1 (.D0(n27164), .D1(n26996), .SD(status_next_bit_N_2770[2]), 
          .Z(n26689));
    PFUMX i4685 (.BLUT(n15620), .ALUT(n25790), .C0(ev_fall_N_2693), .Z(n15621));
    LUT4 i2_3_lut_adj_297 (.A(mod_settle[3]), .B(mod_settle[1]), .C(mod_settle[2]), 
         .Z(n17225)) /* synthesis lut_function=(A+(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(694[22:40])
    defparam i2_3_lut_adj_297.init = 16'hfefe;
    MUX21 i15528126_i1 (.D0(n28145), .D1(n28245), .SD(pcm_payload_bit[3]), 
          .Z(n26573));
    LUT4 mod_toggle_sync_I_0_2_lut (.A(mod_toggle_sync), .B(mod_toggle_seen), 
         .Z(feed_rd_9__N_1712)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(691[13:47])
    defparam mod_toggle_sync_I_0_2_lut.init = 16'h6666;
    MUX21 i1540464_i1 (.D0(n27284), .D1(n27050), .SD(mic_acc_word[1]), 
          .Z(mic_acc_win[4]));
    MUX21 i1542876_i1 (.D0(n27056), .D1(n27278), .SD(mic_acc_word[1]), 
          .Z(mic_acc_win[1]));
    LUT4 i10_4_lut_adj_298 (.A(mic_gate_wait[8]), .B(mic_gate_wait[3]), 
         .C(mic_gate_wait[13]), .D(mic_gate_wait[5]), .Z(n26)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(954[21:43])
    defparam i10_4_lut_adj_298.init = 16'hfffe;
    LUT4 i7_4_lut_adj_299 (.A(n13), .B(spi_version[3]), .C(n12), .D(spi_version[5]), 
         .Z(n23)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(550[34:54])
    defparam i7_4_lut_adj_299.init = 16'hfffe;
    LUT4 mux_679_i10_3_lut_4_lut (.A(pending_sequence[9]), .B(accepted_sequence_spi[9]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[9])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i10_3_lut_4_lut.init = 16'hacaa;
    LUT4 i13337_2_lut (.A(feed_wr[8]), .B(pll_clk_enable_18), .Z(n23619)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i13337_2_lut.init = 16'h8888;
    LUT4 i13340_2_lut (.A(feed_wr[9]), .B(pll_clk_enable_18), .Z(n23617)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(685[24:39])
    defparam i13340_2_lut.init = 16'h8888;
    LUT4 i9751_4_lut (.A(ev_rd_data[42]), .B(ev_in_clear), .C(ev_ch_hi_5), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[42])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9751_4_lut.init = 16'h1222;
    LUT4 i14869_2_lut (.A(spi_byte_count[0]), .B(n13657), .Z(spi1_sck_c_enable_56)) /* synthesis lut_function=(!(A+(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14869_2_lut.init = 16'h1111;
    LUT4 spi_byte_count_6__bdd_4_lut_16463 (.A(spi_byte_count[8]), .B(spi_byte_count[7]), 
         .C(n17206), .D(n25444), .Z(n28366)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam spi_byte_count_6__bdd_4_lut_16463.init = 16'hfffe;
    LUT4 i9750_4_lut (.A(ev_rd_data[43]), .B(ev_in_clear), .C(ev_ch_hi_5), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[43])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9750_4_lut.init = 16'h1222;
    LUT4 i14889_2_lut_3_lut (.A(ev_ch[1]), .B(ev_ch[2]), .C(ev_ch[0]), 
         .Z(ev_ch_lo_0)) /* synthesis lut_function=(!(A+(B+(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(304[45:73])
    defparam i14889_2_lut_3_lut.init = 16'h0101;
    LUT4 i9749_4_lut (.A(ev_rd_data[44]), .B(ev_in_clear), .C(ev_ch_hi_5), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[44])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9749_4_lut.init = 16'h1222;
    LUT4 spi_byte_count_6__bdd_4_lut_16464 (.A(spi_byte_count[6]), .B(spi_command[3]), 
         .C(spi_command[1]), .D(n28366), .Z(n28367)) /* synthesis lut_function=(A (B (C))+!A (B (C (D)))) */ ;
    defparam spi_byte_count_6__bdd_4_lut_16464.init = 16'hc080;
    LUT4 i14932_2_lut_3_lut (.A(ev_ch[1]), .B(ev_ch[2]), .C(ev_ch[0]), 
         .Z(ev_ch_lo_1)) /* synthesis lut_function=(!(A+(B+!(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(304[45:73])
    defparam i14932_2_lut_3_lut.init = 16'h1010;
    LUT4 i9748_4_lut (.A(ev_rd_data[45]), .B(ev_in_clear), .C(ev_ch_hi_5), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[45])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9748_4_lut.init = 16'h1222;
    LUT4 i14916_2_lut_3_lut (.A(ev_ch[1]), .B(ev_ch[2]), .C(ev_ch[0]), 
         .Z(ev_ch_lo_3)) /* synthesis lut_function=(!((B+!(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(304[45:73])
    defparam i14916_2_lut_3_lut.init = 16'h2020;
    LUT4 i9731_4_lut (.A(ev_rd_data[62]), .B(ev_in_clear), .C(ev_ch_hi_7), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[62])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9731_4_lut.init = 16'h1222;
    LUT4 i9747_4_lut (.A(ev_rd_data[46]), .B(ev_in_clear), .C(ev_ch_hi_5), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[46])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9747_4_lut.init = 16'h1222;
    LUT4 i14927_2_lut_3_lut (.A(ev_ch[1]), .B(ev_ch[2]), .C(ev_ch[0]), 
         .Z(ev_ch_lo_2)) /* synthesis lut_function=(!((B+(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(304[45:73])
    defparam i14927_2_lut_3_lut.init = 16'h0202;
    LUT4 i14863_2_lut (.A(spi_byte_count[0]), .B(n13663), .Z(spi1_sck_c_enable_71)) /* synthesis lut_function=(!(A+(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14863_2_lut.init = 16'h1111;
    LUT4 n10868_bdd_2_lut (.A(mic_run_state_1__N_2410[1]), .B(n28237), .Z(pll_clk_enable_101)) /* synthesis lut_function=(A+(B)) */ ;
    defparam n10868_bdd_2_lut.init = 16'heeee;
    LUT4 spi_byte_count_6__bdd_4_lut (.A(spi_command[2]), .B(spi_command[7]), 
         .C(spi_command[6]), .D(n28367), .Z(n28368)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;
    defparam spi_byte_count_6__bdd_4_lut.init = 16'h0100;
    LUT4 i10057_2_lut (.A(spi_byte_count[2]), .B(spi_byte_count[1]), .Z(n20978)) /* synthesis lut_function=(A (B)) */ ;
    defparam i10057_2_lut.init = 16'h8888;
    LUT4 i1_4_lut_3_lut_4_lut (.A(mic_phase[2]), .B(mic_phase[0]), .C(mic_phase[1]), 
         .D(mic_warm), .Z(n25163)) /* synthesis lut_function=(!(A (B (C+(D))+!B (D))+!A (((D)+!C)+!B))) */ ;
    defparam i1_4_lut_3_lut_4_lut.init = 16'h006a;
    LUT4 i14897_2_lut_3_lut (.A(ev_ch[1]), .B(ev_ch[2]), .C(ev_ch[0]), 
         .Z(ev_ch_lo_4)) /* synthesis lut_function=(!(A+((C)+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(304[45:73])
    defparam i14897_2_lut_3_lut.init = 16'h0404;
    LUT4 i14894_2_lut_3_lut (.A(ev_ch[1]), .B(ev_ch[2]), .C(ev_ch[0]), 
         .Z(ev_ch_lo_5)) /* synthesis lut_function=(!(A+!(B (C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(304[45:73])
    defparam i14894_2_lut_3_lut.init = 16'h4040;
    LUT4 i9746_4_lut (.A(ev_rd_data[47]), .B(ev_in_clear), .C(ev_ch_hi_5), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[47])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9746_4_lut.init = 16'h1222;
    LUT4 i9576_2_lut_3_lut (.A(ev_ch[1]), .B(ev_ch[2]), .C(ev_ch[0]), 
         .Z(ev_ch_lo_7)) /* synthesis lut_function=(A (B (C))) */ ;
    defparam i9576_2_lut_3_lut.init = 16'h8080;
    LUT4 i14951_2_lut_3_lut (.A(ev_ch[1]), .B(ev_ch[2]), .C(ev_ch[0]), 
         .Z(ev_ch_lo_6)) /* synthesis lut_function=(!(((C)+!B)+!A)) */ ;
    defparam i14951_2_lut_3_lut.init = 16'h0808;
    LUT4 i14857_3_lut (.A(mic_cfg_settle[2]), .B(mic_cfg_settle[1]), .C(mic_cfg_settle[0]), 
         .Z(mic_cfg_settle_3__N_2142[2])) /* synthesis lut_function=(A (B+(C))+!A !(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(275[17:31])
    defparam i14857_3_lut.init = 16'ha9a9;
    MUX21 i1542273_i1 (.D0(n27020), .D1(n27026), .SD(mic_acc_word[1]), 
          .Z(mic_acc_win[0]));
    PFUMX status_next_bit_I_0_i78 (.BLUT(n25764), .ALUT(n25765), .C0(status_next_bit_N_2770[3]), 
          .Z(n78));
    MUX21 i1541670_i1 (.D0(n27140), .D1(n27224), .SD(mic_acc_word[1]), 
          .Z(mic_acc_win[2]));
    MUX21 i1543479_i1 (.D0(n27176), .D1(n27014), .SD(mic_acc_word[1]), 
          .Z(mic_acc_win[7]));
    CCU2D add_2548_9 (.A0(\mic_acc_q[0] [6]), .B0(n71_adj_3239), .C0(n4570), 
          .D0(GND_net), .A1(\mic_acc_q[0] [7]), .B1(n71_adj_3239), .C1(n4570), 
          .D1(GND_net), .CIN(n24318), .S0(n5744), .S1(n5743));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2548_9.INIT0 = 16'hd212;
    defparam add_2548_9.INIT1 = 16'hd212;
    defparam add_2548_9.INJECT1_0 = "NO";
    defparam add_2548_9.INJECT1_1 = "NO";
    CCU2D add_2548_7 (.A0(\mic_acc_q[0] [4]), .B0(n71_adj_3239), .C0(n4570), 
          .D0(GND_net), .A1(\mic_acc_q[0] [5]), .B1(n71_adj_3239), .C1(n4570), 
          .D1(GND_net), .CIN(n24317), .COUT(n24318), .S0(n5746), .S1(n5745));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2548_7.INIT0 = 16'hd212;
    defparam add_2548_7.INIT1 = 16'hd212;
    defparam add_2548_7.INJECT1_0 = "NO";
    defparam add_2548_7.INJECT1_1 = "NO";
    CCU2D add_2548_5 (.A0(\mic_acc_q[0] [2]), .B0(n71_adj_3239), .C0(n4570), 
          .D0(GND_net), .A1(\mic_acc_q[0] [3]), .B1(n71_adj_3239), .C1(n4570), 
          .D1(GND_net), .CIN(n24316), .COUT(n24317), .S0(n5748), .S1(n5747));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2548_5.INIT0 = 16'hd212;
    defparam add_2548_5.INIT1 = 16'hd212;
    defparam add_2548_5.INJECT1_0 = "NO";
    defparam add_2548_5.INJECT1_1 = "NO";
    MUX21 i1546695_i1 (.D0(n27272), .D1(n26978), .SD(mic_acc_word[1]), 
          .Z(mic_acc_win[6]));
    CCU2D add_2548_3 (.A0(\mic_acc_q[0] [0]), .B0(n71_adj_3239), .C0(n4570), 
          .D0(GND_net), .A1(\mic_acc_q[0] [1]), .B1(n71_adj_3239), .C1(n4570), 
          .D1(GND_net), .CIN(n24315), .COUT(n24316), .S0(n5750), .S1(n5749));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2548_3.INIT0 = 16'hd121;
    defparam add_2548_3.INIT1 = 16'hd212;
    defparam add_2548_3.INJECT1_0 = "NO";
    defparam add_2548_3.INJECT1_1 = "NO";
    MUX21 i15504114_i1 (.D0(n27002), .D1(n27110), .SD(status_next_index[6]), 
          .Z(status_next_bit));
    CCU2D add_12775_7 (.A0(n16452), .B0(n20403), .C0(n17181), .D0(spi_rgb_start[7]), 
          .A1(n12_adj_3329), .B1(n12094), .C1(n12092), .D1(n12090), 
          .CIN(n24449), .S0(n23659), .S1(n23658));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(448[33] 450[80])
    defparam add_12775_7.INIT0 = 16'ha655;
    defparam add_12775_7.INIT1 = 16'hfe01;
    defparam add_12775_7.INJECT1_0 = "NO";
    defparam add_12775_7.INJECT1_1 = "NO";
    CCU2D add_2548_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n4570), .B1(n71_adj_3239), .C1(GND_net), .D1(GND_net), 
          .COUT(n24315));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(847[17:43])
    defparam add_2548_1.INIT0 = 16'hF000;
    defparam add_2548_1.INIT1 = 16'hdddd;
    defparam add_2548_1.INJECT1_0 = "NO";
    defparam add_2548_1.INJECT1_1 = "NO";
    MUX21 i1541067_i1 (.D0(n27068), .D1(n27260), .SD(mic_acc_word[1]), 
          .Z(mic_acc_win[3]));
    VLO i1 (.Z(GND_net));
    LUT4 i1_3_lut_4_lut_adj_300 (.A(mic_phase[0]), .B(n109), .C(n22308), 
         .D(pcm_acc_next[2]), .Z(n5440)) /* synthesis lut_function=(!(A+!(B (C+(D))))) */ ;
    defparam i1_3_lut_4_lut_adj_300.init = 16'h4440;
    LUT4 n27083_bdd_4_lut (.A(n27083), .B(\mic_win_q[0] [5]), .C(\mic_win_i[0] [5]), 
         .D(mic_acc_word[0]), .Z(n27086)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27083_bdd_4_lut.init = 16'haad8;
    CCU2D time_divider_3121_add_4_7 (.A0(time_divider[5]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24311), .S0(n30));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121_add_4_7.INIT0 = 16'hfaaa;
    defparam time_divider_3121_add_4_7.INIT1 = 16'h0000;
    defparam time_divider_3121_add_4_7.INJECT1_0 = "NO";
    defparam time_divider_3121_add_4_7.INJECT1_1 = "NO";
    PFUMX i16593 (.BLUT(n28576), .ALUT(n28577), .C0(mic_warm), .Z(n18060));
    LUT4 i828_2_lut (.A(mic_data_1_c), .B(mic_lo_i_r), .Z(n4599)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam i828_2_lut.init = 16'h6666;
    LUT4 staging_q_7__I_0_1380_i1_4_lut (.A(staging_q[0]), .B(build_level[0]), 
         .C(build_mod), .D(n15), .Z(event_level[0])) /* synthesis lut_function=(A (B ((D)+!C)+!B !(C))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(380[31] 382[40])
    defparam staging_q_7__I_0_1380_i1_4_lut.init = 16'hca0a;
    TSALL TSALL_INST (.TSALL(GND_net));
    CCU2D time_divider_3121_add_4_5 (.A0(time_divider[3]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(time_divider[4]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24310), .COUT(n24311), .S0(n32), 
          .S1(n31_adj_3240));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121_add_4_5.INIT0 = 16'hfaaa;
    defparam time_divider_3121_add_4_5.INIT1 = 16'hfaaa;
    defparam time_divider_3121_add_4_5.INJECT1_0 = "NO";
    defparam time_divider_3121_add_4_5.INJECT1_1 = "NO";
    CCU2D add_12775_5 (.A0(n13128), .B0(n12098), .C0(n8_adj_3340), .D0(n12096), 
          .A1(n16454), .B1(n20403), .C1(n17181), .D1(spi_rgb_start[7]), 
          .CIN(n24448), .COUT(n24449), .S0(n23661), .S1(n23660));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(448[33] 450[80])
    defparam add_12775_5.INIT0 = 16'ha956;
    defparam add_12775_5.INIT1 = 16'haa59;
    defparam add_12775_5.INJECT1_0 = "NO";
    defparam add_12775_5.INJECT1_1 = "NO";
    CCU2D add_12775_3 (.A0(n16460), .B0(n20403), .C0(n17181), .D0(spi_rgb_start[7]), 
          .A1(n17181), .B1(n20403), .C1(n12098), .D1(n8_adj_3340), .CIN(n24447), 
          .COUT(n24448), .S0(n23663), .S1(n23662));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(448[33] 450[80])
    defparam add_12775_3.INIT0 = 16'haa59;
    defparam add_12775_3.INIT1 = 16'hb44b;
    defparam add_12775_3.INJECT1_0 = "NO";
    defparam add_12775_3.INJECT1_1 = "NO";
    LUT4 i1_2_lut_adj_301 (.A(mic_cfg_settle[0]), .B(n17), .Z(mic_acc_busy_N_2299)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_adj_301.init = 16'heeee;
    CCU2D add_12775_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n17181), .B1(n20403), .C1(n12102), .D1(n4_adj_3334), .COUT(n24447), 
          .S1(n23664));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(448[33] 450[80])
    defparam add_12775_1.INIT0 = 16'hF000;
    defparam add_12775_1.INIT1 = 16'h4bb4;
    defparam add_12775_1.INJECT1_0 = "NO";
    defparam add_12775_1.INJECT1_1 = "NO";
    CCU2D spi_channel_index_3115_add_4_7 (.A0(spi_channel_index[5]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(spi_channel_index[6]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24445), .S0(n35_adj_3258), 
          .S1(n34_adj_3259));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115_add_4_7.INIT0 = 16'hfaaa;
    defparam spi_channel_index_3115_add_4_7.INIT1 = 16'hfaaa;
    defparam spi_channel_index_3115_add_4_7.INJECT1_0 = "NO";
    defparam spi_channel_index_3115_add_4_7.INJECT1_1 = "NO";
    PFUMX i16175 (.BLUT(ev_rd_grant), .ALUT(n27901), .C0(frame_req), .Z(pll_clk_enable_74));
    LUT4 i1_4_lut_adj_302 (.A(n13_adj_3310), .B(spi1_sck_c_enable_46), .C(n12_adj_3244), 
         .D(n25564), .Z(spi1_sck_c_enable_45)) /* synthesis lut_function=(A (B)+!A (B ((D)+!C))) */ ;
    defparam i1_4_lut_adj_302.init = 16'hcc8c;
    LUT4 n14312_bdd_3_lut_16469 (.A(n14312), .B(n14311), .C(status_bit_index[0]), 
         .Z(n28239)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam n14312_bdd_3_lut_16469.init = 16'hcaca;
    LUT4 i5_4_lut (.A(spi_command[5]), .B(n10_adj_3333), .C(spi_command[0]), 
         .D(n25484), .Z(n12_adj_3244)) /* synthesis lut_function=(!(A+(B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(570[34:54])
    defparam i5_4_lut.init = 16'h1000;
    LUT4 i7_4_lut_adj_303 (.A(feed_fill[0]), .B(feed_fill[8]), .C(feed_fill[9]), 
         .D(feed_fill[2]), .Z(n17_adj_3356)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(374[29:49])
    defparam i7_4_lut_adj_303.init = 16'hfffe;
    CCU2D spi_channel_index_3115_add_4_5 (.A0(spi_channel_index[3]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(spi_channel_index[4]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24444), .COUT(n24445), .S0(n37), 
          .S1(n36_adj_3257));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115_add_4_5.INIT0 = 16'hfaaa;
    defparam spi_channel_index_3115_add_4_5.INIT1 = 16'hfaaa;
    defparam spi_channel_index_3115_add_4_5.INJECT1_0 = "NO";
    defparam spi_channel_index_3115_add_4_5.INJECT1_1 = "NO";
    CCU2D time_divider_3121_add_4_3 (.A0(time_divider[1]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(time_divider[2]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24309), .COUT(n24310), .S0(n34), 
          .S1(n33));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121_add_4_3.INIT0 = 16'hfaaa;
    defparam time_divider_3121_add_4_3.INIT1 = 16'hfaaa;
    defparam time_divider_3121_add_4_3.INJECT1_0 = "NO";
    defparam time_divider_3121_add_4_3.INJECT1_1 = "NO";
    CCU2D spi_channel_index_3115_add_4_3 (.A0(spi_channel_index[1]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(spi_channel_index[2]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24443), .COUT(n24444), .S0(n39_adj_3255), 
          .S1(n38_adj_3256));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115_add_4_3.INIT0 = 16'hfaaa;
    defparam spi_channel_index_3115_add_4_3.INIT1 = 16'hfaaa;
    defparam spi_channel_index_3115_add_4_3.INJECT1_0 = "NO";
    defparam spi_channel_index_3115_add_4_3.INJECT1_1 = "NO";
    LUT4 i14439_2_lut (.A(spi_command[1]), .B(spi_command[4]), .Z(n25564)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i14439_2_lut.init = 16'heeee;
    CCU2D time_divider_3121_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(time_divider[0]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .COUT(n24309), .S1(n35));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(639[25:44])
    defparam time_divider_3121_add_4_1.INIT0 = 16'hF000;
    defparam time_divider_3121_add_4_1.INIT1 = 16'h0555;
    defparam time_divider_3121_add_4_1.INJECT1_0 = "NO";
    defparam time_divider_3121_add_4_1.INJECT1_1 = "NO";
    CCU2D add_850_7 (.A0(mic_window_count[5]), .B0(n60), .C0(GND_net), 
          .D0(GND_net), .A1(mic_window_count[6]), .B1(n60), .C1(GND_net), 
          .D1(GND_net), .CIN(n24307), .S0(n10908), .S1(n10909));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(876[41:64])
    defparam add_850_7.INIT0 = 16'hd222;
    defparam add_850_7.INIT1 = 16'hd222;
    defparam add_850_7.INJECT1_0 = "NO";
    defparam add_850_7.INJECT1_1 = "NO";
    CCU2D spi_channel_index_3115_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(n25381), .B1(n7_adj_3328), .C1(spi_channel_index[0]), 
          .D1(GND_net), .COUT(n24443), .S1(n40_adj_3254));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115_add_4_1.INIT0 = 16'hF000;
    defparam spi_channel_index_3115_add_4_1.INIT1 = 16'h7878;
    defparam spi_channel_index_3115_add_4_1.INJECT1_0 = "NO";
    defparam spi_channel_index_3115_add_4_1.INJECT1_1 = "NO";
    CCU2D spi_byte_count_3117_add_4_9 (.A0(spi_byte_count[7]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(spi_byte_count[8]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24441), .S0(n43_adj_3270), 
          .S1(n42_adj_3271));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117_add_4_9.INIT0 = 16'hfaaa;
    defparam spi_byte_count_3117_add_4_9.INIT1 = 16'hfaaa;
    defparam spi_byte_count_3117_add_4_9.INJECT1_0 = "NO";
    defparam spi_byte_count_3117_add_4_9.INJECT1_1 = "NO";
    CCU2D add_850_5 (.A0(mic_window_count[3]), .B0(n60), .C0(GND_net), 
          .D0(GND_net), .A1(mic_window_count[4]), .B1(n60), .C1(GND_net), 
          .D1(GND_net), .CIN(n24306), .COUT(n24307), .S0(n10906), .S1(n10907));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(876[41:64])
    defparam add_850_5.INIT0 = 16'hd222;
    defparam add_850_5.INIT1 = 16'hd222;
    defparam add_850_5.INJECT1_0 = "NO";
    defparam add_850_5.INJECT1_1 = "NO";
    CCU2D spi_byte_count_3117_add_4_7 (.A0(spi_byte_count[5]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(spi_byte_count[6]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24440), .COUT(n24441), .S0(n45_adj_3268), 
          .S1(n44_adj_3269));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117_add_4_7.INIT0 = 16'hfaaa;
    defparam spi_byte_count_3117_add_4_7.INIT1 = 16'hfaaa;
    defparam spi_byte_count_3117_add_4_7.INJECT1_0 = "NO";
    defparam spi_byte_count_3117_add_4_7.INJECT1_1 = "NO";
    LUT4 i7_4_lut_adj_304 (.A(n13_adj_3224), .B(n11), .C(n13_adj_3225), 
         .D(spi_command[0]), .Z(n8)) /* synthesis lut_function=(!((((D)+!C)+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i7_4_lut_adj_304.init = 16'h0080;
    LUT4 i1_2_lut_adj_305 (.A(mic_phase[0]), .B(n22321), .Z(n18965)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_adj_305.init = 16'heeee;
    CCU2D spi_byte_count_3117_add_4_5 (.A0(spi_byte_count[3]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(spi_byte_count[4]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24439), .COUT(n24440), .S0(n47_adj_3266), 
          .S1(n46_adj_3267));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117_add_4_5.INIT0 = 16'hfaaa;
    defparam spi_byte_count_3117_add_4_5.INIT1 = 16'hfaaa;
    defparam spi_byte_count_3117_add_4_5.INJECT1_0 = "NO";
    defparam spi_byte_count_3117_add_4_5.INJECT1_1 = "NO";
    LUT4 i5_4_lut_adj_306 (.A(n14_adj_3232), .B(spi_command[1]), .C(n21845), 
         .D(spi_byte_count[4]), .Z(n13_adj_3224)) /* synthesis lut_function=(!((B+((D)+!C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i5_4_lut_adj_306.init = 16'h0020;
    LUT4 spi1_miso_I_23_3_lut (.A(spi1_miso_N_2453), .B(pcm_audio_miso), 
         .C(spi_audio_read_cmd), .Z(spi1_miso_N_2452)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(436[24] 440[30])
    defparam spi1_miso_I_23_3_lut.init = 16'hcaca;
    CCU2D spi_byte_count_3117_add_4_3 (.A0(spi_byte_count[1]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(spi_byte_count[2]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24438), .COUT(n24439), .S0(n49_adj_3264), 
          .S1(n48_adj_3265));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117_add_4_3.INIT0 = 16'hfaaa;
    defparam spi_byte_count_3117_add_4_3.INIT1 = 16'hfaaa;
    defparam spi_byte_count_3117_add_4_3.INJECT1_0 = "NO";
    defparam spi_byte_count_3117_add_4_3.INJECT1_1 = "NO";
    FD1P3AX spi_command_i0_i2 (.D(spi_rx_shift[1]), .SP(spi1_sck_c_enable_171), 
            .CK(spi1_sck_c), .Q(spi_command[2])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_command_i0_i2.GSR = "ENABLED";
    FD1P3AX spi_command_i0_i3 (.D(spi_rx_shift[2]), .SP(spi1_sck_c_enable_171), 
            .CK(spi1_sck_c), .Q(spi_command[3])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_command_i0_i3.GSR = "ENABLED";
    FD1P3AX spi_command_i0_i4 (.D(spi_rx_shift[3]), .SP(spi1_sck_c_enable_171), 
            .CK(spi1_sck_c), .Q(spi_command[4])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_command_i0_i4.GSR = "ENABLED";
    FD1P3AX spi_command_i0_i5 (.D(spi_rx_shift[4]), .SP(spi1_sck_c_enable_171), 
            .CK(spi1_sck_c), .Q(spi_command[5])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_command_i0_i5.GSR = "ENABLED";
    FD1P3AX spi_command_i0_i6 (.D(spi_rx_shift[5]), .SP(spi1_sck_c_enable_171), 
            .CK(spi1_sck_c), .Q(spi_command[6])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_command_i0_i6.GSR = "ENABLED";
    FD1P3AX spi_command_i0_i7 (.D(spi_rx_shift[6]), .SP(spi1_sck_c_enable_171), 
            .CK(spi1_sck_c), .Q(spi_command[7])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam spi_command_i0_i7.GSR = "ENABLED";
    LUT4 i9730_4_lut (.A(ev_rd_data[63]), .B(ev_in_clear), .C(ev_ch_hi_7), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[63])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9730_4_lut.init = 16'h1222;
    LUT4 i3_4_lut_adj_307 (.A(spi_byte_count[1]), .B(n18_adj_3336), .C(spi_byte_count[2]), 
         .D(spi_byte_count[3]), .Z(n11)) /* synthesis lut_function=(!(A (((D)+!C)+!B)+!A ((C (D)+!C !(D))+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i3_4_lut_adj_307.init = 16'h04c0;
    LUT4 spi1_miso_I_25_4_lut (.A(spi1_miso_N_2462), .B(spi1_miso_N_2456), 
         .C(n21097), .D(n21099), .Z(spi1_miso_N_2454)) /* synthesis lut_function=(!(A (B (C (D))+!B (C))+!A (((D)+!C)+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(438[25] 440[29])
    defparam spi1_miso_I_25_4_lut.init = 16'h0aca;
    LUT4 i10175_3_lut (.A(status_bit_index[6]), .B(status_bit_index[8]), 
         .C(status_bit_index[7]), .Z(n21097)) /* synthesis lut_function=(A (B+(C))+!A (B)) */ ;
    defparam i10175_3_lut.init = 16'hecec;
    PFUMX i4683 (.BLUT(n15618), .ALUT(n25788), .C0(ev_fall_N_2693), .Z(n15619));
    LUT4 mic_acc_word_2__bdd_4_lut_15713 (.A(mic_acc_word[2]), .B(\mic_win_i[1] [5]), 
         .C(\mic_win_q[1] [5]), .D(mic_acc_word[0]), .Z(n27083)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15713.init = 16'he4aa;
    LUT4 i10177_3_lut (.A(status_bit_index[6]), .B(status_bit_index[8]), 
         .C(status_bit_index[7]), .Z(n21099)) /* synthesis lut_function=(A (B)+!A (B (C))) */ ;
    defparam i10177_3_lut.init = 16'hc8c8;
    LUT4 spi_command_1__bdd_4_lut_16485 (.A(spi_command[1]), .B(n14_adj_3313), 
         .C(n10_adj_3333), .D(spi_command[0]), .Z(n20429)) /* synthesis lut_function=(A (B+(C+(D)))+!A (B+(C+!(D)))) */ ;
    defparam spi_command_1__bdd_4_lut_16485.init = 16'hfefd;
    CCU2D spi_byte_count_3117_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(spi_bit_count[0]), .B1(n20452), .C1(spi_byte_count[0]), 
          .D1(GND_net), .COUT(n24438), .S1(n50_adj_3263));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117_add_4_1.INIT0 = 16'hF000;
    defparam spi_byte_count_3117_add_4_1.INIT1 = 16'h7878;
    defparam spi_byte_count_3117_add_4_1.INJECT1_0 = "NO";
    defparam spi_byte_count_3117_add_4_1.INJECT1_1 = "NO";
    FD1S3AX spi_byte_count_3117__i1 (.D(n49_adj_3264), .CK(spi1_sck_c), 
            .Q(spi_byte_count[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117__i1.GSR = "ENABLED";
    FD1S3AX spi_byte_count_3117__i2 (.D(n48_adj_3265), .CK(spi1_sck_c), 
            .Q(spi_byte_count[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117__i2.GSR = "ENABLED";
    FD1S3AX spi_byte_count_3117__i3 (.D(n47_adj_3266), .CK(spi1_sck_c), 
            .Q(spi_byte_count[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117__i3.GSR = "ENABLED";
    FD1S3AX spi_byte_count_3117__i4 (.D(n46_adj_3267), .CK(spi1_sck_c), 
            .Q(spi_byte_count[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117__i4.GSR = "ENABLED";
    FD1S3AX spi_byte_count_3117__i5 (.D(n45_adj_3268), .CK(spi1_sck_c), 
            .Q(spi_byte_count[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117__i5.GSR = "ENABLED";
    FD1S3AX spi_byte_count_3117__i6 (.D(n44_adj_3269), .CK(spi1_sck_c), 
            .Q(spi_byte_count[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117__i6.GSR = "ENABLED";
    FD1S3AX spi_byte_count_3117__i7 (.D(n43_adj_3270), .CK(spi1_sck_c), 
            .Q(spi_byte_count[7])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117__i7.GSR = "ENABLED";
    FD1S3AX spi_byte_count_3117__i8 (.D(n42_adj_3271), .CK(spi1_sck_c), 
            .Q(spi_byte_count[8])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(532[35:56])
    defparam spi_byte_count_3117__i8.GSR = "ENABLED";
    FD1S3AX spi_rgb_captured_3116__i1 (.D(n14_adj_3261), .CK(spi1_sck_c), 
            .Q(spi_rgb_captured[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(527[49:72])
    defparam spi_rgb_captured_3116__i1.GSR = "ENABLED";
    FD1S3AX spi_channel_index_3115__i1 (.D(n39_adj_3255), .CK(spi1_sck_c), 
            .Q(spi_channel_index[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115__i1.GSR = "ENABLED";
    FD1S3AX spi_channel_index_3115__i2 (.D(n38_adj_3256), .CK(spi1_sck_c), 
            .Q(spi_channel_index[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115__i2.GSR = "ENABLED";
    FD1S3AX spi_channel_index_3115__i3 (.D(n37), .CK(spi1_sck_c), .Q(spi_channel_index[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115__i3.GSR = "ENABLED";
    FD1S3AX spi_channel_index_3115__i4 (.D(n36_adj_3257), .CK(spi1_sck_c), 
            .Q(spi_channel_index[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115__i4.GSR = "ENABLED";
    FD1S3AX spi_channel_index_3115__i5 (.D(n35_adj_3258), .CK(spi1_sck_c), 
            .Q(spi_channel_index[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115__i5.GSR = "ENABLED";
    FD1S3AX spi_channel_index_3115__i6 (.D(n34_adj_3259), .CK(spi1_sck_c), 
            .Q(spi_channel_index[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(516[58:82])
    defparam spi_channel_index_3115__i6.GSR = "ENABLED";
    LUT4 i1_4_lut_adj_308 (.A(n17023), .B(status_miso_q), .C(n12_adj_3315), 
         .D(n8_adj_3318), .Z(status_miso_bit)) /* synthesis lut_function=(A (B)+!A (B (C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(138[17:33])
    defparam i1_4_lut_adj_308.init = 16'hccc8;
    LUT4 i5_4_lut_adj_309 (.A(status_bit_index[7]), .B(status_bit_index[0]), 
         .C(status_bit_index[2]), .D(status_bit_index[1]), .Z(n12_adj_3315)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(138[17:33])
    defparam i5_4_lut_adj_309.init = 16'hfffe;
    LUT4 i2_3_lut_adj_310 (.A(mic_acc_state[1]), .B(mic_acc_state[2]), .C(mic_acc_state[0]), 
         .Z(mic_acc_busy_N_2292)) /* synthesis lut_function=(!(A+((C)+!B))) */ ;
    defparam i2_3_lut_adj_310.init = 16'h0404;
    CCU2D add_850_3 (.A0(mic_window_count[1]), .B0(n60), .C0(GND_net), 
          .D0(GND_net), .A1(mic_window_count[2]), .B1(n60), .C1(GND_net), 
          .D1(GND_net), .CIN(n24305), .COUT(n24306), .S0(n10904), .S1(n36));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(876[41:64])
    defparam add_850_3.INIT0 = 16'hd222;
    defparam add_850_3.INIT1 = 16'hd222;
    defparam add_850_3.INJECT1_0 = "NO";
    defparam add_850_3.INJECT1_1 = "NO";
    LUT4 i1_2_lut_adj_311 (.A(status_bit_index[8]), .B(status_bit_index[3]), 
         .Z(n8_adj_3318)) /* synthesis lut_function=(A+(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(138[17:33])
    defparam i1_2_lut_adj_311.init = 16'heeee;
    LUT4 i2_3_lut_adj_312 (.A(status_bit_index[6]), .B(status_bit_index[5]), 
         .C(status_bit_index[4]), .Z(n17023)) /* synthesis lut_function=(A+(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(431[27:54])
    defparam i2_3_lut_adj_312.init = 16'hfefe;
    LUT4 i1_2_lut_adj_313 (.A(pll_clk_enable_42), .B(mic_run_state_1__N_2410[1]), 
         .Z(pll_clk_enable_587)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i1_2_lut_adj_313.init = 16'heeee;
    LUT4 i2_2_lut_adj_314 (.A(spi_command[5]), .B(spi_command[4]), .Z(n10_adj_3228)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i2_2_lut_adj_314.init = 16'h4444;
    PFUMX i24 (.BLUT(n25748), .ALUT(n25363), .C0(spi_byte_count[5]), .Z(n13_adj_3230));
    LUT4 i9800_2_lut (.A(mic_lo_n_next_6__N_648[6]), .B(n13_adj_3231), .Z(mic_lo_n_next[6])) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(230[33:79])
    defparam i9800_2_lut.init = 16'h8888;
    LUT4 i4_2_lut_adj_315 (.A(spi_command[3]), .B(spi_command[2]), .Z(n14_adj_3232)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i4_2_lut_adj_315.init = 16'h4444;
    LUT4 i8_3_lut (.A(feed_fill[5]), .B(n16), .C(feed_fill[1]), .Z(n18_adj_3355)) /* synthesis lut_function=(A+(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(374[29:49])
    defparam i8_3_lut.init = 16'hfefe;
    LUT4 i14878_2_lut_3_lut_4_lut (.A(ev_ch[3]), .B(ev_ch[4]), .C(ev_ch[6]), 
         .D(ev_ch[5]), .Z(ev_ch_hi_3)) /* synthesis lut_function=(!(((C+(D))+!B)+!A)) */ ;
    defparam i14878_2_lut_3_lut_4_lut.init = 16'h0008;
    LUT4 mux_679_i9_3_lut_4_lut (.A(pending_sequence[8]), .B(accepted_sequence_spi[8]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[8])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i9_3_lut_4_lut.init = 16'hacaa;
    LUT4 i2_4_lut_adj_316 (.A(pcm_rd_ptr_spi[3]), .B(n4_adj_3351), .C(pcm_payload_bit[7]), 
         .D(n6_adj_3352), .Z(pcm_spi_sample_15__N_1381[4])) /* synthesis lut_function=(!(A (B (C+(D))+!B !(C+(D)))+!A (B (C (D))+!B !(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(430[18:55])
    defparam i2_4_lut_adj_316.init = 16'h366c;
    LUT4 i14900_2_lut_3_lut_4_lut (.A(ev_ch[3]), .B(ev_ch[4]), .C(ev_ch[6]), 
         .D(ev_ch[5]), .Z(ev_ch_hi_7)) /* synthesis lut_function=(!(((C+!(D))+!B)+!A)) */ ;
    defparam i14900_2_lut_3_lut_4_lut.init = 16'h0800;
    LUT4 i1_2_lut_adj_317 (.A(pcm_payload_bit[8]), .B(pcm_rd_ptr_spi[4]), 
         .Z(n4_adj_3351)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(430[18:55])
    defparam i1_2_lut_adj_317.init = 16'h6666;
    LUT4 mux_679_i8_3_lut_4_lut (.A(pending_sequence[7]), .B(accepted_sequence_spi[7]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[7])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i8_3_lut_4_lut.init = 16'hacaa;
    PFUMX i16171 (.BLUT(n27894), .ALUT(n27895), .C0(status_bit_index[1]), 
          .Z(n27896));
    LUT4 mux_679_i7_3_lut_4_lut (.A(pending_sequence[6]), .B(accepted_sequence_spi[6]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[6])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i7_3_lut_4_lut.init = 16'hacaa;
    spi_mic_stream mic_stream_i (.sck_N_3068(sck_N_3068), .spi_mic_cs_n_c(spi_mic_cs_n_c), 
            .mic_latest({mic_latest}), .spi_mic_miso_c(spi_mic_miso_c), 
            .n28579(n28579), .n28580(n28580)) /* synthesis syn_module_defined=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1033[20] 1036[6])
    LUT4 n27173_bdd_4_lut (.A(n27173), .B(\mic_win_q[0] [7]), .C(\mic_win_i[0] [7]), 
         .D(mic_acc_word[0]), .Z(n27176)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27173_bdd_4_lut.init = 16'haad8;
    LUT4 i9729_4_lut (.A(ev_rd_data[64]), .B(ev_in_clear), .C(ev_ch_hi_8), 
         .D(ev_ch_lo_0), .Z(ev_wr_data[64])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9729_4_lut.init = 16'h1222;
    LUT4 mic_acc_word_2__bdd_4_lut_15783 (.A(mic_acc_word[2]), .B(\mic_win_i[1] [7]), 
         .C(\mic_win_q[1] [7]), .D(mic_acc_word[0]), .Z(n27173)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15783.init = 16'he4aa;
    LUT4 i14876_2_lut_3_lut_4_lut (.A(ev_ch[3]), .B(ev_ch[4]), .C(ev_ch[6]), 
         .D(ev_ch[5]), .Z(ev_ch_hi_4)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(301[45:73])
    defparam i14876_2_lut_3_lut_4_lut.init = 16'h0100;
    LUT4 i14892_2_lut_3_lut_4_lut (.A(ev_ch[3]), .B(ev_ch[4]), .C(ev_ch[6]), 
         .D(ev_ch[5]), .Z(ev_ch_hi_0)) /* synthesis lut_function=(!(A+(B+(C+(D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(301[45:73])
    defparam i14892_2_lut_3_lut_4_lut.init = 16'h0001;
    PFUMX i99 (.BLUT(n29), .ALUT(n25724), .C0(spi_byte_count[7]), .Z(n97));
    LUT4 n10975_bdd_4_lut (.A(n21149), .B(mic_acc_state[2]), .C(mic_acc_state[0]), 
         .D(mic_acc_state[1]), .Z(n28090)) /* synthesis lut_function=(!(A (B (C+(D))+!B !(C+(D)))+!A (B (C+(D))+!B !(D)))) */ ;
    defparam n10975_bdd_4_lut.init = 16'h332c;
    LUT4 i1_2_lut_adj_318 (.A(fpga_cs_n_c), .B(n17166), .Z(n21845)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(75[24:33])
    defparam i1_2_lut_adj_318.init = 16'h4444;
    LUT4 sub_1618_inv_0_i3_1_lut (.A(status_bit_index[2]), .Z(spi1_miso_N_2463[2])) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(438[69:94])
    defparam sub_1618_inv_0_i3_1_lut.init = 16'h5555;
    LUT4 i14866_2_lut_3_lut_4_lut (.A(ev_ch[3]), .B(ev_ch[4]), .C(ev_ch[6]), 
         .D(ev_ch[5]), .Z(ev_ch_hi_5)) /* synthesis lut_function=(!((B+(C+!(D)))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(301[45:73])
    defparam i14866_2_lut_3_lut_4_lut.init = 16'h0200;
    LUT4 i2_4_lut_adj_319 (.A(spi_byte_count[1]), .B(n4_adj_3252), .C(n6_adj_3247), 
         .D(spi_byte_count[3]), .Z(n17166)) /* synthesis lut_function=(A (B ((D)+!C))+!A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(75[24:33])
    defparam i2_4_lut_adj_319.init = 16'hcc4c;
    PFUMX i16169 (.BLUT(n27891), .ALUT(n27892), .C0(status_bit_index[1]), 
          .Z(n27893));
    LUT4 i5_4_lut_adj_320 (.A(spi_version[1]), .B(spi_version[4]), .C(spi_version[6]), 
         .D(spi_version[0]), .Z(n13)) /* synthesis lut_function=(A+(B+(C+!(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(550[34:54])
    defparam i5_4_lut_adj_320.init = 16'hfeff;
    LUT4 ev_run_hold_s5_83__I_0_i69_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_68), .D(ev_run_hold_s5[68]), .Z(us_tx_next[68])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i69_3_lut_4_lut.init = 16'hbf40;
    LUT4 i14771_4_lut (.A(n24568), .B(payload_end), .C(n25532), .D(spi_phase_only_N_2792), 
         .Z(n25720)) /* synthesis lut_function=(A (B)+!A (B+!(C+!(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(463[29:90])
    defparam i14771_4_lut.init = 16'hcdcc;
    LUT4 i14935_4_lut (.A(n15_adj_3242), .B(status_bit_index[1]), .C(n14_adj_3243), 
         .D(status_bit_index[5]), .Z(spi1_sck_N_161_enable_9)) /* synthesis lut_function=(!(A (B (C (D))))) */ ;
    defparam i14935_4_lut.init = 16'h7fff;
    PFUMX i16167 (.BLUT(n27888), .ALUT(n27889), .C0(status_bit_index[1]), 
          .Z(n27890));
    LUT4 i14884_2_lut_3_lut_4_lut (.A(ev_ch[3]), .B(ev_ch[4]), .C(ev_ch[6]), 
         .D(ev_ch[5]), .Z(ev_ch_hi_1)) /* synthesis lut_function=(!((B+(C+(D)))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(301[45:73])
    defparam i14884_2_lut_3_lut_4_lut.init = 16'h0002;
    LUT4 i1_2_lut_3_lut_adj_321 (.A(mic_phase[0]), .B(mic_phase[1]), .C(mic_phase[3]), 
         .Z(n25329)) /* synthesis lut_function=(!(A+(B+!(C)))) */ ;
    defparam i1_2_lut_3_lut_adj_321.init = 16'h1010;
    LUT4 i6_4_lut_adj_322 (.A(status_bit_index[2]), .B(status_bit_index[7]), 
         .C(status_bit_index[4]), .D(status_bit_index[3]), .Z(n15_adj_3242)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i6_4_lut_adj_322.init = 16'h8000;
    PUR PUR_INST (.PUR(VCC_net));
    defparam PUR_INST.RST_PULSE = 1;
    LUT4 i5_3_lut_adj_323 (.A(status_bit_index[8]), .B(status_bit_index[0]), 
         .C(status_bit_index[6]), .Z(n14_adj_3243)) /* synthesis lut_function=(A (B (C))) */ ;
    defparam i5_3_lut_adj_323.init = 16'h8080;
    LUT4 i6922_1_lut (.A(n10989), .Z(mic_acc_busy_N_2293)) /* synthesis lut_function=(!(A)) */ ;
    defparam i6922_1_lut.init = 16'h5555;
    LUT4 i14949_2_lut_3_lut_4_lut (.A(ev_ch[5]), .B(ev_ch[6]), .C(ev_ch[4]), 
         .D(ev_ch[3]), .Z(ev_ch_hi_8)) /* synthesis lut_function=(!(A+((C+(D))+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(301[45:73])
    defparam i14949_2_lut_3_lut_4_lut.init = 16'h0004;
    LUT4 i14924_2_lut_3_lut_4_lut (.A(ev_ch[5]), .B(ev_ch[6]), .C(ev_ch[4]), 
         .D(ev_ch[3]), .Z(ev_ch_hi_9)) /* synthesis lut_function=(!(A+((C+!(D))+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(301[45:73])
    defparam i14924_2_lut_3_lut_4_lut.init = 16'h0400;
    LUT4 i14930_2_lut_3_lut_4_lut (.A(ev_ch[3]), .B(ev_ch[4]), .C(ev_ch[6]), 
         .D(ev_ch[5]), .Z(ev_ch_hi_6)) /* synthesis lut_function=(!(A+((C+!(D))+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(301[45:73])
    defparam i14930_2_lut_3_lut_4_lut.init = 16'h0400;
    LUT4 i1_4_lut_adj_324 (.A(spi_byte_count[5]), .B(spi_byte_count[4]), 
         .C(spi_byte_count[2]), .D(spi_byte_count[0]), .Z(n38)) /* synthesis lut_function=(!(A (B+(C))+!A (B (C)+!B !(C+!(D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(482[21] 530[24])
    defparam i1_4_lut_adj_324.init = 16'h1617;
    LUT4 i14913_2_lut_3_lut_4_lut (.A(ev_ch[3]), .B(ev_ch[4]), .C(ev_ch[6]), 
         .D(ev_ch[5]), .Z(ev_ch_hi_10)) /* synthesis lut_function=(!(A+(((D)+!C)+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(301[45:73])
    defparam i14913_2_lut_3_lut_4_lut.init = 16'h0040;
    LUT4 i9_4_lut_adj_325 (.A(n25488), .B(n25480), .C(n25482), .D(n16_adj_3245), 
         .Z(payload_end)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;
    defparam i9_4_lut_adj_325.init = 16'h0100;
    LUT4 i14886_4_lut (.A(n16375), .B(spi_command[0]), .C(n17148), .D(n25484), 
         .Z(invalid_frame_spi_N_2536)) /* synthesis lut_function=(!((B (C+!(D))+!B (C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(540[30] 572[24])
    defparam i14886_4_lut.init = 16'h0a02;
    LUT4 i14881_2_lut_3_lut_4_lut (.A(ev_ch[3]), .B(ev_ch[4]), .C(ev_ch[6]), 
         .D(ev_ch[5]), .Z(ev_ch_hi_2)) /* synthesis lut_function=(!(A+((C+(D))+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(301[45:73])
    defparam i14881_2_lut_3_lut_4_lut.init = 16'h0004;
    CCU2D ev_ch_3124_add_4_7 (.A0(ev_ch[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(ev_ch[6]), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24436), .S0(n35_adj_3277), .S1(n34_adj_3278));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124_add_4_7.INIT0 = 16'hfaaa;
    defparam ev_ch_3124_add_4_7.INIT1 = 16'hfaaa;
    defparam ev_ch_3124_add_4_7.INJECT1_0 = "NO";
    defparam ev_ch_3124_add_4_7.INJECT1_1 = "NO";
    LUT4 ev_run_hold_s5_83__I_0_i42_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_41), .D(ev_run_hold_s5[41]), .Z(us_tx_next[41])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i42_3_lut_4_lut.init = 16'hbf40;
    LUT4 i13309_2_lut (.A(rmw_slot[0]), .B(build_level_eff[0]), .Z(ev_sum[0])) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;
    defparam i13309_2_lut.init = 16'h6666;
    LUT4 n16386_bdd_4_lut_16556 (.A(frame_toggle_seen), .B(mod_active), 
         .C(frame_toggle_sync), .D(n7), .Z(n28503)) /* synthesis lut_function=(!(A (B+((D)+!C))+!A (B+(C+(D))))) */ ;
    defparam n16386_bdd_4_lut_16556.init = 16'h0021;
    LUT4 i9728_4_lut (.A(ev_rd_data[65]), .B(ev_in_clear), .C(ev_ch_hi_8), 
         .D(ev_ch_lo_1), .Z(ev_wr_data[65])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9728_4_lut.init = 16'h1222;
    LUT4 ev_run_hold_s5_83__I_0_i41_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_40), .D(ev_run_hold_s5[40]), .Z(us_tx_next[40])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i41_3_lut_4_lut.init = 16'hbf40;
    LUT4 staging_rd_page_N_2729_I_0_2_lut (.A(staging_rd_page_N_2729), .B(phase_step_s3), 
         .Z(ev_rd_grant)) /* synthesis lut_function=(!((B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(322[33:70])
    defparam staging_rd_page_N_2729_I_0_2_lut.init = 16'h2222;
    LUT4 status_next_bit_I_0_i124_4_lut (.A(n26689), .B(n25522), .C(status_next_index[3]), 
         .D(status_next_index[2]), .Z(n124)) /* synthesis lut_function=(A (B (C+(D))+!B (C))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_I_0_i124_4_lut.init = 16'haca0;
    LUT4 ev_run_hold_s5_83__I_0_i40_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_39), .D(ev_run_hold_s5[39]), .Z(us_tx_next[39])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i40_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i39_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_38), .D(ev_run_hold_s5[38]), .Z(us_tx_next[38])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i39_3_lut_4_lut.init = 16'hbf40;
    LUT4 i1_4_lut_adj_326 (.A(n24506), .B(n18_adj_3336), .C(spi_version[0]), 
         .D(n27408), .Z(n17148)) /* synthesis lut_function=(A (B)+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(540[30] 572[24])
    defparam i1_4_lut_adj_326.init = 16'hc888;
    LUT4 i9_4_lut_adj_327 (.A(n17_adj_3357), .B(spi_byte_count[8]), .C(n16_adj_3221), 
         .D(n13_adj_3230), .Z(n17144)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;
    defparam i9_4_lut_adj_327.init = 16'h2000;
    LUT4 i7_4_lut_adj_328 (.A(spi_bit_count[2]), .B(spi_byte_count[4]), 
         .C(spi_byte_count[2]), .D(spi_bit_count[1]), .Z(n17_adj_3357)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;
    defparam i7_4_lut_adj_328.init = 16'h2000;
    LUT4 i3_4_lut_adj_329 (.A(n12_adj_3344), .B(status_next_index[1]), .C(status_next_index[3]), 
         .D(status_next_index[2]), .Z(n24696)) /* synthesis lut_function=(!((B+(C+(D)))+!A)) */ ;
    defparam i3_4_lut_adj_329.init = 16'h0002;
    LUT4 status_next_bit_I_0_i12_3_lut (.A(status_hold[14]), .B(status_hold[15]), 
         .C(status_next_index[0]), .Z(n12_adj_3344)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam status_next_bit_I_0_i12_3_lut.init = 16'hacac;
    CCU2D add_850_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n23793), .B1(n5), .C1(n6_adj_3227), .D1(n13537), .COUT(n24305), 
          .S1(n10903));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(876[41:64])
    defparam add_850_1.INIT0 = 16'hF000;
    defparam add_850_1.INIT1 = 16'h56aa;
    defparam add_850_1.INJECT1_0 = "NO";
    defparam add_850_1.INJECT1_1 = "NO";
    CCU2D ev_ch_3124_add_4_5 (.A0(ev_ch[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(ev_ch[4]), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24435), .COUT(n24436), .S0(n37_adj_3275), .S1(n36_adj_3276));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124_add_4_5.INIT0 = 16'hfaaa;
    defparam ev_ch_3124_add_4_5.INIT1 = 16'hfaaa;
    defparam ev_ch_3124_add_4_5.INJECT1_0 = "NO";
    defparam ev_ch_3124_add_4_5.INJECT1_1 = "NO";
    LUT4 i6_4_lut_adj_330 (.A(expected_next_8__N_1406[3]), .B(spi_bit_count[0]), 
         .C(n20469), .D(fpga_cs_n_c), .Z(n16_adj_3221)) /* synthesis lut_function=(!(((C+(D))+!B)+!A)) */ ;
    defparam i6_4_lut_adj_330.init = 16'h0008;
    LUT4 ev_run_hold_s5_83__I_0_i38_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_37), .D(ev_run_hold_s5[37]), .Z(us_tx_next[37])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i38_3_lut_4_lut.init = 16'hbf40;
    PFUMX i16163 (.BLUT(n27882), .ALUT(n27883), .C0(mic_done), .Z(n27884));
    LUT4 i2_4_lut_adj_331 (.A(spi_command[3]), .B(spi_command[2]), .C(spi_command[0]), 
         .D(spi_command[1]), .Z(n24506)) /* synthesis lut_function=(!(A+(B+(C (D)+!C !(D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(540[30] 572[24])
    defparam i2_4_lut_adj_331.init = 16'h0110;
    LUT4 i14491_2_lut_3_lut (.A(mic_phase[0]), .B(mic_phase[1]), .C(mic_phase[2]), 
         .Z(n25616)) /* synthesis lut_function=(A+(B+(C))) */ ;
    defparam i14491_2_lut_3_lut.init = 16'hfefe;
    CCU2D ev_ch_3124_add_4_3 (.A0(ev_ch[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(ev_ch[2]), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24434), .COUT(n24435), .S0(n39_adj_3273), .S1(n38_adj_3274));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124_add_4_3.INIT0 = 16'hfaaa;
    defparam ev_ch_3124_add_4_3.INIT1 = 16'hfaaa;
    defparam ev_ch_3124_add_4_3.INJECT1_0 = "NO";
    defparam ev_ch_3124_add_4_3.INJECT1_1 = "NO";
    CCU2D ev_ch_3124_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(ev_ch[0]), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .COUT(n24434), .S1(n40_adj_3272));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(773[30:42])
    defparam ev_ch_3124_add_4_1.INIT0 = 16'hF000;
    defparam ev_ch_3124_add_4_1.INIT1 = 16'h0555;
    defparam ev_ch_3124_add_4_1.INJECT1_0 = "NO";
    defparam ev_ch_3124_add_4_1.INJECT1_1 = "NO";
    CCU2D mic_warm_half_3125_add_4_9 (.A0(mic_warm_half[7]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24433), .S0(n38_adj_3286));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125_add_4_9.INIT0 = 16'hfaaa;
    defparam mic_warm_half_3125_add_4_9.INIT1 = 16'h0000;
    defparam mic_warm_half_3125_add_4_9.INJECT1_0 = "NO";
    defparam mic_warm_half_3125_add_4_9.INJECT1_1 = "NO";
    CCU2D mic_warm_half_3125_add_4_7 (.A0(mic_warm_half[5]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_warm_half[6]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24432), .COUT(n24433), .S0(n40_adj_3284), 
          .S1(n39_adj_3285));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125_add_4_7.INIT0 = 16'hfaaa;
    defparam mic_warm_half_3125_add_4_7.INIT1 = 16'hfaaa;
    defparam mic_warm_half_3125_add_4_7.INJECT1_0 = "NO";
    defparam mic_warm_half_3125_add_4_7.INJECT1_1 = "NO";
    CCU2D mic_warm_half_3125_add_4_5 (.A0(mic_warm_half[3]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_warm_half[4]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24431), .COUT(n24432), .S0(n42_adj_3282), 
          .S1(n41_adj_3283));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125_add_4_5.INIT0 = 16'hfaaa;
    defparam mic_warm_half_3125_add_4_5.INIT1 = 16'hfaaa;
    defparam mic_warm_half_3125_add_4_5.INJECT1_0 = "NO";
    defparam mic_warm_half_3125_add_4_5.INJECT1_1 = "NO";
    LUT4 i1_2_lut_adj_332 (.A(n31), .B(spi1_sck_c_enable_46), .Z(spi1_sck_c_enable_148)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i1_2_lut_adj_332.init = 16'h4444;
    LUT4 i14873_4_lut (.A(n7_adj_3342), .B(n12_adj_3331), .C(spi_byte_count[0]), 
         .D(spi_byte_count[4]), .Z(spi1_sck_c_enable_20)) /* synthesis lut_function=(!(A+((C+!(D))+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i14873_4_lut.init = 16'h0400;
    LUT4 ev_run_hold_s5_83__I_0_i37_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_36), .D(ev_run_hold_s5[36]), .Z(us_tx_next[36])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i37_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i36_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_35), .D(ev_run_hold_s5[35]), .Z(us_tx_next[35])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i36_3_lut_4_lut.init = 16'hbf40;
    LUT4 i14398_2_lut (.A(status_next_index[0]), .B(status_next_index[1]), 
         .Z(n25522)) /* synthesis lut_function=(A (B)) */ ;
    defparam i14398_2_lut.init = 16'h8888;
    LUT4 n16386_bdd_4_lut (.A(n16386), .B(ws2812_enable_N_2601), .C(frame_req_mod_N_2752), 
         .D(n28503), .Z(pll_clk_enable_227)) /* synthesis lut_function=(A+(B (C+(D))+!B (C))) */ ;
    defparam n16386_bdd_4_lut.init = 16'hfefa;
    LUT4 i1_3_lut_4_lut_adj_333 (.A(mic_phase[0]), .B(n109), .C(n22308), 
         .D(pcm_acc_next[3]), .Z(n5439)) /* synthesis lut_function=(!(A+!(B (C+(D))))) */ ;
    defparam i1_3_lut_4_lut_adj_333.init = 16'h4440;
    CCU2D mic_warm_half_3125_add_4_3 (.A0(mic_warm_half[1]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(mic_warm_half[2]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24430), .COUT(n24431), .S0(n44_adj_3280), 
          .S1(n43_adj_3281));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125_add_4_3.INIT0 = 16'hfaaa;
    defparam mic_warm_half_3125_add_4_3.INIT1 = 16'hfaaa;
    defparam mic_warm_half_3125_add_4_3.INJECT1_0 = "NO";
    defparam mic_warm_half_3125_add_4_3.INJECT1_1 = "NO";
    CCU2D mic_warm_half_3125_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_warm_half[0]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .COUT(n24430), .S1(n45_adj_3279));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(831[34:54])
    defparam mic_warm_half_3125_add_4_1.INIT0 = 16'hF000;
    defparam mic_warm_half_3125_add_4_1.INIT1 = 16'h0555;
    defparam mic_warm_half_3125_add_4_1.INJECT1_0 = "NO";
    defparam mic_warm_half_3125_add_4_1.INJECT1_1 = "NO";
    CCU2D add_2602_9 (.A0(\mic_acc_q[3] [6]), .B0(n46_adj_3223), .C0(n4628), 
          .D0(GND_net), .A1(\mic_acc_q[3] [7]), .B1(n46_adj_3223), .C1(n4628), 
          .D1(GND_net), .CIN(n24303), .S0(n5768), .S1(n5767));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2602_9.INIT0 = 16'hd212;
    defparam add_2602_9.INIT1 = 16'hd212;
    defparam add_2602_9.INJECT1_0 = "NO";
    defparam add_2602_9.INJECT1_1 = "NO";
    LUT4 i2_3_lut_adj_334 (.A(mic_run_state[1]), .B(mic_run_state[0]), .C(swap_now_s3), 
         .Z(mic_run_state_1__N_2410[1])) /* synthesis lut_function=(!(A+!(B (C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i2_3_lut_adj_334.init = 16'h4040;
    LUT4 i13227_2_lut_4_lut (.A(mic_sample_count[1]), .B(mic_phase[0]), 
         .C(n22321), .D(mic_sample_count[0]), .Z(n24)) /* synthesis lut_function=(A (B+(C+!(D)))+!A !(B+(C+!(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(869[37:60])
    defparam i13227_2_lut_4_lut.init = 16'ha9aa;
    LUT4 i1_2_lut_adj_335 (.A(mic_warm), .B(n10847), .Z(pll_clk_enable_84)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i1_2_lut_adj_335.init = 16'h8888;
    LUT4 ev_run_hold_s5_83__I_0_i35_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_34), .D(ev_run_hold_s5[34]), .Z(us_tx_next[34])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i35_3_lut_4_lut.init = 16'hbf40;
    LUT4 n14317_bdd_3_lut (.A(n14317), .B(n14318), .C(status_bit_index[0]), 
         .Z(n28142)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam n14317_bdd_3_lut.init = 16'hacac;
    LUT4 ev_run_hold_s5_83__I_0_i70_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_69), .D(ev_run_hold_s5[69]), .Z(us_tx_next[69])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i70_3_lut_4_lut.init = 16'hbf40;
    CCU2D add_2602_7 (.A0(\mic_acc_q[3] [4]), .B0(n46_adj_3223), .C0(n4628), 
          .D0(GND_net), .A1(\mic_acc_q[3] [5]), .B1(n46_adj_3223), .C1(n4628), 
          .D1(GND_net), .CIN(n24302), .COUT(n24303), .S0(n5770), .S1(n5769));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2602_7.INIT0 = 16'hd212;
    defparam add_2602_7.INIT1 = 16'hd212;
    defparam add_2602_7.INJECT1_0 = "NO";
    defparam add_2602_7.INJECT1_1 = "NO";
    CCU2D sub_1025_add_2_17 (.A0(mic_gate_wait[15]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24429), .S0(n6864));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(955[38:59])
    defparam sub_1025_add_2_17.INIT0 = 16'h5555;
    defparam sub_1025_add_2_17.INIT1 = 16'h0000;
    defparam sub_1025_add_2_17.INJECT1_0 = "NO";
    defparam sub_1025_add_2_17.INJECT1_1 = "NO";
    ws2812_stream ws2812_i (.\reset_count[0] (reset_count[0]), .pll_clk(pll_clk), 
            .enable_N_2977(enable_N_2977), .GND_net(GND_net), .rgb_hold({rgb_hold}), 
            .ws2812_enable(ws2812_enable), .n20439(n20439), .n23953(n23953), 
            .ws2812_frame_done(ws2812_frame_done), .rgb_data_c(rgb_data_c)) /* synthesis syn_module_defined=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1026[19] 1032[6])
    CCU2D sub_1025_add_2_15 (.A0(mic_gate_wait[13]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_wait[14]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24428), .COUT(n24429), .S0(n6866), .S1(n6865));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(955[38:59])
    defparam sub_1025_add_2_15.INIT0 = 16'h5555;
    defparam sub_1025_add_2_15.INIT1 = 16'h5555;
    defparam sub_1025_add_2_15.INJECT1_0 = "NO";
    defparam sub_1025_add_2_15.INJECT1_1 = "NO";
    LUT4 i12_4_lut (.A(mic_gate_wait[11]), .B(mic_gate_wait[9]), .C(mic_gate_wait[14]), 
         .D(mic_gate_wait[15]), .Z(n28)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(954[21:43])
    defparam i12_4_lut.init = 16'hfffe;
    CCU2D add_2602_5 (.A0(\mic_acc_q[3] [2]), .B0(n46_adj_3223), .C0(n4628), 
          .D0(GND_net), .A1(\mic_acc_q[3] [3]), .B1(n46_adj_3223), .C1(n4628), 
          .D1(GND_net), .CIN(n24301), .COUT(n24302), .S0(n5772), .S1(n5771));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2602_5.INIT0 = 16'hd212;
    defparam add_2602_5.INIT1 = 16'hd212;
    defparam add_2602_5.INJECT1_0 = "NO";
    defparam add_2602_5.INJECT1_1 = "NO";
    CCU2D sub_1025_add_2_13 (.A0(mic_gate_wait[11]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_wait[12]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24427), .COUT(n24428), .S0(n6868), .S1(n6867));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(955[38:59])
    defparam sub_1025_add_2_13.INIT0 = 16'h5555;
    defparam sub_1025_add_2_13.INIT1 = 16'h5555;
    defparam sub_1025_add_2_13.INJECT1_0 = "NO";
    defparam sub_1025_add_2_13.INJECT1_1 = "NO";
    LUT4 mux_679_i6_3_lut_4_lut (.A(pending_sequence[5]), .B(accepted_sequence_spi[5]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[5])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i6_3_lut_4_lut.init = 16'hacaa;
    CCU2D sub_1025_add_2_11 (.A0(mic_gate_wait[9]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_wait[10]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24426), .COUT(n24427), .S0(n6870), .S1(n6869));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(955[38:59])
    defparam sub_1025_add_2_11.INIT0 = 16'h5555;
    defparam sub_1025_add_2_11.INIT1 = 16'h5555;
    defparam sub_1025_add_2_11.INJECT1_0 = "NO";
    defparam sub_1025_add_2_11.INJECT1_1 = "NO";
    CCU2D add_2602_3 (.A0(\mic_acc_q[3] [0]), .B0(n46_adj_3223), .C0(n4628), 
          .D0(GND_net), .A1(\mic_acc_q[3] [1]), .B1(n46_adj_3223), .C1(n4628), 
          .D1(GND_net), .CIN(n24300), .COUT(n24301), .S0(n5774), .S1(n5773));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2602_3.INIT0 = 16'hd121;
    defparam add_2602_3.INIT1 = 16'hd212;
    defparam add_2602_3.INJECT1_0 = "NO";
    defparam add_2602_3.INJECT1_1 = "NO";
    LUT4 i13255_3_lut_4_lut (.A(n17144), .B(n17166), .C(spi_rgb_captured[0]), 
         .D(spi_rgb_captured[1]), .Z(n14_adj_3261)) /* synthesis lut_function=(!(A (B (C (D)+!C !(D))+!B !(D))+!A !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(473[18] 578[12])
    defparam i13255_3_lut_4_lut.init = 16'h7f80;
    CCU2D sub_1025_add_2_9 (.A0(mic_gate_wait[7]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_wait[8]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24425), .COUT(n24426), .S0(n6872), .S1(n6871));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(955[38:59])
    defparam sub_1025_add_2_9.INIT0 = 16'h5555;
    defparam sub_1025_add_2_9.INIT1 = 16'h5555;
    defparam sub_1025_add_2_9.INJECT1_0 = "NO";
    defparam sub_1025_add_2_9.INJECT1_1 = "NO";
    LUT4 mux_679_i5_3_lut_4_lut (.A(pending_sequence[4]), .B(accepted_sequence_spi[4]), 
         .C(ws2812_settle[1]), .D(n28562), .Z(accepted_sequence_15__N_1001[4])) /* synthesis lut_function=(A (B+(C+!(D)))+!A !((C+!(D))+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(715[13] 721[16])
    defparam mux_679_i5_3_lut_4_lut.init = 16'hacaa;
    CCU2D sub_1025_add_2_7 (.A0(mic_gate_wait[5]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_wait[6]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24424), .COUT(n24425), .S0(n6874), .S1(n6873));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(955[38:59])
    defparam sub_1025_add_2_7.INIT0 = 16'h5555;
    defparam sub_1025_add_2_7.INIT1 = 16'h5555;
    defparam sub_1025_add_2_7.INJECT1_0 = "NO";
    defparam sub_1025_add_2_7.INJECT1_1 = "NO";
    CCU2D sub_1025_add_2_5 (.A0(mic_gate_wait[3]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_wait[4]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24423), .COUT(n24424), .S0(n6876), .S1(n6875));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(955[38:59])
    defparam sub_1025_add_2_5.INIT0 = 16'h5555;
    defparam sub_1025_add_2_5.INIT1 = 16'h5555;
    defparam sub_1025_add_2_5.INJECT1_0 = "NO";
    defparam sub_1025_add_2_5.INJECT1_1 = "NO";
    LUT4 i14537_3_lut (.A(mic_ram_rd_data[10]), .B(mic_ram_rd_data[8]), 
         .C(status_bit_index[1]), .Z(n25664)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14537_3_lut.init = 16'hcaca;
    LUT4 ev_run_hold_s5_83__I_0_i34_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_33), .D(ev_run_hold_s5[33]), .Z(us_tx_next[33])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i34_3_lut_4_lut.init = 16'hbf40;
    LUT4 ev_run_hold_s5_83__I_0_i33_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_32), .D(ev_run_hold_s5[32]), .Z(us_tx_next[32])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i33_3_lut_4_lut.init = 16'hbf40;
    LUT4 ws2812_settle_1__bdd_2_lut (.A(ws2812_settle[1]), .B(n28562), .Z(n10824)) /* synthesis lut_function=(!(A+!(B))) */ ;
    defparam ws2812_settle_1__bdd_2_lut.init = 16'h4444;
    LUT4 i2_4_lut_adj_336 (.A(spi_extension_length[2]), .B(spi_command[0]), 
         .C(spi_extension_length[1]), .D(n17020), .Z(n16375)) /* synthesis lut_function=((B+((D)+!C))+!A) */ ;
    defparam i2_4_lut_adj_336.init = 16'hffdf;
    LUT4 ev_run_hold_s5_83__I_0_i32_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_31), .D(ev_run_hold_s5[31]), .Z(us_tx_next[31])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i32_3_lut_4_lut.init = 16'hbf40;
    LUT4 i4_2_lut_adj_337 (.A(spi_byte_count[2]), .B(spi_byte_count[1]), 
         .Z(n12_adj_3331)) /* synthesis lut_function=(!(A+!(B))) */ ;
    defparam i4_2_lut_adj_337.init = 16'h4444;
    LUT4 i14536_3_lut (.A(mic_ram_rd_data[11]), .B(mic_ram_rd_data[9]), 
         .C(status_bit_index[1]), .Z(n25663)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14536_3_lut.init = 16'hcaca;
    CCU2D add_2602_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n4628), .B1(n46_adj_3223), .C1(GND_net), .D1(GND_net), 
          .COUT(n24300));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(854[17:43])
    defparam add_2602_1.INIT0 = 16'hF000;
    defparam add_2602_1.INIT1 = 16'hdddd;
    defparam add_2602_1.INJECT1_0 = "NO";
    defparam add_2602_1.INJECT1_1 = "NO";
    LUT4 mux_3392_i2_3_lut (.A(n14274), .B(n14275), .C(n14271), .Z(rd_data_7__N_2913[1])) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mux_3392_i2_3_lut.init = 16'hcaca;
    LUT4 n10868_bdd_4_lut (.A(n10868), .B(n17018), .C(n22321), .D(mic_phase[0]), 
         .Z(n28564)) /* synthesis lut_function=(!(A (B (C+(D))+!B (C)))) */ ;
    defparam n10868_bdd_4_lut.init = 16'h575f;
    LUT4 mux_3392_i3_3_lut (.A(n14276), .B(n14277), .C(n14271), .Z(rd_data_7__N_2913[2])) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mux_3392_i3_3_lut.init = 16'hcaca;
    LUT4 mux_3392_i4_3_lut (.A(n14278), .B(n14279), .C(n14271), .Z(rd_data_7__N_2913[3])) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mux_3392_i4_3_lut.init = 16'hcaca;
    LUT4 ev_run_hold_s5_83__I_0_i71_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_70), .D(ev_run_hold_s5[70]), .Z(us_tx_next[70])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i71_3_lut_4_lut.init = 16'hbf40;
    LUT4 mic_acc_last_I_92_4_lut (.A(pll_clk_enable_589), .B(mic_acc_last_N_2673), 
         .C(n10989), .D(mic_acc_last), .Z(mic_acc_last_N_2669)) /* synthesis lut_function=(!(A ((C)+!B)+!A !(B ((D)+!C)+!B (C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(952[9] 972[12])
    defparam mic_acc_last_I_92_4_lut.init = 16'h5c0c;
    LUT4 sub_229_inv_0_i3_1_lut (.A(status_next_index[2]), .Z(status_next_bit_N_2770[2])) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam sub_229_inv_0_i3_1_lut.init = 16'h5555;
    LUT4 sub_229_inv_0_i4_1_lut (.A(status_next_index[3]), .Z(status_next_bit_N_2770[3])) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(418[49:80])
    defparam sub_229_inv_0_i4_1_lut.init = 16'h5555;
    LUT4 mux_3392_i5_3_lut (.A(n14280), .B(n14281), .C(n14271), .Z(rd_data_7__N_2913[4])) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mux_3392_i5_3_lut.init = 16'hcaca;
    LUT4 i1_3_lut_4_lut_adj_338 (.A(mic_run_state[0]), .B(mic_run_state[1]), 
         .C(mic_acc_busy), .D(mic_bc_valid), .Z(mic_acc_gate_6__N_2283)) /* synthesis lut_function=(!(A+((C+!(D))+!B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(263[37:60])
    defparam i1_3_lut_4_lut_adj_338.init = 16'h0400;
    LUT4 mux_3392_i6_3_lut (.A(n14282), .B(n14283), .C(n14271), .Z(rd_data_7__N_2913[5])) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mux_3392_i6_3_lut.init = 16'hcaca;
    LUT4 i1_4_lut_adj_339 (.A(spi_bit_count[0]), .B(n20452), .C(n24491), 
         .D(n25431), .Z(n17194)) /* synthesis lut_function=(((C+!(D))+!B)+!A) */ ;
    defparam i1_4_lut_adj_339.init = 16'hf7ff;
    LUT4 i1_3_lut_4_lut_adj_340 (.A(mic_phase[0]), .B(n109), .C(n22308), 
         .D(pcm_acc_next[9]), .Z(n5433)) /* synthesis lut_function=(!(A+!(B (C+(D))))) */ ;
    defparam i1_3_lut_4_lut_adj_340.init = 16'h4440;
    LUT4 mux_3392_i7_3_lut (.A(n14284), .B(n14285), .C(n14271), .Z(rd_data_7__N_2913[6])) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mux_3392_i7_3_lut.init = 16'hcaca;
    LUT4 i9727_4_lut (.A(ev_rd_data[66]), .B(ev_in_clear), .C(ev_ch_hi_8), 
         .D(ev_ch_lo_2), .Z(ev_wr_data[66])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9727_4_lut.init = 16'h1222;
    LUT4 mux_3392_i8_3_lut (.A(n14286), .B(n14287), .C(n14271), .Z(rd_data_7__N_2913[7])) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[41:53])
    defparam mux_3392_i8_3_lut.init = 16'hcaca;
    LUT4 i1_2_lut_3_lut_adj_341 (.A(n12102), .B(n4_adj_3334), .C(n12100), 
         .Z(n16460)) /* synthesis lut_function=(!(A (C)+!A (B (C)+!B !(C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(494[50:75])
    defparam i1_2_lut_3_lut_adj_341.init = 16'h1e1e;
    LUT4 n1032_bdd_2_lut (.A(n28564), .B(mic_ultrasonic), .Z(n28565)) /* synthesis lut_function=(A (B)) */ ;
    defparam n1032_bdd_2_lut.init = 16'h8888;
    PFUMX i16157 (.BLUT(n27873), .ALUT(n27874), .C0(status_bit_index[0]), 
          .Z(n27875));
    FD1P3JX mic_lo_n_i0 (.D(mic_lo_n_next[0]), .SP(pll_clk_enable_587), 
            .PD(n22167), .CK(pll_clk), .Q(mic_lo_n[0])) /* synthesis lse_init_val=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_lo_n_i0.GSR = "DISABLED";
    LUT4 ev_run_hold_s5_83__I_0_i31_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_30), .D(ev_run_hold_s5[30]), .Z(us_tx_next[30])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i31_3_lut_4_lut.init = 16'hbf40;
    LUT4 i9726_4_lut (.A(ev_rd_data[67]), .B(ev_in_clear), .C(ev_ch_hi_8), 
         .D(ev_ch_lo_3), .Z(ev_wr_data[67])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9726_4_lut.init = 16'h1222;
    LUT4 i2_3_lut_adj_342 (.A(n4_adj_3252), .B(spi_byte_count[0]), .C(fpga_cs_n_c), 
         .Z(n17128)) /* synthesis lut_function=(!((B+(C))+!A)) */ ;
    defparam i2_3_lut_adj_342.init = 16'h0202;
    LUT4 i9725_4_lut (.A(ev_rd_data[68]), .B(ev_in_clear), .C(ev_ch_hi_8), 
         .D(ev_ch_lo_4), .Z(ev_wr_data[68])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9725_4_lut.init = 16'h1222;
    LUT4 i9547_2_lut (.A(spi_byte_count[4]), .B(spi_byte_count[3]), .Z(n20467)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i9547_2_lut.init = 16'heeee;
    LUT4 i9805_2_lut (.A(mic_lo_n_next_6__N_648[1]), .B(n13_adj_3231), .Z(mic_lo_n_next[1])) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(230[33:79])
    defparam i9805_2_lut.init = 16'h8888;
    LUT4 i9724_4_lut (.A(ev_rd_data[69]), .B(ev_in_clear), .C(ev_ch_hi_8), 
         .D(ev_ch_lo_5), .Z(ev_wr_data[69])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9724_4_lut.init = 16'h1222;
    LUT4 ws2812_settle_1__bdd_4_lut (.A(ws2812_settle_3__N_1717), .B(ws2812_settle[3]), 
         .C(ws2812_settle[2]), .D(ws2812_settle[0]), .Z(n28562)) /* synthesis lut_function=(!(A+(B+(C+!(D))))) */ ;
    defparam ws2812_settle_1__bdd_4_lut.init = 16'h0100;
    LUT4 ev_run_hold_s5_83__I_0_i30_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_29), .D(ev_run_hold_s5[29]), .Z(us_tx_next[29])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i30_3_lut_4_lut.init = 16'hbf40;
    PFUMX i16155 (.BLUT(n27870), .ALUT(n27871), .C0(status_bit_index[0]), 
          .Z(n27872));
    LUT4 i3706_2_lut_3_lut (.A(n12102), .B(n4_adj_3334), .C(n12100), .Z(n8_adj_3340)) /* synthesis lut_function=(A+(B+(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(494[50:75])
    defparam i3706_2_lut_3_lut.init = 16'hfefe;
    LUT4 i1_2_lut_3_lut_4_lut_adj_343 (.A(ev_wrap), .B(ev_fall), .C(ev_ch_hi_10), 
         .D(ev_ch_lo_3), .Z(n4_adj_3250)) /* synthesis lut_function=(!(A+!(B (C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(766[26] 774[20])
    defparam i1_2_lut_3_lut_4_lut_adj_343.init = 16'h4000;
    LUT4 ev_run_hold_s5_83__I_0_i29_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_28), .D(ev_run_hold_s5[28]), .Z(us_tx_next[28])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i29_3_lut_4_lut.init = 16'hbf40;
    CCU2D sub_1025_add_2_3 (.A0(mic_gate_wait[1]), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_wait[2]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .CIN(n24422), .COUT(n24423), .S0(n6878), .S1(n6877));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(955[38:59])
    defparam sub_1025_add_2_3.INIT0 = 16'h5555;
    defparam sub_1025_add_2_3.INIT1 = 16'h5555;
    defparam sub_1025_add_2_3.INJECT1_0 = "NO";
    defparam sub_1025_add_2_3.INJECT1_1 = "NO";
    LUT4 i9723_4_lut (.A(ev_rd_data[70]), .B(ev_in_clear), .C(ev_ch_hi_8), 
         .D(ev_ch_lo_6), .Z(ev_wr_data[70])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9723_4_lut.init = 16'h1222;
    CCU2D sub_1025_add_2_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(mic_gate_wait[0]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .COUT(n24422), .S1(n6879));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(955[38:59])
    defparam sub_1025_add_2_1.INIT0 = 16'hF000;
    defparam sub_1025_add_2_1.INIT1 = 16'h5555;
    defparam sub_1025_add_2_1.INJECT1_0 = "NO";
    defparam sub_1025_add_2_1.INJECT1_1 = "NO";
    umh_mic_iq_ram mic_iq_ram (.pll_clk(pll_clk), .mic_ram_we(mic_ram_we), 
            .VCC_net(VCC_net), .GND_net(GND_net), .mic_ram_wr_addr({mic_ram_wr_addr}), 
            .mic_ram_rd_addr({mic_ram_rd_addr}), .mic_ram_wr_data({mic_ram_wr_data}), 
            .mic_ram_rd_data({mic_ram_rd_data})) /* synthesis syn_module_defined=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(334[20] 338[6])
    LUT4 n14320_bdd_3_lut_16361 (.A(n14320), .B(n14319), .C(status_bit_index[0]), 
         .Z(n28139)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam n14320_bdd_3_lut_16361.init = 16'hcaca;
    CCU2D sub_836_add_2_7 (.A0(pcm_wr_ptr[5]), .B0(pcm_rd_sync2[5]), .C0(GND_net), 
          .D0(GND_net), .A1(GND_net), .B1(GND_net), .C1(GND_net), .D1(GND_net), 
          .CIN(n24421), .S0(pcm_fifo_N_2617[5]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(858[25:52])
    defparam sub_836_add_2_7.INIT0 = 16'h5999;
    defparam sub_836_add_2_7.INIT1 = 16'h0000;
    defparam sub_836_add_2_7.INJECT1_0 = "NO";
    defparam sub_836_add_2_7.INJECT1_1 = "NO";
    LUT4 mic_acc_busy_N_2302_bdd_4_lut (.A(mic_cfg_width[3]), .B(mic_cfg_width[4]), 
         .C(mic_cfg_width[2]), .D(mic_cfg_width[6]), .Z(n27748)) /* synthesis lut_function=(!(A+(B+(C+(D))))) */ ;
    defparam mic_acc_busy_N_2302_bdd_4_lut.init = 16'h0001;
    LUT4 i3978_1_lut (.A(mic_acc_word[0]), .Z(mic_acc_word_2__N_2332[0])) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(990[13:17])
    defparam i3978_1_lut.init = 16'h5555;
    LUT4 i13320_2_lut (.A(mic_ram_rd_data[0]), .B(mic_acc_win[0]), .Z(mic_ram_wr_data_15__N_2316[0])) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;
    defparam i13320_2_lut.init = 16'h6666;
    LUT4 i9722_4_lut (.A(ev_rd_data[71]), .B(ev_in_clear), .C(ev_ch_hi_8), 
         .D(ev_ch_lo_7), .Z(ev_wr_data[71])) /* synthesis lut_function=(!(A (B+(C (D)))+!A (B+!(C (D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(327[33:79])
    defparam i9722_4_lut.init = 16'h1222;
    LUT4 ev_run_hold_s5_83__I_0_i28_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_27), .D(ev_run_hold_s5[27]), .Z(us_tx_next[27])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i28_3_lut_4_lut.init = 16'hbf40;
    LUT4 i14944_3_lut (.A(mic_warm_half[4]), .B(n10_adj_3311), .C(mic_warm_half[1]), 
         .Z(n24475)) /* synthesis lut_function=(!(A (B (C)))) */ ;
    defparam i14944_3_lut.init = 16'h7f7f;
    LUT4 ev_run_hold_s5_83__I_0_i27_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_26), .D(ev_run_hold_s5[26]), .Z(us_tx_next[26])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i27_3_lut_4_lut.init = 16'hbf40;
    LUT4 i4_4_lut_adj_344 (.A(mic_warm_half[3]), .B(mic_warm_half[7]), .C(mic_warm_half[0]), 
         .D(mic_warm_half[2]), .Z(n10_adj_3311)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam i4_4_lut_adj_344.init = 16'h8000;
    LUT4 i14552_3_lut_4_lut (.A(n10_adj_3287), .B(mic_cfg_count[5]), .C(mic_cfg_count[6]), 
         .D(mic_done_N_2657[6]), .Z(n25679)) /* synthesis lut_function=(!(A ((D)+!C)+!A !(B (C+!(D))+!B !((D)+!C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam i14552_3_lut_4_lut.init = 16'h40f4;
    CCU2D sub_836_add_2_5 (.A0(pcm_wr_ptr[3]), .B0(pcm_rd_sync2[3]), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_wr_ptr[4]), .B1(pcm_rd_sync2[4]), .C1(GND_net), 
          .D1(GND_net), .CIN(n24420), .COUT(n24421));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(858[25:52])
    defparam sub_836_add_2_5.INIT0 = 16'h5999;
    defparam sub_836_add_2_5.INIT1 = 16'h5999;
    defparam sub_836_add_2_5.INJECT1_0 = "NO";
    defparam sub_836_add_2_5.INJECT1_1 = "NO";
    LUT4 n27221_bdd_4_lut (.A(n27221), .B(\mic_win_q[2] [2]), .C(\mic_win_i[2] [2]), 
         .D(mic_acc_word[0]), .Z(n27224)) /* synthesis lut_function=(A (B+(D))+!A !((D)+!C)) */ ;
    defparam n27221_bdd_4_lut.init = 16'haad8;
    LUT4 i1_2_lut_adj_345 (.A(spi_byte_count[6]), .B(spi_byte_count[7]), 
         .Z(n25447)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i1_2_lut_adj_345.init = 16'heeee;
    CCU2D sub_836_add_2_3 (.A0(pcm_wr_ptr[1]), .B0(pcm_rd_sync2[1]), .C0(GND_net), 
          .D0(GND_net), .A1(pcm_wr_ptr[2]), .B1(pcm_rd_sync2[2]), .C1(GND_net), 
          .D1(GND_net), .CIN(n24419), .COUT(n24420));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(858[25:52])
    defparam sub_836_add_2_3.INIT0 = 16'h5999;
    defparam sub_836_add_2_3.INIT1 = 16'h5999;
    defparam sub_836_add_2_3.INJECT1_0 = "NO";
    defparam sub_836_add_2_3.INJECT1_1 = "NO";
    LUT4 mic_acc_word_2__bdd_4_lut_15793 (.A(mic_acc_word[2]), .B(\mic_win_i[3] [2]), 
         .C(\mic_win_q[3] [2]), .D(mic_acc_word[0]), .Z(n27221)) /* synthesis lut_function=(A (C+!(D))+!A (B (D))) */ ;
    defparam mic_acc_word_2__bdd_4_lut_15793.init = 16'he4aa;
    PFUMX i16152 (.BLUT(n27866), .ALUT(n27867), .C0(status_bit_index[0]), 
          .Z(n27868));
    LUT4 i3077_2_lut_3_lut (.A(ev_wrap), .B(ev_fall), .C(ev_fall_N_2693), 
         .Z(n13601)) /* synthesis lut_function=(!(A+!(B (C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(766[26] 774[20])
    defparam i3077_2_lut_3_lut.init = 16'h4040;
    LUT4 ev_run_hold_s5_83__I_0_i74_3_lut_4_lut (.A(wrap_s5), .B(running), 
         .C(us_tx_c_73), .D(ev_run_hold_s5[73]), .Z(us_tx_next[73])) /* synthesis lut_function=(A (D)+!A !(B (C (D)+!C !(D))+!B !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(1020[46:67])
    defparam ev_run_hold_s5_83__I_0_i74_3_lut_4_lut.init = 16'hbf40;
    umh_dual_clock_ram staging_ram (.\ev_sum[1] (ev_sum[1]), .staging_rd_page_N_2728(staging_rd_page_N_2728), 
            .ev_in_clear(ev_in_clear), .spi_channel_index({spi_channel_index}), 
            .staging_wr_page(staging_wr_page), .ev_ch({ev_ch}), .staging_rd_page(staging_rd_page), 
            .spi1_mosi_c_0(spi1_mosi_c_0), .\spi_rx_shift[0] (spi_rx_shift[0]), 
            .\spi_rx_shift[1] (spi_rx_shift[1]), .\spi_rx_shift[2] (spi_rx_shift[2]), 
            .\spi_rx_shift[3] (spi_rx_shift[3]), .\spi_rx_shift[4] (spi_rx_shift[4]), 
            .\spi_rx_shift[5] (spi_rx_shift[5]), .\spi_rx_shift[6] (spi_rx_shift[6]), 
            .\staging_q[0] (staging_q[0]), .\staging_q[3] (staging_q[3]), 
            .\staging_q[4] (staging_q[4]), .\staging_q[5] (staging_q[5]), 
            .\staging_q[6] (staging_q[6]), .\staging_q[7] (staging_q[7]), 
            .spi1_sck_c(spi1_sck_c), .spi_payload_byte(spi_payload_byte), 
            .VCC_net(VCC_net), .pll_clk(pll_clk), .GND_net(GND_net), .\ev_sum[2] (ev_sum[2]), 
            .n25725(n25725), .ev_fall_N_2693(ev_fall_N_2693), .n25221(n25221), 
            .\build_level[3] (build_level[3]), .build_mod(build_mod), .n15(n15), 
            .\event_level[3] (event_level[3]), .\build_level[2] (build_level[2]), 
            .\event_level[2] (event_level[2]), .\build_level[1] (build_level[1]), 
            .\event_level[1] (event_level[1]), .n25730(n25730), .n25209(n25209)) /* synthesis syn_module_defined=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(315[24] 319[6])
    PFUMX i16150 (.BLUT(n27863), .ALUT(n27864), .C0(n4_adj_3262), .Z(n27865));
    GSR GSR_INST (.GSR(fpga_cs_n_N_2472));
    LUT4 i1_2_lut_adj_346 (.A(mod_toggle_spi), .B(n31), .Z(mod_toggle_spi_N_2510)) /* synthesis lut_function=(A (B)+!A !(B)) */ ;
    defparam i1_2_lut_adj_346.init = 16'h9999;
    FD1P3JX mic_cfg_count_i0 (.D(mic_cfg_count_w_6__N_856[0]), .SP(pll_clk_enable_589), 
            .PD(n24733), .CK(pll_clk), .Q(mic_cfg_count[0])) /* synthesis lse_init_val=0 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(600[12] 1016[8])
    defparam mic_cfg_count_i0.GSR = "DISABLED";
    LUT4 m1_lut (.Z(n28580)) /* synthesis lut_function=1, syn_instantiated=1 */ ;
    defparam m1_lut.init = 16'hffff;
    
endmodule
//
// Verilog Description of module \umh_dual_clock_ram(ADDR_BITS=10) 
//

module \umh_dual_clock_ram(ADDR_BITS=10)  (n14251, spi1_sck_c, feed_wr_spi, 
            n14263, n14253, feed_q, pll_clk, rd_data_7__N_2913, n14249, 
            n68, spi1_mosi_c_0, \spi_rx_shift[0] , \spi_rx_shift[1] , 
            \spi_rx_shift[2] , \spi_rx_shift[3] , \spi_rx_shift[4] , \spi_rx_shift[5] , 
            \spi_rx_shift[6] , n14272, n14274, n14276, n14278, n14280, 
            n14282, n14284, n14286, feed_we, VCC_net, GND_net, n14267, 
            n14265, n14255, n14257, n14259, n14261) /* synthesis syn_module_defined=1 */ ;
    output n14251;
    input spi1_sck_c;
    input [9:0]feed_wr_spi;
    output n14263;
    output n14253;
    output [7:0]feed_q;
    input pll_clk;
    input [7:0]rd_data_7__N_2913;
    output n14249;
    input [9:0]n68;
    input spi1_mosi_c_0;
    input \spi_rx_shift[0] ;
    input \spi_rx_shift[1] ;
    input \spi_rx_shift[2] ;
    input \spi_rx_shift[3] ;
    input \spi_rx_shift[4] ;
    input \spi_rx_shift[5] ;
    input \spi_rx_shift[6] ;
    output n14272;
    output n14274;
    output n14276;
    output n14278;
    output n14280;
    output n14282;
    output n14284;
    output n14286;
    input feed_we;
    input VCC_net;
    input GND_net;
    output n14267;
    output n14265;
    output n14255;
    output n14257;
    output n14259;
    output n14261;
    
    wire spi1_sck_c /* synthesis SET_AS_NETWORK=spi1_sck_c, is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(76[24:32])
    wire pll_clk /* synthesis SET_AS_NETWORK=pll_clk, is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(98[10:17])
    
    FD1S3AX mem_3365 (.D(feed_wr_spi[1]), .CK(spi1_sck_c), .Q(n14251));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3365.GSR = "DISABLED";
    FD1S3AX mem_3377 (.D(feed_wr_spi[7]), .CK(spi1_sck_c), .Q(n14263));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3377.GSR = "DISABLED";
    FD1S3AX mem_3367 (.D(feed_wr_spi[2]), .CK(spi1_sck_c), .Q(n14253));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3367.GSR = "DISABLED";
    FD1S3AX rd_data_i0 (.D(rd_data_7__N_2913[0]), .CK(pll_clk), .Q(feed_q[0])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=42, LSE_RCOL=6, LSE_LLINE=375, LSE_RLINE=378 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[12:54])
    defparam rd_data_i0.GSR = "DISABLED";
    FD1S3AX mem_3363 (.D(feed_wr_spi[0]), .CK(spi1_sck_c), .Q(n14249));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3363.GSR = "DISABLED";
    DP8KC mem0 (.DIA0(spi1_mosi_c_0), .DIA1(\spi_rx_shift[0] ), .DIA2(\spi_rx_shift[1] ), 
          .DIA3(\spi_rx_shift[2] ), .DIA4(\spi_rx_shift[3] ), .DIA5(\spi_rx_shift[4] ), 
          .DIA6(\spi_rx_shift[5] ), .DIA7(\spi_rx_shift[6] ), .DIA8(GND_net), 
          .ADA0(VCC_net), .ADA1(GND_net), .ADA2(GND_net), .ADA3(feed_wr_spi[0]), 
          .ADA4(feed_wr_spi[1]), .ADA5(feed_wr_spi[2]), .ADA6(feed_wr_spi[3]), 
          .ADA7(feed_wr_spi[4]), .ADA8(feed_wr_spi[5]), .ADA9(feed_wr_spi[6]), 
          .ADA10(feed_wr_spi[7]), .ADA11(feed_wr_spi[8]), .ADA12(feed_wr_spi[9]), 
          .CEA(VCC_net), .OCEA(VCC_net), .CLKA(spi1_sck_c), .WEA(feed_we), 
          .CSA0(GND_net), .CSA1(GND_net), .CSA2(GND_net), .RSTA(GND_net), 
          .DIB0(GND_net), .DIB1(GND_net), .DIB2(GND_net), .DIB3(GND_net), 
          .DIB4(GND_net), .DIB5(GND_net), .DIB6(GND_net), .DIB7(GND_net), 
          .DIB8(GND_net), .ADB0(VCC_net), .ADB1(GND_net), .ADB2(GND_net), 
          .ADB3(n68[0]), .ADB4(n68[1]), .ADB5(n68[2]), .ADB6(n68[3]), 
          .ADB7(n68[4]), .ADB8(n68[5]), .ADB9(n68[6]), .ADB10(n68[7]), 
          .ADB11(n68[8]), .ADB12(n68[9]), .CEB(VCC_net), .OCEB(VCC_net), 
          .CLKB(pll_clk), .WEB(GND_net), .CSB0(GND_net), .CSB1(GND_net), 
          .CSB2(GND_net), .RSTB(GND_net), .DOB0(n14272), .DOB1(n14274), 
          .DOB2(n14276), .DOB3(n14278), .DOB4(n14280), .DOB5(n14282), 
          .DOB6(n14284), .DOB7(n14286));
    defparam mem0.DATA_WIDTH_A = 9;
    defparam mem0.DATA_WIDTH_B = 9;
    defparam mem0.REGMODE_A = "NOREG";
    defparam mem0.REGMODE_B = "NOREG";
    defparam mem0.CSDECODE_A = "0b000";
    defparam mem0.CSDECODE_B = "0b000";
    defparam mem0.WRITEMODE_A = "WRITETHROUGH";
    defparam mem0.WRITEMODE_B = "WRITETHROUGH";
    defparam mem0.GSR = "DISABLED";
    defparam mem0.RESETMODE = "SYNC";
    defparam mem0.ASYNC_RESET_RELEASE = "SYNC";
    defparam mem0.INIT_DATA = "STATIC";
    defparam mem0.INITVAL_00 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_01 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_02 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_03 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_04 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_05 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_06 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_07 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_08 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_09 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_10 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_11 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_12 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_13 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_14 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_15 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_16 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_17 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_18 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_19 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    FD1S3AX mem_3381 (.D(feed_wr_spi[9]), .CK(spi1_sck_c), .Q(n14267));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3381.GSR = "DISABLED";
    FD1S3AX mem_3379 (.D(feed_wr_spi[8]), .CK(spi1_sck_c), .Q(n14265));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3379.GSR = "DISABLED";
    FD1S3AX mem_3369 (.D(feed_wr_spi[3]), .CK(spi1_sck_c), .Q(n14255));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3369.GSR = "DISABLED";
    FD1S3AX mem_3371 (.D(feed_wr_spi[4]), .CK(spi1_sck_c), .Q(n14257));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3371.GSR = "DISABLED";
    FD1S3AX mem_3373 (.D(feed_wr_spi[5]), .CK(spi1_sck_c), .Q(n14259));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3373.GSR = "DISABLED";
    FD1S3AX mem_3375 (.D(feed_wr_spi[6]), .CK(spi1_sck_c), .Q(n14261));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(36[41:53])
    defparam mem_3375.GSR = "DISABLED";
    FD1S3AX rd_data_i1 (.D(rd_data_7__N_2913[1]), .CK(pll_clk), .Q(feed_q[1])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=42, LSE_RCOL=6, LSE_LLINE=375, LSE_RLINE=378 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[12:54])
    defparam rd_data_i1.GSR = "DISABLED";
    FD1S3AX rd_data_i2 (.D(rd_data_7__N_2913[2]), .CK(pll_clk), .Q(feed_q[2])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=42, LSE_RCOL=6, LSE_LLINE=375, LSE_RLINE=378 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[12:54])
    defparam rd_data_i2.GSR = "DISABLED";
    FD1S3AX rd_data_i3 (.D(rd_data_7__N_2913[3]), .CK(pll_clk), .Q(feed_q[3])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=42, LSE_RCOL=6, LSE_LLINE=375, LSE_RLINE=378 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[12:54])
    defparam rd_data_i3.GSR = "DISABLED";
    FD1S3AX rd_data_i4 (.D(rd_data_7__N_2913[4]), .CK(pll_clk), .Q(feed_q[4])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=42, LSE_RCOL=6, LSE_LLINE=375, LSE_RLINE=378 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[12:54])
    defparam rd_data_i4.GSR = "DISABLED";
    FD1S3AX rd_data_i5 (.D(rd_data_7__N_2913[5]), .CK(pll_clk), .Q(feed_q[5])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=42, LSE_RCOL=6, LSE_LLINE=375, LSE_RLINE=378 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[12:54])
    defparam rd_data_i5.GSR = "DISABLED";
    FD1S3AX rd_data_i6 (.D(rd_data_7__N_2913[6]), .CK(pll_clk), .Q(feed_q[6])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=42, LSE_RCOL=6, LSE_LLINE=375, LSE_RLINE=378 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[12:54])
    defparam rd_data_i6.GSR = "DISABLED";
    FD1S3AX rd_data_i7 (.D(rd_data_7__N_2913[7]), .CK(pll_clk), .Q(feed_q[7])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=42, LSE_RCOL=6, LSE_LLINE=375, LSE_RLINE=378 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(37[12:54])
    defparam rd_data_i7.GSR = "DISABLED";
    
endmodule
//
// Verilog Description of module umh_toggle_ram84
//

module umh_toggle_ram84 (pll_clk, ev_we, VCC_net, GND_net, rmw_slot, 
            event_rd_addr, active_bank_N_898, ev_wr_data, ev_rd_data) /* synthesis syn_module_defined=1 */ ;
    input pll_clk;
    input ev_we;
    input VCC_net;
    input GND_net;
    input [7:0]rmw_slot;
    input [8:0]event_rd_addr;
    input active_bank_N_898;
    input [83:0]ev_wr_data;
    output [83:0]ev_rd_data;
    
    wire pll_clk /* synthesis SET_AS_NETWORK=pll_clk, is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(98[10:17])
    
    PDPW8KC mem1 (.DI0(ev_wr_data[48]), .DI1(ev_wr_data[49]), .DI2(ev_wr_data[50]), 
            .DI3(ev_wr_data[51]), .DI4(ev_wr_data[52]), .DI5(ev_wr_data[53]), 
            .DI6(ev_wr_data[54]), .DI7(ev_wr_data[55]), .DI8(ev_wr_data[56]), 
            .DI9(ev_wr_data[57]), .DI10(ev_wr_data[58]), .DI11(ev_wr_data[59]), 
            .DI12(ev_wr_data[60]), .DI13(ev_wr_data[61]), .DI14(ev_wr_data[62]), 
            .DI15(ev_wr_data[63]), .DI16(ev_wr_data[64]), .DI17(ev_wr_data[65]), 
            .ADW0(rmw_slot[0]), .ADW1(rmw_slot[1]), .ADW2(rmw_slot[2]), 
            .ADW3(rmw_slot[3]), .ADW4(rmw_slot[4]), .ADW5(rmw_slot[5]), 
            .ADW6(rmw_slot[6]), .ADW7(rmw_slot[7]), .ADW8(active_bank_N_898), 
            .BE0(VCC_net), .BE1(VCC_net), .CEW(ev_we), .CLKW(pll_clk), 
            .CSW0(GND_net), .CSW1(GND_net), .CSW2(GND_net), .ADR0(GND_net), 
            .ADR1(GND_net), .ADR2(GND_net), .ADR3(GND_net), .ADR4(event_rd_addr[0]), 
            .ADR5(event_rd_addr[1]), .ADR6(event_rd_addr[2]), .ADR7(event_rd_addr[3]), 
            .ADR8(event_rd_addr[4]), .ADR9(event_rd_addr[5]), .ADR10(event_rd_addr[6]), 
            .ADR11(event_rd_addr[7]), .ADR12(event_rd_addr[8]), .CER(VCC_net), 
            .OCER(VCC_net), .CLKR(pll_clk), .CSR0(GND_net), .CSR1(GND_net), 
            .CSR2(GND_net), .RST(GND_net), .DO0(ev_rd_data[57]), .DO1(ev_rd_data[58]), 
            .DO2(ev_rd_data[59]), .DO3(ev_rd_data[60]), .DO4(ev_rd_data[61]), 
            .DO5(ev_rd_data[62]), .DO6(ev_rd_data[63]), .DO7(ev_rd_data[64]), 
            .DO8(ev_rd_data[65]), .DO9(ev_rd_data[48]), .DO10(ev_rd_data[49]), 
            .DO11(ev_rd_data[50]), .DO12(ev_rd_data[51]), .DO13(ev_rd_data[52]), 
            .DO14(ev_rd_data[53]), .DO15(ev_rd_data[54]), .DO16(ev_rd_data[55]), 
            .DO17(ev_rd_data[56]));
    defparam mem1.DATA_WIDTH_W = 18;
    defparam mem1.DATA_WIDTH_R = 18;
    defparam mem1.REGMODE = "NOREG";
    defparam mem1.CSDECODE_W = "0b000";
    defparam mem1.CSDECODE_R = "0b000";
    defparam mem1.GSR = "DISABLED";
    defparam mem1.RESETMODE = "SYNC";
    defparam mem1.ASYNC_RESET_RELEASE = "SYNC";
    defparam mem1.INIT_DATA = "STATIC";
    defparam mem1.INITVAL_00 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_01 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_02 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_03 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_04 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_05 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_06 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_07 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_08 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_09 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_0A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_0B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_0C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_0D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_0E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_0F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_10 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_11 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_12 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_13 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_14 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_15 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_16 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_17 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_18 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_19 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_1A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_1B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_1C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_1D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_1E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem1.INITVAL_1F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    PDPW8KC mem2 (.DI0(ev_wr_data[30]), .DI1(ev_wr_data[31]), .DI2(ev_wr_data[32]), 
            .DI3(ev_wr_data[33]), .DI4(ev_wr_data[34]), .DI5(ev_wr_data[35]), 
            .DI6(ev_wr_data[36]), .DI7(ev_wr_data[37]), .DI8(ev_wr_data[38]), 
            .DI9(ev_wr_data[39]), .DI10(ev_wr_data[40]), .DI11(ev_wr_data[41]), 
            .DI12(ev_wr_data[42]), .DI13(ev_wr_data[43]), .DI14(ev_wr_data[44]), 
            .DI15(ev_wr_data[45]), .DI16(ev_wr_data[46]), .DI17(ev_wr_data[47]), 
            .ADW0(rmw_slot[0]), .ADW1(rmw_slot[1]), .ADW2(rmw_slot[2]), 
            .ADW3(rmw_slot[3]), .ADW4(rmw_slot[4]), .ADW5(rmw_slot[5]), 
            .ADW6(rmw_slot[6]), .ADW7(rmw_slot[7]), .ADW8(active_bank_N_898), 
            .BE0(VCC_net), .BE1(VCC_net), .CEW(ev_we), .CLKW(pll_clk), 
            .CSW0(GND_net), .CSW1(GND_net), .CSW2(GND_net), .ADR0(GND_net), 
            .ADR1(GND_net), .ADR2(GND_net), .ADR3(GND_net), .ADR4(event_rd_addr[0]), 
            .ADR5(event_rd_addr[1]), .ADR6(event_rd_addr[2]), .ADR7(event_rd_addr[3]), 
            .ADR8(event_rd_addr[4]), .ADR9(event_rd_addr[5]), .ADR10(event_rd_addr[6]), 
            .ADR11(event_rd_addr[7]), .ADR12(event_rd_addr[8]), .CER(VCC_net), 
            .OCER(VCC_net), .CLKR(pll_clk), .CSR0(GND_net), .CSR1(GND_net), 
            .CSR2(GND_net), .RST(GND_net), .DO0(ev_rd_data[39]), .DO1(ev_rd_data[40]), 
            .DO2(ev_rd_data[41]), .DO3(ev_rd_data[42]), .DO4(ev_rd_data[43]), 
            .DO5(ev_rd_data[44]), .DO6(ev_rd_data[45]), .DO7(ev_rd_data[46]), 
            .DO8(ev_rd_data[47]), .DO9(ev_rd_data[30]), .DO10(ev_rd_data[31]), 
            .DO11(ev_rd_data[32]), .DO12(ev_rd_data[33]), .DO13(ev_rd_data[34]), 
            .DO14(ev_rd_data[35]), .DO15(ev_rd_data[36]), .DO16(ev_rd_data[37]), 
            .DO17(ev_rd_data[38]));
    defparam mem2.DATA_WIDTH_W = 18;
    defparam mem2.DATA_WIDTH_R = 18;
    defparam mem2.REGMODE = "NOREG";
    defparam mem2.CSDECODE_W = "0b000";
    defparam mem2.CSDECODE_R = "0b000";
    defparam mem2.GSR = "DISABLED";
    defparam mem2.RESETMODE = "SYNC";
    defparam mem2.ASYNC_RESET_RELEASE = "SYNC";
    defparam mem2.INIT_DATA = "STATIC";
    defparam mem2.INITVAL_00 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_01 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_02 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_03 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_04 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_05 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_06 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_07 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_08 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_09 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_0A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_0B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_0C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_0D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_0E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_0F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_10 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_11 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_12 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_13 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_14 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_15 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_16 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_17 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_18 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_19 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_1A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_1B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_1C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_1D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_1E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem2.INITVAL_1F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    PDPW8KC mem0 (.DI0(ev_wr_data[66]), .DI1(ev_wr_data[67]), .DI2(ev_wr_data[68]), 
            .DI3(ev_wr_data[69]), .DI4(ev_wr_data[70]), .DI5(ev_wr_data[71]), 
            .DI6(ev_wr_data[72]), .DI7(ev_wr_data[73]), .DI8(ev_wr_data[74]), 
            .DI9(ev_wr_data[75]), .DI10(ev_wr_data[76]), .DI11(ev_wr_data[77]), 
            .DI12(ev_wr_data[78]), .DI13(ev_wr_data[79]), .DI14(ev_wr_data[80]), 
            .DI15(ev_wr_data[81]), .DI16(ev_wr_data[82]), .DI17(ev_wr_data[83]), 
            .ADW0(rmw_slot[0]), .ADW1(rmw_slot[1]), .ADW2(rmw_slot[2]), 
            .ADW3(rmw_slot[3]), .ADW4(rmw_slot[4]), .ADW5(rmw_slot[5]), 
            .ADW6(rmw_slot[6]), .ADW7(rmw_slot[7]), .ADW8(active_bank_N_898), 
            .BE0(VCC_net), .BE1(VCC_net), .CEW(ev_we), .CLKW(pll_clk), 
            .CSW0(GND_net), .CSW1(GND_net), .CSW2(GND_net), .ADR0(GND_net), 
            .ADR1(GND_net), .ADR2(GND_net), .ADR3(GND_net), .ADR4(event_rd_addr[0]), 
            .ADR5(event_rd_addr[1]), .ADR6(event_rd_addr[2]), .ADR7(event_rd_addr[3]), 
            .ADR8(event_rd_addr[4]), .ADR9(event_rd_addr[5]), .ADR10(event_rd_addr[6]), 
            .ADR11(event_rd_addr[7]), .ADR12(event_rd_addr[8]), .CER(VCC_net), 
            .OCER(VCC_net), .CLKR(pll_clk), .CSR0(GND_net), .CSR1(GND_net), 
            .CSR2(GND_net), .RST(GND_net), .DO0(ev_rd_data[75]), .DO1(ev_rd_data[76]), 
            .DO2(ev_rd_data[77]), .DO3(ev_rd_data[78]), .DO4(ev_rd_data[79]), 
            .DO5(ev_rd_data[80]), .DO6(ev_rd_data[81]), .DO7(ev_rd_data[82]), 
            .DO8(ev_rd_data[83]), .DO9(ev_rd_data[66]), .DO10(ev_rd_data[67]), 
            .DO11(ev_rd_data[68]), .DO12(ev_rd_data[69]), .DO13(ev_rd_data[70]), 
            .DO14(ev_rd_data[71]), .DO15(ev_rd_data[72]), .DO16(ev_rd_data[73]), 
            .DO17(ev_rd_data[74]));
    defparam mem0.DATA_WIDTH_W = 18;
    defparam mem0.DATA_WIDTH_R = 18;
    defparam mem0.REGMODE = "NOREG";
    defparam mem0.CSDECODE_W = "0b000";
    defparam mem0.CSDECODE_R = "0b000";
    defparam mem0.GSR = "DISABLED";
    defparam mem0.RESETMODE = "SYNC";
    defparam mem0.ASYNC_RESET_RELEASE = "SYNC";
    defparam mem0.INIT_DATA = "STATIC";
    defparam mem0.INITVAL_00 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_01 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_02 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_03 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_04 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_05 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_06 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_07 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_08 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_09 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_10 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_11 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_12 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_13 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_14 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_15 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_16 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_17 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_18 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_19 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    PDPW8KC mem4 (.DI0(ev_wr_data[0]), .DI1(ev_wr_data[1]), .DI2(ev_wr_data[2]), 
            .DI3(ev_wr_data[3]), .DI4(ev_wr_data[4]), .DI5(ev_wr_data[5]), 
            .DI6(ev_wr_data[6]), .DI7(ev_wr_data[7]), .DI8(ev_wr_data[8]), 
            .DI9(ev_wr_data[9]), .DI10(ev_wr_data[10]), .DI11(ev_wr_data[11]), 
            .DI12(GND_net), .DI13(GND_net), .DI14(GND_net), .DI15(GND_net), 
            .DI16(GND_net), .DI17(GND_net), .ADW0(rmw_slot[0]), .ADW1(rmw_slot[1]), 
            .ADW2(rmw_slot[2]), .ADW3(rmw_slot[3]), .ADW4(rmw_slot[4]), 
            .ADW5(rmw_slot[5]), .ADW6(rmw_slot[6]), .ADW7(rmw_slot[7]), 
            .ADW8(active_bank_N_898), .BE0(VCC_net), .BE1(VCC_net), .CEW(ev_we), 
            .CLKW(pll_clk), .CSW0(GND_net), .CSW1(GND_net), .CSW2(GND_net), 
            .ADR0(GND_net), .ADR1(GND_net), .ADR2(GND_net), .ADR3(GND_net), 
            .ADR4(event_rd_addr[0]), .ADR5(event_rd_addr[1]), .ADR6(event_rd_addr[2]), 
            .ADR7(event_rd_addr[3]), .ADR8(event_rd_addr[4]), .ADR9(event_rd_addr[5]), 
            .ADR10(event_rd_addr[6]), .ADR11(event_rd_addr[7]), .ADR12(event_rd_addr[8]), 
            .CER(VCC_net), .OCER(VCC_net), .CLKR(pll_clk), .CSR0(GND_net), 
            .CSR1(GND_net), .CSR2(GND_net), .RST(GND_net), .DO0(ev_rd_data[9]), 
            .DO1(ev_rd_data[10]), .DO2(ev_rd_data[11]), .DO9(ev_rd_data[0]), 
            .DO10(ev_rd_data[1]), .DO11(ev_rd_data[2]), .DO12(ev_rd_data[3]), 
            .DO13(ev_rd_data[4]), .DO14(ev_rd_data[5]), .DO15(ev_rd_data[6]), 
            .DO16(ev_rd_data[7]), .DO17(ev_rd_data[8]));
    defparam mem4.DATA_WIDTH_W = 18;
    defparam mem4.DATA_WIDTH_R = 18;
    defparam mem4.REGMODE = "NOREG";
    defparam mem4.CSDECODE_W = "0b000";
    defparam mem4.CSDECODE_R = "0b000";
    defparam mem4.GSR = "DISABLED";
    defparam mem4.RESETMODE = "SYNC";
    defparam mem4.ASYNC_RESET_RELEASE = "SYNC";
    defparam mem4.INIT_DATA = "STATIC";
    defparam mem4.INITVAL_00 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_01 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_02 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_03 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_04 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_05 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_06 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_07 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_08 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_09 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_0A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_0B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_0C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_0D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_0E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_0F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_10 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_11 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_12 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_13 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_14 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_15 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_16 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_17 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_18 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_19 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_1A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_1B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_1C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_1D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_1E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem4.INITVAL_1F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    PDPW8KC mem3 (.DI0(ev_wr_data[12]), .DI1(ev_wr_data[13]), .DI2(ev_wr_data[14]), 
            .DI3(ev_wr_data[15]), .DI4(ev_wr_data[16]), .DI5(ev_wr_data[17]), 
            .DI6(ev_wr_data[18]), .DI7(ev_wr_data[19]), .DI8(ev_wr_data[20]), 
            .DI9(ev_wr_data[21]), .DI10(ev_wr_data[22]), .DI11(ev_wr_data[23]), 
            .DI12(ev_wr_data[24]), .DI13(ev_wr_data[25]), .DI14(ev_wr_data[26]), 
            .DI15(ev_wr_data[27]), .DI16(ev_wr_data[28]), .DI17(ev_wr_data[29]), 
            .ADW0(rmw_slot[0]), .ADW1(rmw_slot[1]), .ADW2(rmw_slot[2]), 
            .ADW3(rmw_slot[3]), .ADW4(rmw_slot[4]), .ADW5(rmw_slot[5]), 
            .ADW6(rmw_slot[6]), .ADW7(rmw_slot[7]), .ADW8(active_bank_N_898), 
            .BE0(VCC_net), .BE1(VCC_net), .CEW(ev_we), .CLKW(pll_clk), 
            .CSW0(GND_net), .CSW1(GND_net), .CSW2(GND_net), .ADR0(GND_net), 
            .ADR1(GND_net), .ADR2(GND_net), .ADR3(GND_net), .ADR4(event_rd_addr[0]), 
            .ADR5(event_rd_addr[1]), .ADR6(event_rd_addr[2]), .ADR7(event_rd_addr[3]), 
            .ADR8(event_rd_addr[4]), .ADR9(event_rd_addr[5]), .ADR10(event_rd_addr[6]), 
            .ADR11(event_rd_addr[7]), .ADR12(event_rd_addr[8]), .CER(VCC_net), 
            .OCER(VCC_net), .CLKR(pll_clk), .CSR0(GND_net), .CSR1(GND_net), 
            .CSR2(GND_net), .RST(GND_net), .DO0(ev_rd_data[21]), .DO1(ev_rd_data[22]), 
            .DO2(ev_rd_data[23]), .DO3(ev_rd_data[24]), .DO4(ev_rd_data[25]), 
            .DO5(ev_rd_data[26]), .DO6(ev_rd_data[27]), .DO7(ev_rd_data[28]), 
            .DO8(ev_rd_data[29]), .DO9(ev_rd_data[12]), .DO10(ev_rd_data[13]), 
            .DO11(ev_rd_data[14]), .DO12(ev_rd_data[15]), .DO13(ev_rd_data[16]), 
            .DO14(ev_rd_data[17]), .DO15(ev_rd_data[18]), .DO16(ev_rd_data[19]), 
            .DO17(ev_rd_data[20]));
    defparam mem3.DATA_WIDTH_W = 18;
    defparam mem3.DATA_WIDTH_R = 18;
    defparam mem3.REGMODE = "NOREG";
    defparam mem3.CSDECODE_W = "0b000";
    defparam mem3.CSDECODE_R = "0b000";
    defparam mem3.GSR = "DISABLED";
    defparam mem3.RESETMODE = "SYNC";
    defparam mem3.ASYNC_RESET_RELEASE = "SYNC";
    defparam mem3.INIT_DATA = "STATIC";
    defparam mem3.INITVAL_00 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_01 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_02 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_03 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_04 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_05 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_06 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_07 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_08 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_09 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_0A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_0B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_0C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_0D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_0E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_0F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_10 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_11 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_12 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_13 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_14 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_15 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_16 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_17 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_18 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_19 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_1A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_1B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_1C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_1D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_1E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem3.INITVAL_1F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    
endmodule
//
// Verilog Description of module TSALL
// module not written out since it is a black-box. 
//

//
// Verilog Description of module spi_mic_stream
//

module spi_mic_stream (sck_N_3068, spi_mic_cs_n_c, mic_latest, spi_mic_miso_c, 
            n28579, n28580) /* synthesis syn_module_defined=1 */ ;
    input sck_N_3068;
    input spi_mic_cs_n_c;
    input [63:0]mic_latest;
    output spi_mic_miso_c;
    input n28579;
    input n28580;
    
    wire sck_N_3068 /* synthesis is_inv_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(10[12:16])
    
    wire n25633, n25634, n15011;
    wire [23:0]record;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(14[13:19])
    
    wire n25636, n25637, n28232;
    wire [4:0]bit_index;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(12[11:20])
    
    wire n28233, n25684, n25685, n25657, n28231, n25690, n25691, 
        n28229, n28230, n25654, n28228;
    wire [4:0]miso_N_3214;
    
    wire n28077, n28078;
    wire [23:0]mic3;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(10[30:34])
    wire [23:0]mic2;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(10[24:28])
    
    wire n15013, n25661, n25693, n25694, n25642, n25643, n20121;
    wire [15:0]n10288;
    
    wire sck_N_3068_enable_4;
    wire [23:0]mic0;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(10[12:16])
    wire [23:0]mic1;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(10[18:22])
    
    wire n25700, mic0_23__N_3200, n25699, n25697, n25696, n43;
    wire [15:0]n33;
    
    wire sck_N_3068_enable_3, n25639, n28076, n25702, n25703, n25652, 
        n25651, n25648, n25649, n28234, n25645, n25772, n25311, 
        n25546, n26682, n37, n41, n28080, n28081, n25660, n25259, 
        n28079;
    wire [4:0]n32;
    
    wire n25089, n25752, n25681, n25682, n25683, n25687, n25688, 
        n25689, n28082, n6;
    
    PFUMX i14508 (.BLUT(n25633), .ALUT(n25634), .C0(n15011), .Z(record[8]));
    PFUMX i14511 (.BLUT(n25636), .ALUT(n25637), .C0(n15011), .Z(record[7]));
    L6MUX21 i16382 (.D0(record[3]), .D1(n28232), .SD(bit_index[1]), .Z(n28233));
    PFUMX i14559 (.BLUT(n25684), .ALUT(n25685), .C0(n15011), .Z(record[9]));
    PFUMX i16380 (.BLUT(n25657), .ALUT(n28231), .C0(n15011), .Z(n28232));
    PFUMX i14565 (.BLUT(n25690), .ALUT(n25691), .C0(n15011), .Z(record[15]));
    L6MUX21 i16378 (.D0(n28229), .D1(record[0]), .SD(bit_index[1]), .Z(n28230));
    PFUMX i16376 (.BLUT(n25654), .ALUT(n28228), .C0(n15011), .Z(n28229));
    FD1S3DX bit_index_3134__i0 (.D(miso_N_3214[0]), .CK(sck_N_3068), .CD(spi_mic_cs_n_c), 
            .Q(bit_index[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam bit_index_3134__i0.GSR = "DISABLED";
    L6MUX21 i16288 (.D0(n28077), .D1(record[4]), .SD(bit_index[1]), .Z(n28078));
    LUT4 i14534_3_lut (.A(mic3[0]), .B(mic2[0]), .C(n15013), .Z(n25661)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14534_3_lut.init = 16'hcaca;
    PFUMX i14568 (.BLUT(n25693), .ALUT(n25694), .C0(n15011), .Z(record[14]));
    PFUMX i14517 (.BLUT(n25642), .ALUT(n25643), .C0(n15011), .Z(record[10]));
    LUT4 i4806_2_lut (.A(n20121), .B(n10288[2]), .Z(sck_N_3068_enable_4)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(33[55:74])
    defparam i4806_2_lut.init = 16'h4444;
    LUT4 i14527_3_lut (.A(mic0[2]), .B(mic1[2]), .C(n15013), .Z(n25654)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14527_3_lut.init = 16'hcaca;
    LUT4 i14573_3_lut (.A(mic3[12]), .B(mic2[12]), .C(n15013), .Z(n25700)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14573_3_lut.init = 16'hcaca;
    FD1P3DX mic1__i1 (.D(mic_latest[32]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[0])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i1.GSR = "DISABLED";
    LUT4 i14572_3_lut (.A(mic0[12]), .B(mic1[12]), .C(n15013), .Z(n25699)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14572_3_lut.init = 16'hcaca;
    LUT4 i14570_3_lut (.A(mic3[13]), .B(mic2[13]), .C(n15013), .Z(n25697)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14570_3_lut.init = 16'hcaca;
    FD1P3DX mic2__i1 (.D(mic_latest[16]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[0])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i1.GSR = "DISABLED";
    PFUMX i14571 (.BLUT(n25696), .ALUT(n25697), .C0(n15011), .Z(record[13]));
    FD1P3DX mic3__i1 (.D(mic_latest[0]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[0])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i1.GSR = "DISABLED";
    LUT4 i2_3_lut (.A(spi_mic_cs_n_c), .B(mic0_23__N_3200), .C(n43), .Z(spi_mic_miso_c)) /* synthesis lut_function=(!(A+(B+!(C)))) */ ;
    defparam i2_3_lut.init = 16'h1010;
    FD1P3DX mic0__i1 (.D(mic_latest[48]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[0])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i1.GSR = "DISABLED";
    FD1P3BX record_index_FSM__i0 (.D(n28579), .SP(sck_N_3068_enable_3), 
            .CK(sck_N_3068), .PD(spi_mic_cs_n_c), .Q(n33[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(33[55:74])
    defparam record_index_FSM__i0.GSR = "DISABLED";
    PFUMX i14574 (.BLUT(n25699), .ALUT(n25700), .C0(n15011), .Z(record[12]));
    LUT4 i14510_3_lut (.A(mic3[7]), .B(mic2[7]), .C(n15013), .Z(n25637)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14510_3_lut.init = 16'hcaca;
    LUT4 i4065_3_lut (.A(n33[0]), .B(n33[1]), .C(n10288[2]), .Z(n15013)) /* synthesis lut_function=(!(A+!(B+(C)))) */ ;
    defparam i4065_3_lut.init = 16'h5454;
    LUT4 i14569_3_lut (.A(mic0[13]), .B(mic1[13]), .C(n15013), .Z(n25696)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14569_3_lut.init = 16'hcaca;
    PFUMX i16286 (.BLUT(n25639), .ALUT(n28076), .C0(n15011), .Z(n28077));
    PFUMX i14577 (.BLUT(n25702), .ALUT(n25703), .C0(n15011), .Z(record[11]));
    LUT4 i14525_3_lut (.A(mic3[3]), .B(mic2[3]), .C(n15013), .Z(n25652)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14525_3_lut.init = 16'hcaca;
    LUT4 i14524_3_lut (.A(mic0[3]), .B(mic1[3]), .C(n15013), .Z(n25651)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14524_3_lut.init = 16'hcaca;
    PFUMX i14523 (.BLUT(n25648), .ALUT(n25649), .C0(n15011), .Z(record[4]));
    PFUMX i14526 (.BLUT(n25651), .ALUT(n25652), .C0(n15011), .Z(record[3]));
    LUT4 n28233_bdd_3_lut (.A(n28233), .B(n28230), .C(bit_index[0]), .Z(n28234)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam n28233_bdd_3_lut.init = 16'hcaca;
    LUT4 i14516_3_lut (.A(mic3[10]), .B(mic2[10]), .C(n15013), .Z(n25643)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14516_3_lut.init = 16'hcaca;
    LUT4 i5_1_lut (.A(bit_index[0]), .Z(miso_N_3214[0])) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam i5_1_lut.init = 16'h5555;
    LUT4 i14522_3_lut (.A(mic3[4]), .B(mic2[4]), .C(n15013), .Z(n25649)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14522_3_lut.init = 16'hcaca;
    LUT4 i14521_3_lut (.A(mic0[4]), .B(mic1[4]), .C(n15013), .Z(n25648)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14521_3_lut.init = 16'hcaca;
    LUT4 i14530_3_lut (.A(mic0[1]), .B(mic1[1]), .C(n15013), .Z(n25657)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14530_3_lut.init = 16'hcaca;
    LUT4 i14518_3_lut (.A(mic0[5]), .B(mic1[5]), .C(n15013), .Z(n25645)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14518_3_lut.init = 16'hcaca;
    LUT4 i14735_4_lut (.A(mic3[17]), .B(bit_index[0]), .C(n15011), .D(n15013), 
         .Z(n25772)) /* synthesis lut_function=(!((B (C (D)+!C !(D))+!B !(C))+!A)) */ ;
    defparam i14735_4_lut.init = 16'h28a0;
    LUT4 i15_2_lut (.A(bit_index[0]), .B(bit_index[1]), .Z(n25311)) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam i15_2_lut.init = 16'h6666;
    LUT4 i14422_2_lut (.A(bit_index[0]), .B(bit_index[1]), .Z(n25546)) /* synthesis lut_function=(A (B)) */ ;
    defparam i14422_2_lut.init = 16'h8888;
    LUT4 i14576_3_lut (.A(mic3[11]), .B(mic2[11]), .C(n15013), .Z(n25703)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14576_3_lut.init = 16'hcaca;
    LUT4 i14575_3_lut (.A(mic0[11]), .B(mic1[11]), .C(n15013), .Z(n25702)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14575_3_lut.init = 16'hcaca;
    LUT4 i14509_3_lut (.A(mic0[7]), .B(mic1[7]), .C(n15013), .Z(n25636)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14509_3_lut.init = 16'hcaca;
    LUT4 i56_4_lut (.A(n25772), .B(n26682), .C(bit_index[4]), .D(n37), 
         .Z(n41)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;
    defparam i56_4_lut.init = 16'hcac0;
    LUT4 mic2_6__bdd_3_lut_16424 (.A(mic2[6]), .B(mic3[6]), .C(n15013), 
         .Z(n28076)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam mic2_6__bdd_3_lut_16424.init = 16'hacac;
    LUT4 i14515_3_lut (.A(mic0[10]), .B(mic1[10]), .C(n15013), .Z(n25642)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14515_3_lut.init = 16'hcaca;
    L6MUX21 i16292 (.D0(record[7]), .D1(n28080), .SD(bit_index[1]), .Z(n28081));
    LUT4 i14533_3_lut (.A(mic0[0]), .B(mic1[0]), .C(n15013), .Z(n25660)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14533_3_lut.init = 16'hcaca;
    LUT4 i14695_2_lut_3_lut (.A(bit_index[0]), .B(bit_index[1]), .C(bit_index[2]), 
         .Z(n25259)) /* synthesis lut_function=(!(A (B (C)+!B !(C))+!A !(C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam i14695_2_lut_3_lut.init = 16'h7878;
    LUT4 i14567_3_lut (.A(mic3[14]), .B(mic2[14]), .C(n15013), .Z(n25694)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14567_3_lut.init = 16'hcaca;
    LUT4 i14566_3_lut (.A(mic0[14]), .B(mic1[14]), .C(n15013), .Z(n25693)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14566_3_lut.init = 16'hcaca;
    PFUMX i16290 (.BLUT(n25645), .ALUT(n28079), .C0(n15011), .Z(n28080));
    LUT4 i14512_3_lut (.A(mic0[6]), .B(mic1[6]), .C(n15013), .Z(n25639)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14512_3_lut.init = 16'hcaca;
    FD1S3DX bit_index_3134__i1 (.D(n25311), .CK(sck_N_3068), .CD(spi_mic_cs_n_c), 
            .Q(bit_index[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam bit_index_3134__i1.GSR = "DISABLED";
    FD1S3DX bit_index_3134__i2 (.D(n25259), .CK(sck_N_3068), .CD(spi_mic_cs_n_c), 
            .Q(bit_index[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam bit_index_3134__i2.GSR = "DISABLED";
    FD1S3DX bit_index_3134__i3 (.D(n32[3]), .CK(sck_N_3068), .CD(spi_mic_cs_n_c), 
            .Q(bit_index[3]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam bit_index_3134__i3.GSR = "DISABLED";
    FD1S3DX bit_index_3134__i4 (.D(n25089), .CK(sck_N_3068), .CD(spi_mic_cs_n_c), 
            .Q(bit_index[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam bit_index_3134__i4.GSR = "DISABLED";
    LUT4 i14507_3_lut (.A(mic3[8]), .B(mic2[8]), .C(n15013), .Z(n25634)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14507_3_lut.init = 16'hcaca;
    LUT4 i2_3_lut_4_lut (.A(bit_index[3]), .B(bit_index[4]), .C(n37), 
         .D(bit_index[0]), .Z(n20121)) /* synthesis lut_function=(A+!(B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam i2_3_lut_4_lut.init = 16'hbfff;
    LUT4 i15008_2_lut (.A(n33[0]), .B(n33[1]), .Z(n15011)) /* synthesis lut_function=(!(A+(B))) */ ;
    defparam i15008_2_lut.init = 16'h1111;
    FD1P3DX mic1__i2 (.D(mic_latest[33]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[1])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i2.GSR = "DISABLED";
    FD1P3DX mic1__i3 (.D(mic_latest[34]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[2])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i3.GSR = "DISABLED";
    FD1P3DX mic1__i4 (.D(mic_latest[35]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[3])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i4.GSR = "DISABLED";
    FD1P3DX mic1__i5 (.D(mic_latest[36]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[4])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i5.GSR = "DISABLED";
    FD1P3DX mic1__i6 (.D(mic_latest[37]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[5])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i6.GSR = "DISABLED";
    FD1P3DX mic1__i7 (.D(mic_latest[38]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[6])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i7.GSR = "DISABLED";
    FD1P3DX mic1__i8 (.D(mic_latest[39]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[7])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i8.GSR = "DISABLED";
    FD1P3DX mic1__i9 (.D(mic_latest[40]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[8])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i9.GSR = "DISABLED";
    FD1P3DX mic1__i10 (.D(mic_latest[41]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[9])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i10.GSR = "DISABLED";
    FD1P3DX mic1__i11 (.D(mic_latest[42]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[10])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i11.GSR = "DISABLED";
    FD1P3DX mic1__i12 (.D(mic_latest[43]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[11])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i12.GSR = "DISABLED";
    FD1P3DX mic1__i13 (.D(mic_latest[44]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[12])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i13.GSR = "DISABLED";
    FD1P3DX mic1__i14 (.D(mic_latest[45]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[13])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i14.GSR = "DISABLED";
    FD1P3DX mic1__i15 (.D(mic_latest[46]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[14])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i15.GSR = "DISABLED";
    FD1P3DX mic1__i16 (.D(mic_latest[47]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic1[15])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic1__i16.GSR = "DISABLED";
    FD1P3DX mic2__i2 (.D(mic_latest[17]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[1])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i2.GSR = "DISABLED";
    FD1P3DX mic2__i3 (.D(mic_latest[18]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[2])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i3.GSR = "DISABLED";
    FD1P3DX mic2__i4 (.D(mic_latest[19]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[3])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i4.GSR = "DISABLED";
    FD1P3DX mic2__i5 (.D(mic_latest[20]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[4])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i5.GSR = "DISABLED";
    FD1P3DX mic2__i6 (.D(mic_latest[21]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[5])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i6.GSR = "DISABLED";
    FD1P3DX mic2__i7 (.D(mic_latest[22]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[6])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i7.GSR = "DISABLED";
    FD1P3DX mic2__i8 (.D(mic_latest[23]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[7])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i8.GSR = "DISABLED";
    FD1P3DX mic2__i9 (.D(mic_latest[24]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[8])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i9.GSR = "DISABLED";
    FD1P3DX mic2__i10 (.D(mic_latest[25]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[9])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i10.GSR = "DISABLED";
    FD1P3DX mic2__i11 (.D(mic_latest[26]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[10])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i11.GSR = "DISABLED";
    FD1P3DX mic2__i12 (.D(mic_latest[27]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[11])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i12.GSR = "DISABLED";
    FD1P3DX mic2__i13 (.D(mic_latest[28]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[12])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i13.GSR = "DISABLED";
    FD1P3DX mic2__i14 (.D(mic_latest[29]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[13])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i14.GSR = "DISABLED";
    FD1P3DX mic2__i15 (.D(mic_latest[30]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[14])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i15.GSR = "DISABLED";
    FD1P3DX mic2__i16 (.D(mic_latest[31]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic2[15])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic2__i16.GSR = "DISABLED";
    FD1P3DX mic3__i2 (.D(mic_latest[1]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[1])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i2.GSR = "DISABLED";
    FD1P3DX mic3__i3 (.D(mic_latest[2]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[2])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i3.GSR = "DISABLED";
    FD1P3DX mic3__i4 (.D(mic_latest[3]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[3])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i4.GSR = "DISABLED";
    FD1P3DX mic3__i5 (.D(mic_latest[4]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[4])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i5.GSR = "DISABLED";
    FD1P3DX mic3__i6 (.D(mic_latest[5]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[5])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i6.GSR = "DISABLED";
    FD1P3DX mic3__i7 (.D(mic_latest[6]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[6])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i7.GSR = "DISABLED";
    FD1P3DX mic3__i8 (.D(mic_latest[7]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[7])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i8.GSR = "DISABLED";
    FD1P3DX mic3__i9 (.D(mic_latest[8]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[8])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i9.GSR = "DISABLED";
    FD1P3DX mic3__i10 (.D(mic_latest[9]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[9])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i10.GSR = "DISABLED";
    FD1P3DX mic3__i11 (.D(mic_latest[10]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[10])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i11.GSR = "DISABLED";
    FD1P3DX mic3__i12 (.D(mic_latest[11]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[11])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i12.GSR = "DISABLED";
    FD1P3DX mic3__i13 (.D(mic_latest[12]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[12])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i13.GSR = "DISABLED";
    FD1P3DX mic3__i14 (.D(mic_latest[13]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[13])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i14.GSR = "DISABLED";
    FD1P3DX mic3__i15 (.D(mic_latest[14]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[14])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i15.GSR = "DISABLED";
    FD1P3DX mic3__i16 (.D(mic_latest[15]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[15])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i16.GSR = "DISABLED";
    FD1P3DX mic3__i17 (.D(n28580), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic3[17])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic3__i17.GSR = "DISABLED";
    FD1P3DX mic0__i2 (.D(mic_latest[49]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[1])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i2.GSR = "DISABLED";
    FD1P3DX mic0__i3 (.D(mic_latest[50]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[2])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i3.GSR = "DISABLED";
    FD1P3DX mic0__i4 (.D(mic_latest[51]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[3])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i4.GSR = "DISABLED";
    FD1P3DX mic0__i5 (.D(mic_latest[52]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[4])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i5.GSR = "DISABLED";
    FD1P3DX mic0__i6 (.D(mic_latest[53]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[5])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i6.GSR = "DISABLED";
    FD1P3DX mic0__i7 (.D(mic_latest[54]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[6])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i7.GSR = "DISABLED";
    FD1P3DX mic0__i8 (.D(mic_latest[55]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[7])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i8.GSR = "DISABLED";
    FD1P3DX mic0__i9 (.D(mic_latest[56]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[8])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i9.GSR = "DISABLED";
    FD1P3DX mic0__i10 (.D(mic_latest[57]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[9])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i10.GSR = "DISABLED";
    FD1P3DX mic0__i11 (.D(mic_latest[58]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[10])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i11.GSR = "DISABLED";
    FD1P3DX mic0__i12 (.D(mic_latest[59]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[11])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i12.GSR = "DISABLED";
    FD1P3DX mic0__i13 (.D(mic_latest[60]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[12])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i13.GSR = "DISABLED";
    FD1P3DX mic0__i14 (.D(mic_latest[61]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[13])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i14.GSR = "DISABLED";
    FD1P3DX mic0__i15 (.D(mic_latest[62]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[14])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i15.GSR = "DISABLED";
    FD1P3DX mic0__i16 (.D(mic_latest[63]), .SP(mic0_23__N_3200), .CK(sck_N_3068), 
            .CD(spi_mic_cs_n_c), .Q(mic0[15])) /* synthesis LSE_LINE_FILE_ID=1, LSE_LCOL=20, LSE_RCOL=6, LSE_LLINE=1033, LSE_RLINE=1036 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(24[14] 37[8])
    defparam mic0__i16.GSR = "DISABLED";
    FD1P3DX record_index_FSM__i1 (.D(n33[0]), .SP(sck_N_3068_enable_3), 
            .CK(sck_N_3068), .CD(spi_mic_cs_n_c), .Q(n33[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(33[55:74])
    defparam record_index_FSM__i1.GSR = "DISABLED";
    FD1P3DX record_index_FSM__i2 (.D(n33[1]), .SP(sck_N_3068_enable_3), 
            .CK(sck_N_3068), .CD(spi_mic_cs_n_c), .Q(n10288[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(33[55:74])
    defparam record_index_FSM__i2.GSR = "DISABLED";
    FD1P3DX record_index_FSM__i3 (.D(n28580), .SP(sck_N_3068_enable_4), 
            .CK(sck_N_3068), .CD(spi_mic_cs_n_c), .Q(n10288[3]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(33[55:74])
    defparam record_index_FSM__i3.GSR = "DISABLED";
    LUT4 i14506_3_lut (.A(mic0[8]), .B(mic1[8]), .C(n15013), .Z(n25633)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14506_3_lut.init = 16'hcaca;
    PFUMX i58 (.BLUT(n41), .ALUT(n25752), .C0(bit_index[3]), .Z(n43));
    L6MUX21 i14556 (.D0(n25681), .D1(n25682), .SD(bit_index[1]), .Z(n25683));
    L6MUX21 i14562 (.D0(n25687), .D1(n25688), .SD(miso_N_3214[1]), .Z(n25689));
    MUX21 i15478101_i1 (.D0(n28082), .D1(n28234), .SD(bit_index[2]), .Z(n26682));
    LUT4 mic2_2__bdd_3_lut (.A(mic2[2]), .B(mic3[2]), .C(n15013), .Z(n28228)) /* synthesis lut_function=(A (B+(C))+!A !((C)+!B)) */ ;
    defparam mic2_2__bdd_3_lut.init = 16'hacac;
    LUT4 i14564_3_lut (.A(mic3[15]), .B(mic2[15]), .C(n15013), .Z(n25691)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14564_3_lut.init = 16'hcaca;
    LUT4 mic3_5__bdd_3_lut (.A(mic3[5]), .B(mic2[5]), .C(n15013), .Z(n28079)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam mic3_5__bdd_3_lut.init = 16'hcaca;
    LUT4 i13206_3_lut_3_lut_4_lut (.A(bit_index[2]), .B(n25546), .C(bit_index[4]), 
         .D(bit_index[3]), .Z(n32[3])) /* synthesis lut_function=(!(A (B (C+(D))+!B !(D))+!A !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam i13206_3_lut_3_lut_4_lut.init = 16'h7708;
    LUT4 i14563_3_lut (.A(mic0[15]), .B(mic1[15]), .C(n15013), .Z(n25690)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14563_3_lut.init = 16'hcaca;
    LUT4 n28081_bdd_3_lut (.A(n28081), .B(n28078), .C(bit_index[0]), .Z(n28082)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam n28081_bdd_3_lut.init = 16'hcaca;
    LUT4 i21_3_lut_4_lut (.A(bit_index[2]), .B(n25546), .C(bit_index[3]), 
         .D(bit_index[4]), .Z(n25089)) /* synthesis lut_function=(!(A (B ((D)+!C)+!B !(D))+!A !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam i21_3_lut_4_lut.init = 16'h7780;
    L6MUX21 i14555 (.D0(record[12]), .D1(record[13]), .SD(miso_N_3214[0]), 
            .Z(n25682));
    L6MUX21 i14561 (.D0(record[10]), .D1(record[11]), .SD(miso_N_3214[0]), 
            .Z(n25688));
    L6MUX21 i14560 (.D0(record[8]), .D1(record[9]), .SD(miso_N_3214[0]), 
            .Z(n25687));
    L6MUX21 i14554 (.D0(record[14]), .D1(record[15]), .SD(miso_N_3214[0]), 
            .Z(n25681));
    LUT4 i3_4_lut (.A(bit_index[1]), .B(n6), .C(bit_index[3]), .D(bit_index[4]), 
         .Z(mic0_23__N_3200)) /* synthesis lut_function=(!(A+((C+(D))+!B))) */ ;
    defparam i3_4_lut.init = 16'h0004;
    LUT4 i2_3_lut_adj_143 (.A(bit_index[2]), .B(n33[0]), .C(bit_index[0]), 
         .Z(n6)) /* synthesis lut_function=(!(A+((C)+!B))) */ ;
    defparam i2_3_lut_adj_143.init = 16'h0404;
    PFUMX i14535 (.BLUT(n25660), .ALUT(n25661), .C0(n15011), .Z(record[0]));
    LUT4 i15004_2_lut (.A(n20121), .B(n10288[3]), .Z(sck_N_3068_enable_3)) /* synthesis lut_function=(!(A+(B))) */ ;
    defparam i15004_2_lut.init = 16'h1111;
    LUT4 i1_2_lut (.A(bit_index[2]), .B(bit_index[1]), .Z(n37)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam i1_2_lut.init = 16'h8888;
    LUT4 mic3_1__bdd_3_lut (.A(mic3[1]), .B(mic2[1]), .C(n15013), .Z(n28231)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam mic3_1__bdd_3_lut.init = 16'hcaca;
    LUT4 i14558_3_lut (.A(mic3[9]), .B(mic2[9]), .C(n15013), .Z(n25685)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14558_3_lut.init = 16'hcaca;
    LUT4 sub_33_inv_0_i2_1_lut (.A(bit_index[1]), .Z(miso_N_3214[1])) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(42[22:39])
    defparam sub_33_inv_0_i2_1_lut.init = 16'h5555;
    LUT4 i14557_3_lut (.A(mic0[9]), .B(mic1[9]), .C(n15013), .Z(n25684)) /* synthesis lut_function=(A (B+!(C))+!A (B (C))) */ ;
    defparam i14557_3_lut.init = 16'hcaca;
    LUT4 i14769_4_lut_4_lut (.A(bit_index[4]), .B(bit_index[2]), .C(n25689), 
         .D(n25683), .Z(n25752)) /* synthesis lut_function=(!(A+!(B (C)+!B (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/spi_mic_stream.v(35[26:42])
    defparam i14769_4_lut_4_lut.init = 16'h5140;
    
endmodule
//
// Verilog Description of module PUR
// module not written out since it is a black-box. 
//

//
// Verilog Description of module ws2812_stream
//

module ws2812_stream (\reset_count[0] , pll_clk, enable_N_2977, GND_net, 
            rgb_hold, ws2812_enable, n20439, n23953, ws2812_frame_done, 
            rgb_data_c) /* synthesis syn_module_defined=1 */ ;
    output \reset_count[0] ;
    input pll_clk;
    input enable_N_2977;
    input GND_net;
    input [23:0]rgb_hold;
    input ws2812_enable;
    output n20439;
    input n23953;
    output ws2812_frame_done;
    output rgb_data_c;
    
    wire pll_clk /* synthesis SET_AS_NETWORK=pll_clk, is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(98[10:17])
    wire [14:0]reset_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(19[16:27])
    
    wire n16, pll_clk_enable_122, n11044, n24291;
    wire [6:0]bit_cell_count;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(20[15:29])
    wire [6:0]n33;
    wire [3:0]n10376;
    
    wire data_out_N_3039;
    wire [23:0]shift_register;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(22[16:30])
    
    wire n11018, n24290;
    wire [4:0]bit_number;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(21[15:25])
    
    wire n25331, n24289, n38_adj_3220, n6, n28375, n11029, n11030, 
        n11031, n11032, n21910, n4, n11033, n11034, n11035, n11036, 
        n24034;
    wire [4:0]n25;
    
    wire data_out_N_3038, n92, n21905, pll_clk_enable_235, data_out_N_3030, 
        n72, pll_clk_enable_551, n17975, pll_clk_enable_233, n11019, 
        n11022, n28374, n10, n24622, n17, n102, n11020, n11023, 
        n21131, n24384, n11057, n11058, n24383, n11055, n11056, 
        n24382, n11053, n11054, n24381, n11051, n11052, n24380, 
        n11049, n11050, n24379, n11047, n11048, n24378, n11045, 
        n11046, n11021, n27493, pll_clk_enable_588, n27492, n28505, 
        n28506, n11024, n10392, n7, n28373, n11014, n28372, n11025, 
        n11015, n11016, n11017, n11026, n11027, n11028;
    
    LUT4 i6_4_lut (.A(reset_count[3]), .B(reset_count[2]), .C(\reset_count[0] ), 
         .D(reset_count[8]), .Z(n16)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(37[25:52])
    defparam i6_4_lut.init = 16'hfffe;
    FD1P3IX reset_count__i0 (.D(n11044), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(\reset_count[0] )) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i0.GSR = "DISABLED";
    CCU2D bit_cell_count_3133_add_4_7 (.A0(bit_cell_count[5]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(bit_cell_count[6]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24291), .S0(n33[5]), .S1(n33[6]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133_add_4_7.INIT0 = 16'hfaaa;
    defparam bit_cell_count_3133_add_4_7.INIT1 = 16'hfaaa;
    defparam bit_cell_count_3133_add_4_7.INJECT1_0 = "NO";
    defparam bit_cell_count_3133_add_4_7.INJECT1_1 = "NO";
    LUT4 mux_2204_i6_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[4]), 
         .D(rgb_hold[5]), .Z(n11018)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i6_3_lut_4_lut.init = 16'hf780;
    CCU2D bit_cell_count_3133_add_4_5 (.A0(bit_cell_count[3]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(bit_cell_count[4]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24290), .COUT(n24291), .S0(n33[3]), 
          .S1(n33[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133_add_4_5.INIT0 = 16'hfaaa;
    defparam bit_cell_count_3133_add_4_5.INIT1 = 16'hfaaa;
    defparam bit_cell_count_3133_add_4_5.INJECT1_0 = "NO";
    defparam bit_cell_count_3133_add_4_5.INJECT1_1 = "NO";
    LUT4 i2_3_lut (.A(bit_number[2]), .B(bit_number[3]), .C(bit_number[0]), 
         .Z(n25331)) /* synthesis lut_function=(!((B+!(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam i2_3_lut.init = 16'h2020;
    CCU2D bit_cell_count_3133_add_4_3 (.A0(bit_cell_count[1]), .B0(GND_net), 
          .C0(GND_net), .D0(GND_net), .A1(bit_cell_count[2]), .B1(GND_net), 
          .C1(GND_net), .D1(GND_net), .CIN(n24289), .COUT(n24290), .S0(n33[1]), 
          .S1(n33[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133_add_4_3.INIT0 = 16'hfaaa;
    defparam bit_cell_count_3133_add_4_3.INIT1 = 16'hfaaa;
    defparam bit_cell_count_3133_add_4_3.INJECT1_0 = "NO";
    defparam bit_cell_count_3133_add_4_3.INJECT1_1 = "NO";
    LUT4 i1_4_lut (.A(ws2812_enable), .B(n38_adj_3220), .C(n6), .D(n10376[2]), 
         .Z(pll_clk_enable_122)) /* synthesis lut_function=((B (C+!(D))+!B (C (D)))+!A) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i1_4_lut.init = 16'hf5dd;
    FD1S3JX state_FSM_i1 (.D(n28375), .CK(pll_clk), .PD(enable_N_2977), 
            .Q(n10376[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam state_FSM_i1.GSR = "DISABLED";
    CCU2D bit_cell_count_3133_add_4_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), 
          .D0(GND_net), .A1(bit_cell_count[0]), .B1(GND_net), .C1(GND_net), 
          .D1(GND_net), .COUT(n24289), .S1(n33[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133_add_4_1.INIT0 = 16'hF000;
    defparam bit_cell_count_3133_add_4_1.INIT1 = 16'h0555;
    defparam bit_cell_count_3133_add_4_1.INJECT1_0 = "NO";
    defparam bit_cell_count_3133_add_4_1.INJECT1_1 = "NO";
    LUT4 mux_2204_i17_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[15]), 
         .D(rgb_hold[16]), .Z(n11029)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i17_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i18_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[16]), 
         .D(rgb_hold[17]), .Z(n11030)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i18_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i19_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[17]), 
         .D(rgb_hold[18]), .Z(n11031)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i19_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i20_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[18]), 
         .D(rgb_hold[19]), .Z(n11032)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i20_3_lut_4_lut.init = 16'hf780;
    LUT4 i1_3_lut_4_lut (.A(bit_cell_count[5]), .B(n10376[2]), .C(n21910), 
         .D(n4), .Z(n20439)) /* synthesis lut_function=(A (C)+!A (B (C (D))+!B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i1_3_lut_4_lut.init = 16'hf0b0;
    LUT4 mux_2204_i21_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[19]), 
         .D(rgb_hold[20]), .Z(n11033)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i21_3_lut_4_lut.init = 16'hf780;
    LUT4 i1_2_lut (.A(n10376[0]), .B(n21910), .Z(n38_adj_3220)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i1_2_lut.init = 16'h8888;
    LUT4 mux_2204_i22_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[20]), 
         .D(rgb_hold[21]), .Z(n11034)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i22_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i23_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[21]), 
         .D(rgb_hold[22]), .Z(n11035)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i23_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i24_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[22]), 
         .D(rgb_hold[23]), .Z(n11036)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i24_3_lut_4_lut.init = 16'hf780;
    LUT4 i13154_3_lut_4_lut (.A(bit_number[2]), .B(n24034), .C(bit_number[3]), 
         .D(bit_number[4]), .Z(n25[4])) /* synthesis lut_function=(!(A (B (C (D)+!C !(D))+!B !(D))+!A !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam i13154_3_lut_4_lut.init = 16'h7f80;
    LUT4 i1_3_lut_4_lut_adj_134 (.A(data_out_N_3038), .B(data_out_N_3039), 
         .C(n92), .D(n21905), .Z(pll_clk_enable_235)) /* synthesis lut_function=(A (D)+!A (B (C+(D))+!B (D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam i1_3_lut_4_lut_adj_134.init = 16'hff40;
    LUT4 i11069_3_lut_4_lut (.A(data_out_N_3038), .B(data_out_N_3039), .C(n10376[2]), 
         .D(n10376[1]), .Z(data_out_N_3030)) /* synthesis lut_function=(!(A (C+!(D))+!A !(B (C+(D))+!B !(C+!(D))))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam i11069_3_lut_4_lut.init = 16'h4f40;
    LUT4 i7030_2_lut_3_lut_4_lut (.A(n10376[2]), .B(bit_cell_count[5]), 
         .C(n72), .D(pll_clk_enable_551), .Z(n17975)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i7030_2_lut_3_lut_4_lut.init = 16'h2000;
    LUT4 i1_3_lut (.A(n10376[2]), .B(ws2812_enable), .C(n10376[1]), .Z(pll_clk_enable_233)) /* synthesis lut_function=(A (B)+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i1_3_lut.init = 16'hc8c8;
    LUT4 i1_2_lut_adj_135 (.A(bit_cell_count[5]), .B(n72), .Z(data_out_N_3039)) /* synthesis lut_function=(!(A+!(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam i1_2_lut_adj_135.init = 16'h4444;
    LUT4 i2_3_lut_adj_136 (.A(ws2812_enable), .B(n10376[1]), .C(n10376[2]), 
         .Z(n21905)) /* synthesis lut_function=(!(((C)+!B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i2_3_lut_adj_136.init = 16'h0808;
    LUT4 i1_2_lut_adj_137 (.A(n10376[2]), .B(ws2812_enable), .Z(n92)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i1_2_lut_adj_137.init = 16'h8888;
    LUT4 mux_2204_i7_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[5]), 
         .D(rgb_hold[6]), .Z(n11019)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i7_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i10_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[8]), 
         .D(rgb_hold[9]), .Z(n11022)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i10_3_lut_4_lut.init = 16'hf780;
    LUT4 i13133_2_lut (.A(bit_number[1]), .B(bit_number[0]), .Z(n25[1])) /* synthesis lut_function=(!(A (B)+!A !(B))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam i13133_2_lut.init = 16'h6666;
    LUT4 n38_bdd_3_lut_4_lut (.A(n10376[0]), .B(n21910), .C(bit_cell_count[3]), 
         .D(n28374), .Z(n28375)) /* synthesis lut_function=(A (B+(C (D)))+!A (C (D))) */ ;
    defparam n38_bdd_3_lut_4_lut.init = 16'hf888;
    LUT4 i13136_2_lut (.A(bit_number[1]), .B(bit_number[0]), .Z(n24034)) /* synthesis lut_function=(A (B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam i13136_2_lut.init = 16'h8888;
    LUT4 i1_3_lut_adj_138 (.A(n72), .B(bit_cell_count[5]), .C(data_out_N_3038), 
         .Z(n6)) /* synthesis lut_function=(!((B+!(C))+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i1_3_lut_adj_138.init = 16'h2020;
    LUT4 i1_2_lut_3_lut (.A(bit_number[4]), .B(bit_number[1]), .C(n25331), 
         .Z(data_out_N_3038)) /* synthesis lut_function=(A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam i1_2_lut_3_lut.init = 16'h8080;
    LUT4 i5_3_lut (.A(reset_count[11]), .B(n10), .C(reset_count[9]), .Z(n21910)) /* synthesis lut_function=((B+!(C))+!A) */ ;
    defparam i5_3_lut.init = 16'hdfdf;
    LUT4 i4_4_lut (.A(reset_count[5]), .B(reset_count[14]), .C(n24622), 
         .D(reset_count[10]), .Z(n10)) /* synthesis lut_function=(((C+!(D))+!B)+!A) */ ;
    defparam i4_4_lut.init = 16'hf7ff;
    LUT4 i7_4_lut (.A(reset_count[1]), .B(reset_count[12]), .C(reset_count[7]), 
         .D(reset_count[13]), .Z(n17)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(37[25:52])
    defparam i7_4_lut.init = 16'hfffe;
    LUT4 i9_4_lut (.A(n17), .B(reset_count[4]), .C(n16), .D(reset_count[6]), 
         .Z(n24622)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(37[25:52])
    defparam i9_4_lut.init = 16'hfffe;
    LUT4 i13131_1_lut (.A(bit_number[0]), .Z(n25[0])) /* synthesis lut_function=(!(A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam i13131_1_lut.init = 16'h5555;
    LUT4 i1_2_lut_adj_139 (.A(bit_cell_count[5]), .B(n10376[2]), .Z(n102)) /* synthesis lut_function=(A+!(B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i1_2_lut_adj_139.init = 16'hbbbb;
    LUT4 mux_2204_i8_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[6]), 
         .D(rgb_hold[7]), .Z(n11020)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i8_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i11_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[9]), 
         .D(rgb_hold[10]), .Z(n11023)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i11_3_lut_4_lut.init = 16'hf780;
    LUT4 i1_2_lut_3_lut_4_lut (.A(n21131), .B(bit_cell_count[3]), .C(bit_cell_count[6]), 
         .D(bit_cell_count[4]), .Z(n4)) /* synthesis lut_function=((((D)+!C)+!B)+!A) */ ;
    defparam i1_2_lut_3_lut_4_lut.init = 16'hff7f;
    LUT4 i1_2_lut_3_lut_4_lut_adj_140 (.A(n21131), .B(bit_cell_count[3]), 
         .C(bit_cell_count[6]), .D(bit_cell_count[4]), .Z(n72)) /* synthesis lut_function=(!((((D)+!C)+!B)+!A)) */ ;
    defparam i1_2_lut_3_lut_4_lut_adj_140.init = 16'h0080;
    CCU2D add_5_15 (.A0(reset_count[13]), .B0(n20439), .C0(GND_net), .D0(GND_net), 
          .A1(reset_count[14]), .B1(n20439), .C1(GND_net), .D1(GND_net), 
          .CIN(n24384), .S0(n11057), .S1(n11058));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(38[41:60])
    defparam add_5_15.INIT0 = 16'h7888;
    defparam add_5_15.INIT1 = 16'h7888;
    defparam add_5_15.INJECT1_0 = "NO";
    defparam add_5_15.INJECT1_1 = "NO";
    CCU2D add_5_13 (.A0(reset_count[11]), .B0(n20439), .C0(GND_net), .D0(GND_net), 
          .A1(reset_count[12]), .B1(n20439), .C1(GND_net), .D1(GND_net), 
          .CIN(n24383), .COUT(n24384), .S0(n11055), .S1(n11056));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(38[41:60])
    defparam add_5_13.INIT0 = 16'h7888;
    defparam add_5_13.INIT1 = 16'h7888;
    defparam add_5_13.INJECT1_0 = "NO";
    defparam add_5_13.INJECT1_1 = "NO";
    CCU2D add_5_11 (.A0(reset_count[9]), .B0(n20439), .C0(GND_net), .D0(GND_net), 
          .A1(reset_count[10]), .B1(n20439), .C1(GND_net), .D1(GND_net), 
          .CIN(n24382), .COUT(n24383), .S0(n11053), .S1(n11054));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(38[41:60])
    defparam add_5_11.INIT0 = 16'h7888;
    defparam add_5_11.INIT1 = 16'h7888;
    defparam add_5_11.INJECT1_0 = "NO";
    defparam add_5_11.INJECT1_1 = "NO";
    CCU2D add_5_9 (.A0(reset_count[7]), .B0(n20439), .C0(GND_net), .D0(GND_net), 
          .A1(reset_count[8]), .B1(n20439), .C1(GND_net), .D1(GND_net), 
          .CIN(n24381), .COUT(n24382), .S0(n11051), .S1(n11052));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(38[41:60])
    defparam add_5_9.INIT0 = 16'h7888;
    defparam add_5_9.INIT1 = 16'h7888;
    defparam add_5_9.INJECT1_0 = "NO";
    defparam add_5_9.INJECT1_1 = "NO";
    CCU2D add_5_7 (.A0(reset_count[5]), .B0(n20439), .C0(GND_net), .D0(GND_net), 
          .A1(reset_count[6]), .B1(n20439), .C1(GND_net), .D1(GND_net), 
          .CIN(n24380), .COUT(n24381), .S0(n11049), .S1(n11050));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(38[41:60])
    defparam add_5_7.INIT0 = 16'h7888;
    defparam add_5_7.INIT1 = 16'h7888;
    defparam add_5_7.INJECT1_0 = "NO";
    defparam add_5_7.INJECT1_1 = "NO";
    CCU2D add_5_5 (.A0(reset_count[3]), .B0(n20439), .C0(GND_net), .D0(GND_net), 
          .A1(reset_count[4]), .B1(n20439), .C1(GND_net), .D1(GND_net), 
          .CIN(n24379), .COUT(n24380), .S0(n11047), .S1(n11048));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(38[41:60])
    defparam add_5_5.INIT0 = 16'h7888;
    defparam add_5_5.INIT1 = 16'h7888;
    defparam add_5_5.INJECT1_0 = "NO";
    defparam add_5_5.INJECT1_1 = "NO";
    CCU2D add_5_3 (.A0(reset_count[1]), .B0(n20439), .C0(GND_net), .D0(GND_net), 
          .A1(reset_count[2]), .B1(n20439), .C1(GND_net), .D1(GND_net), 
          .CIN(n24378), .COUT(n24379), .S0(n11045), .S1(n11046));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(38[41:60])
    defparam add_5_3.INIT0 = 16'h7888;
    defparam add_5_3.INIT1 = 16'h7888;
    defparam add_5_3.INJECT1_0 = "NO";
    defparam add_5_3.INJECT1_1 = "NO";
    CCU2D add_5_1 (.A0(GND_net), .B0(GND_net), .C0(GND_net), .D0(GND_net), 
          .A1(n23953), .B1(n102), .C1(n4), .D1(n21910), .COUT(n24378), 
          .S1(n11044));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(38[41:60])
    defparam add_5_1.INIT0 = 16'hF000;
    defparam add_5_1.INIT1 = 16'h56aa;
    defparam add_5_1.INJECT1_0 = "NO";
    defparam add_5_1.INJECT1_1 = "NO";
    FD1P3IX bit_cell_count_3133__i6 (.D(n33[6]), .SP(pll_clk_enable_233), 
            .CD(pll_clk_enable_551), .CK(pll_clk), .Q(bit_cell_count[6])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133__i6.GSR = "DISABLED";
    FD1P3IX bit_cell_count_3133__i5 (.D(n33[5]), .SP(pll_clk_enable_233), 
            .CD(pll_clk_enable_551), .CK(pll_clk), .Q(bit_cell_count[5])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133__i5.GSR = "DISABLED";
    FD1P3IX reset_count__i1 (.D(n11045), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[1])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i1.GSR = "DISABLED";
    FD1P3IX bit_cell_count_3133__i4 (.D(n33[4]), .SP(pll_clk_enable_233), 
            .CD(pll_clk_enable_551), .CK(pll_clk), .Q(bit_cell_count[4])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133__i4.GSR = "DISABLED";
    FD1P3IX bit_cell_count_3133__i3 (.D(n33[3]), .SP(pll_clk_enable_233), 
            .CD(pll_clk_enable_551), .CK(pll_clk), .Q(bit_cell_count[3])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133__i3.GSR = "DISABLED";
    FD1P3IX bit_cell_count_3133__i2 (.D(n33[2]), .SP(pll_clk_enable_233), 
            .CD(pll_clk_enable_551), .CK(pll_clk), .Q(bit_cell_count[2])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133__i2.GSR = "DISABLED";
    FD1P3IX bit_cell_count_3133__i1 (.D(n33[1]), .SP(pll_clk_enable_233), 
            .CD(pll_clk_enable_551), .CK(pll_clk), .Q(bit_cell_count[1])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133__i1.GSR = "DISABLED";
    FD1P3IX reset_count__i2 (.D(n11046), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[2])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i2.GSR = "DISABLED";
    FD1P3IX reset_count__i3 (.D(n11047), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[3])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i3.GSR = "DISABLED";
    FD1P3IX reset_count__i4 (.D(n11048), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[4])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i4.GSR = "DISABLED";
    FD1P3IX reset_count__i5 (.D(n11049), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[5])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i5.GSR = "DISABLED";
    FD1P3IX reset_count__i6 (.D(n11050), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[6])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i6.GSR = "DISABLED";
    FD1P3IX reset_count__i7 (.D(n11051), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[7])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i7.GSR = "DISABLED";
    FD1P3IX reset_count__i8 (.D(n11052), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[8])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i8.GSR = "DISABLED";
    FD1P3IX reset_count__i9 (.D(n11053), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[9])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i9.GSR = "DISABLED";
    FD1P3IX reset_count__i10 (.D(n11054), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[10])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i10.GSR = "DISABLED";
    FD1P3IX reset_count__i11 (.D(n11055), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[11])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i11.GSR = "DISABLED";
    FD1P3IX reset_count__i12 (.D(n11056), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[12])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i12.GSR = "DISABLED";
    FD1P3IX reset_count__i13 (.D(n11057), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[13])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i13.GSR = "DISABLED";
    FD1P3IX reset_count__i14 (.D(n11058), .SP(pll_clk_enable_122), .CD(enable_N_2977), 
            .CK(pll_clk), .Q(reset_count[14])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam reset_count__i14.GSR = "DISABLED";
    LUT4 mux_2204_i9_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[7]), 
         .D(rgb_hold[8]), .Z(n11021)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i9_3_lut_4_lut.init = 16'hf780;
    LUT4 i3_4_lut (.A(bit_cell_count[6]), .B(n92), .C(data_out_N_3039), 
         .D(n27493), .Z(pll_clk_enable_588)) /* synthesis lut_function=(A ((C)+!B)+!A ((C+(D))+!B)) */ ;
    defparam i3_4_lut.init = 16'hf7f3;
    LUT4 i10209_2_lut_3_lut (.A(bit_cell_count[1]), .B(bit_cell_count[0]), 
         .C(bit_cell_count[2]), .Z(n21131)) /* synthesis lut_function=(A (B (C))) */ ;
    defparam i10209_2_lut_3_lut.init = 16'h8080;
    LUT4 n20923_bdd_3_lut_4_lut (.A(bit_cell_count[1]), .B(bit_cell_count[0]), 
         .C(n27492), .D(bit_cell_count[3]), .Z(n27493)) /* synthesis lut_function=(!((((D)+!C)+!B)+!A)) */ ;
    defparam n20923_bdd_3_lut_4_lut.init = 16'h0080;
    FD1P3IX bit_number_3131__i1 (.D(n25[1]), .SP(pll_clk_enable_235), .CD(n21905), 
            .CK(pll_clk), .Q(bit_number[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam bit_number_3131__i1.GSR = "DISABLED";
    FD1P3IX bit_number_3131__i2 (.D(n25[2]), .SP(pll_clk_enable_235), .CD(n21905), 
            .CK(pll_clk), .Q(bit_number[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam bit_number_3131__i2.GSR = "DISABLED";
    FD1P3IX bit_number_3131__i3 (.D(n25[3]), .SP(pll_clk_enable_235), .CD(n21905), 
            .CK(pll_clk), .Q(bit_number[3]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam bit_number_3131__i3.GSR = "DISABLED";
    FD1P3IX bit_number_3131__i4 (.D(n25[4]), .SP(pll_clk_enable_235), .CD(n21905), 
            .CK(pll_clk), .Q(bit_number[4]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam bit_number_3131__i4.GSR = "DISABLED";
    LUT4 bit_cell_count_3__bdd_3_lut_4_lut (.A(bit_cell_count[3]), .B(bit_cell_count[5]), 
         .C(n10376[2]), .D(n28505), .Z(n28506)) /* synthesis lut_function=((B+((D)+!C))+!A) */ ;
    defparam bit_cell_count_3__bdd_3_lut_4_lut.init = 16'hffdf;
    FD1P3IX shift_register_i0_i0 (.D(rgb_hold[0]), .SP(pll_clk_enable_551), 
            .CD(n17975), .CK(pll_clk), .Q(shift_register[0])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i0.GSR = "DISABLED";
    LUT4 n20923_bdd_4_lut (.A(bit_cell_count[5]), .B(shift_register[23]), 
         .C(bit_cell_count[4]), .D(bit_cell_count[2]), .Z(n27492)) /* synthesis lut_function=(!(A ((C+!(D))+!B)+!A (B+((D)+!C)))) */ ;
    defparam n20923_bdd_4_lut.init = 16'h0810;
    LUT4 i13140_2_lut_3_lut (.A(bit_number[2]), .B(bit_number[1]), .C(bit_number[0]), 
         .Z(n25[2])) /* synthesis lut_function=(!(A (B (C))+!A !(B (C)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam i13140_2_lut_3_lut.init = 16'h6a6a;
    LUT4 mux_2204_i12_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[10]), 
         .D(rgb_hold[11]), .Z(n11024)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i12_3_lut_4_lut.init = 16'hf780;
    FD1S3IX frame_done_53 (.D(data_out_N_3038), .CK(pll_clk), .CD(n28506), 
            .Q(ws2812_frame_done)) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam frame_done_53.GSR = "DISABLED";
    FD1P3IX bit_cell_count_3133__i0 (.D(n33[0]), .SP(pll_clk_enable_233), 
            .CD(pll_clk_enable_551), .CK(pll_clk), .Q(bit_cell_count[0])) /* synthesis syn_use_carry_chain=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(64[43:64])
    defparam bit_cell_count_3133__i0.GSR = "DISABLED";
    FD1P3IX bit_number_3131__i0 (.D(n25[0]), .SP(pll_clk_enable_235), .CD(n21905), 
            .CK(pll_clk), .Q(bit_number[0]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam bit_number_3131__i0.GSR = "DISABLED";
    LUT4 i1_3_lut_4_lut_adj_141 (.A(bit_cell_count[5]), .B(n72), .C(n21905), 
         .D(n92), .Z(pll_clk_enable_551)) /* synthesis lut_function=(A (C)+!A (B (C+(D))+!B (C))) */ ;
    defparam i1_3_lut_4_lut_adj_141.init = 16'hf4f0;
    LUT4 i13147_2_lut_3_lut_4_lut (.A(bit_number[2]), .B(bit_number[1]), 
         .C(bit_number[0]), .D(bit_number[3]), .Z(n25[3])) /* synthesis lut_function=(!(A (B (C (D)+!C !(D))+!B !(D))+!A !(D))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(59[43:60])
    defparam i13147_2_lut_3_lut_4_lut.init = 16'h7f80;
    FD1S3IX state_FSM_i2 (.D(n10392), .CK(pll_clk), .CD(enable_N_2977), 
            .Q(n10376[1]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam state_FSM_i2.GSR = "DISABLED";
    FD1S3IX state_FSM_i3 (.D(n7), .CK(pll_clk), .CD(enable_N_2977), .Q(n10376[2]));   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam state_FSM_i3.GSR = "DISABLED";
    LUT4 n38_bdd_4_lut (.A(bit_number[1]), .B(n25331), .C(bit_cell_count[6]), 
         .D(n28373), .Z(n28374)) /* synthesis lut_function=(A (B (C (D)))) */ ;
    defparam n38_bdd_4_lut.init = 16'h8000;
    FD1P3AX shift_register_i0_i1 (.D(n11014), .SP(pll_clk_enable_551), .CK(pll_clk), 
            .Q(shift_register[1])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i1.GSR = "DISABLED";
    LUT4 n38_bdd_4_lut_16468 (.A(bit_number[4]), .B(bit_cell_count[4]), 
         .C(bit_cell_count[2]), .D(n28372), .Z(n28373)) /* synthesis lut_function=(!((B+!(C (D)))+!A)) */ ;
    defparam n38_bdd_4_lut_16468.init = 16'h2000;
    LUT4 mux_2204_i13_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[11]), 
         .D(rgb_hold[12]), .Z(n11025)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i13_3_lut_4_lut.init = 16'hf780;
    FD1P3AX shift_register_i0_i2 (.D(n11015), .SP(pll_clk_enable_551), .CK(pll_clk), 
            .Q(shift_register[2])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i2.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i3 (.D(n11016), .SP(pll_clk_enable_551), .CK(pll_clk), 
            .Q(shift_register[3])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i3.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i4 (.D(n11017), .SP(pll_clk_enable_551), .CK(pll_clk), 
            .Q(shift_register[4])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i4.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i5 (.D(n11018), .SP(pll_clk_enable_551), .CK(pll_clk), 
            .Q(shift_register[5])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i5.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i6 (.D(n11019), .SP(pll_clk_enable_551), .CK(pll_clk), 
            .Q(shift_register[6])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i6.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i7 (.D(n11020), .SP(pll_clk_enable_551), .CK(pll_clk), 
            .Q(shift_register[7])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i7.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i8 (.D(n11021), .SP(pll_clk_enable_551), .CK(pll_clk), 
            .Q(shift_register[8])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i8.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i9 (.D(n11022), .SP(pll_clk_enable_551), .CK(pll_clk), 
            .Q(shift_register[9])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i9.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i10 (.D(n11023), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[10])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i10.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i11 (.D(n11024), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[11])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i11.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i12 (.D(n11025), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[12])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i12.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i13 (.D(n11026), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[13])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i13.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i14 (.D(n11027), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[14])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i14.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i15 (.D(n11028), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[15])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i15.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i16 (.D(n11029), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[16])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i16.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i17 (.D(n11030), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[17])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i17.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i18 (.D(n11031), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[18])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i18.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i19 (.D(n11032), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[19])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i19.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i20 (.D(n11033), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[20])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i20.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i21 (.D(n11034), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[21])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i21.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i22 (.D(n11035), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[22])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i22.GSR = "DISABLED";
    FD1P3AX shift_register_i0_i23 (.D(n11036), .SP(pll_clk_enable_551), 
            .CK(pll_clk), .Q(shift_register[23])) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam shift_register_i0_i23.GSR = "DISABLED";
    LUT4 mux_2204_i2_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[0]), 
         .D(rgb_hold[1]), .Z(n11014)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i2_3_lut_4_lut.init = 16'hf780;
    LUT4 n38_bdd_4_lut_16467 (.A(bit_cell_count[0]), .B(bit_cell_count[1]), 
         .C(n10376[2]), .D(bit_cell_count[5]), .Z(n28372)) /* synthesis lut_function=(!((((D)+!C)+!B)+!A)) */ ;
    defparam n38_bdd_4_lut_16467.init = 16'h0080;
    LUT4 mux_2204_i14_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[12]), 
         .D(rgb_hold[13]), .Z(n11026)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i14_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i15_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[13]), 
         .D(rgb_hold[14]), .Z(n11027)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i15_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i5_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[3]), 
         .D(rgb_hold[4]), .Z(n11017)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i5_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i3_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[1]), 
         .D(rgb_hold[2]), .Z(n11015)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i3_3_lut_4_lut.init = 16'hf780;
    LUT4 mux_2204_i16_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[14]), 
         .D(rgb_hold[15]), .Z(n11028)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i16_3_lut_4_lut.init = 16'hf780;
    LUT4 bit_cell_count_3__bdd_4_lut (.A(n21131), .B(ws2812_enable), .C(bit_cell_count[4]), 
         .D(bit_cell_count[6]), .Z(n28505)) /* synthesis lut_function=(((C+!(D))+!B)+!A) */ ;
    defparam bit_cell_count_3__bdd_4_lut.init = 16'hf7ff;
    LUT4 i1_2_lut_adj_142 (.A(n10376[0]), .B(n21910), .Z(n10392)) /* synthesis lut_function=(!((B)+!A)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i1_2_lut_adj_142.init = 16'h2222;
    LUT4 i15019_3_lut (.A(n10376[1]), .B(n10376[2]), .C(n6), .Z(n7)) /* synthesis lut_function=(A+!((C)+!B)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam i15019_3_lut.init = 16'haeae;
    LUT4 mux_2204_i4_3_lut_4_lut (.A(n10376[2]), .B(data_out_N_3039), .C(shift_register[2]), 
         .D(rgb_hold[3]), .Z(n11016)) /* synthesis lut_function=(A (B (C)+!B (D))+!A (D)) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(34[13] 77[20])
    defparam mux_2204_i4_3_lut_4_lut.init = 16'hf780;
    OFS1P3IX data_out_reg_50 (.D(data_out_N_3030), .SP(pll_clk_enable_588), 
            .SCLK(pll_clk), .CD(enable_N_2977), .Q(rgb_data_c)) /* synthesis lse_init_val=0, LSE_LINE_FILE_ID=1, LSE_LCOL=19, LSE_RCOL=6, LSE_LLINE=1026, LSE_RLINE=1032 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/ws2812_stream.v(26[12] 79[8])
    defparam data_out_reg_50.GSR = "DISABLED";
    
endmodule
//
// Verilog Description of module umh_mic_iq_ram
//

module umh_mic_iq_ram (pll_clk, mic_ram_we, VCC_net, GND_net, mic_ram_wr_addr, 
            mic_ram_rd_addr, mic_ram_wr_data, mic_ram_rd_data) /* synthesis syn_module_defined=1 */ ;
    input pll_clk;
    input mic_ram_we;
    input VCC_net;
    input GND_net;
    input [8:0]mic_ram_wr_addr;
    input [8:0]mic_ram_rd_addr;
    input [15:0]mic_ram_wr_data;
    output [15:0]mic_ram_rd_data;
    
    wire pll_clk /* synthesis SET_AS_NETWORK=pll_clk, is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(98[10:17])
    
    PDPW8KC mem0 (.DI0(mic_ram_wr_data[0]), .DI1(mic_ram_wr_data[1]), .DI2(mic_ram_wr_data[2]), 
            .DI3(mic_ram_wr_data[3]), .DI4(mic_ram_wr_data[4]), .DI5(mic_ram_wr_data[5]), 
            .DI6(mic_ram_wr_data[6]), .DI7(mic_ram_wr_data[7]), .DI8(mic_ram_wr_data[8]), 
            .DI9(mic_ram_wr_data[9]), .DI10(mic_ram_wr_data[10]), .DI11(mic_ram_wr_data[11]), 
            .DI12(mic_ram_wr_data[12]), .DI13(mic_ram_wr_data[13]), .DI14(mic_ram_wr_data[14]), 
            .DI15(mic_ram_wr_data[15]), .DI16(GND_net), .DI17(GND_net), 
            .ADW0(mic_ram_wr_addr[0]), .ADW1(mic_ram_wr_addr[1]), .ADW2(mic_ram_wr_addr[2]), 
            .ADW3(mic_ram_wr_addr[3]), .ADW4(mic_ram_wr_addr[4]), .ADW5(mic_ram_wr_addr[5]), 
            .ADW6(mic_ram_wr_addr[6]), .ADW7(mic_ram_wr_addr[7]), .ADW8(mic_ram_wr_addr[8]), 
            .BE0(VCC_net), .BE1(VCC_net), .CEW(mic_ram_we), .CLKW(pll_clk), 
            .CSW0(GND_net), .CSW1(GND_net), .CSW2(GND_net), .ADR0(GND_net), 
            .ADR1(GND_net), .ADR2(GND_net), .ADR3(GND_net), .ADR4(mic_ram_rd_addr[0]), 
            .ADR5(mic_ram_rd_addr[1]), .ADR6(mic_ram_rd_addr[2]), .ADR7(mic_ram_rd_addr[3]), 
            .ADR8(mic_ram_rd_addr[4]), .ADR9(mic_ram_rd_addr[5]), .ADR10(mic_ram_rd_addr[6]), 
            .ADR11(mic_ram_rd_addr[7]), .ADR12(mic_ram_rd_addr[8]), .CER(VCC_net), 
            .OCER(VCC_net), .CLKR(pll_clk), .CSR0(GND_net), .CSR1(GND_net), 
            .CSR2(GND_net), .RST(GND_net), .DO0(mic_ram_rd_data[9]), .DO1(mic_ram_rd_data[10]), 
            .DO2(mic_ram_rd_data[11]), .DO3(mic_ram_rd_data[12]), .DO4(mic_ram_rd_data[13]), 
            .DO5(mic_ram_rd_data[14]), .DO6(mic_ram_rd_data[15]), .DO9(mic_ram_rd_data[0]), 
            .DO10(mic_ram_rd_data[1]), .DO11(mic_ram_rd_data[2]), .DO12(mic_ram_rd_data[3]), 
            .DO13(mic_ram_rd_data[4]), .DO14(mic_ram_rd_data[5]), .DO15(mic_ram_rd_data[6]), 
            .DO16(mic_ram_rd_data[7]), .DO17(mic_ram_rd_data[8]));
    defparam mem0.DATA_WIDTH_W = 18;
    defparam mem0.DATA_WIDTH_R = 18;
    defparam mem0.REGMODE = "NOREG";
    defparam mem0.CSDECODE_W = "0b000";
    defparam mem0.CSDECODE_R = "0b000";
    defparam mem0.GSR = "DISABLED";
    defparam mem0.RESETMODE = "SYNC";
    defparam mem0.ASYNC_RESET_RELEASE = "SYNC";
    defparam mem0.INIT_DATA = "STATIC";
    defparam mem0.INITVAL_00 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_01 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_02 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_03 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_04 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_05 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_06 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_07 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_08 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_09 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_10 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_11 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_12 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_13 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_14 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_15 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_16 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_17 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_18 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_19 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    
endmodule
//
// Verilog Description of module umh_dual_clock_ram
//

module umh_dual_clock_ram (\ev_sum[1] , staging_rd_page_N_2728, ev_in_clear, 
            spi_channel_index, staging_wr_page, ev_ch, staging_rd_page, 
            spi1_mosi_c_0, \spi_rx_shift[0] , \spi_rx_shift[1] , \spi_rx_shift[2] , 
            \spi_rx_shift[3] , \spi_rx_shift[4] , \spi_rx_shift[5] , \spi_rx_shift[6] , 
            \staging_q[0] , \staging_q[3] , \staging_q[4] , \staging_q[5] , 
            \staging_q[6] , \staging_q[7] , spi1_sck_c, spi_payload_byte, 
            VCC_net, pll_clk, GND_net, \ev_sum[2] , n25725, ev_fall_N_2693, 
            n25221, \build_level[3] , build_mod, n15, \event_level[3] , 
            \build_level[2] , \event_level[2] , \build_level[1] , \event_level[1] , 
            n25730, n25209) /* synthesis syn_module_defined=1 */ ;
    input \ev_sum[1] ;
    input staging_rd_page_N_2728;
    input ev_in_clear;
    input [6:0]spi_channel_index;
    input staging_wr_page;
    input [6:0]ev_ch;
    input staging_rd_page;
    input spi1_mosi_c_0;
    input \spi_rx_shift[0] ;
    input \spi_rx_shift[1] ;
    input \spi_rx_shift[2] ;
    input \spi_rx_shift[3] ;
    input \spi_rx_shift[4] ;
    input \spi_rx_shift[5] ;
    input \spi_rx_shift[6] ;
    output \staging_q[0] ;
    output \staging_q[3] ;
    output \staging_q[4] ;
    output \staging_q[5] ;
    output \staging_q[6] ;
    output \staging_q[7] ;
    input spi1_sck_c;
    input spi_payload_byte;
    input VCC_net;
    input pll_clk;
    input GND_net;
    input \ev_sum[2] ;
    input n25725;
    input ev_fall_N_2693;
    output n25221;
    input \build_level[3] ;
    input build_mod;
    output n15;
    output \event_level[3] ;
    input \build_level[2] ;
    output \event_level[2] ;
    input \build_level[1] ;
    output \event_level[1] ;
    input n25730;
    output n25209;
    
    wire spi1_sck_c /* synthesis SET_AS_NETWORK=spi1_sck_c, is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(76[24:32])
    wire pll_clk /* synthesis SET_AS_NETWORK=pll_clk, is_clock=1 */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(98[10:17])
    wire [7:0]staging_q;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(314[17:26])
    
    wire n8, n8_adj_3219, n14, n10;
    
    LUT4 i22_4_lut (.A(\ev_sum[1] ), .B(staging_q[1]), .C(staging_rd_page_N_2728), 
         .D(ev_in_clear), .Z(n8)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(321[17:28])
    defparam i22_4_lut.init = 16'hcac0;
    DP8KC mem0 (.DIA0(spi1_mosi_c_0), .DIA1(\spi_rx_shift[0] ), .DIA2(\spi_rx_shift[1] ), 
          .DIA3(\spi_rx_shift[2] ), .DIA4(\spi_rx_shift[3] ), .DIA5(\spi_rx_shift[4] ), 
          .DIA6(\spi_rx_shift[5] ), .DIA7(\spi_rx_shift[6] ), .DIA8(GND_net), 
          .ADA0(VCC_net), .ADA1(GND_net), .ADA2(GND_net), .ADA3(spi_channel_index[0]), 
          .ADA4(spi_channel_index[1]), .ADA5(spi_channel_index[2]), .ADA6(spi_channel_index[3]), 
          .ADA7(spi_channel_index[4]), .ADA8(spi_channel_index[5]), .ADA9(spi_channel_index[6]), 
          .ADA10(staging_wr_page), .ADA11(GND_net), .ADA12(GND_net), .CEA(VCC_net), 
          .OCEA(VCC_net), .CLKA(spi1_sck_c), .WEA(spi_payload_byte), .CSA0(GND_net), 
          .CSA1(GND_net), .CSA2(GND_net), .RSTA(GND_net), .DIB0(GND_net), 
          .DIB1(GND_net), .DIB2(GND_net), .DIB3(GND_net), .DIB4(GND_net), 
          .DIB5(GND_net), .DIB6(GND_net), .DIB7(GND_net), .DIB8(GND_net), 
          .ADB0(VCC_net), .ADB1(GND_net), .ADB2(GND_net), .ADB3(ev_ch[0]), 
          .ADB4(ev_ch[1]), .ADB5(ev_ch[2]), .ADB6(ev_ch[3]), .ADB7(ev_ch[4]), 
          .ADB8(ev_ch[5]), .ADB9(ev_ch[6]), .ADB10(staging_rd_page), .ADB11(GND_net), 
          .ADB12(GND_net), .CEB(VCC_net), .OCEB(VCC_net), .CLKB(pll_clk), 
          .WEB(GND_net), .CSB0(GND_net), .CSB1(GND_net), .CSB2(GND_net), 
          .RSTB(GND_net), .DOB0(\staging_q[0] ), .DOB1(staging_q[1]), 
          .DOB2(staging_q[2]), .DOB3(\staging_q[3] ), .DOB4(\staging_q[4] ), 
          .DOB5(\staging_q[5] ), .DOB6(\staging_q[6] ), .DOB7(\staging_q[7] ));
    defparam mem0.DATA_WIDTH_A = 9;
    defparam mem0.DATA_WIDTH_B = 9;
    defparam mem0.REGMODE_A = "NOREG";
    defparam mem0.REGMODE_B = "NOREG";
    defparam mem0.CSDECODE_A = "0b000";
    defparam mem0.CSDECODE_B = "0b000";
    defparam mem0.WRITEMODE_A = "READBEFOREWRITE";
    defparam mem0.WRITEMODE_B = "READBEFOREWRITE";
    defparam mem0.GSR = "DISABLED";
    defparam mem0.RESETMODE = "SYNC";
    defparam mem0.ASYNC_RESET_RELEASE = "SYNC";
    defparam mem0.INIT_DATA = "STATIC";
    defparam mem0.INITVAL_00 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_01 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_02 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_03 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_04 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_05 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_06 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_07 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_08 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_09 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_0F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_10 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_11 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_12 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_13 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_14 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_15 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_16 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_17 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_18 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_19 = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1A = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1B = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1C = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1D = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1E = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    defparam mem0.INITVAL_1F = "0x00000000000000000000000000000000000000000000000000000000000000000000000000000000";
    LUT4 i22_4_lut_adj_132 (.A(\ev_sum[2] ), .B(staging_q[2]), .C(staging_rd_page_N_2728), 
         .D(ev_in_clear), .Z(n8_adj_3219)) /* synthesis lut_function=(A (B (C+(D))+!B !(C+!(D)))+!A (B (C))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(321[17:28])
    defparam i22_4_lut_adj_132.init = 16'hcac0;
    PFUMX i21 (.BLUT(n8), .ALUT(n25725), .C0(ev_fall_N_2693), .Z(n25221));
    LUT4 i9438_4_lut (.A(\staging_q[3] ), .B(\build_level[3] ), .C(build_mod), 
         .D(n15), .Z(\event_level[3] )) /* synthesis lut_function=(A (B ((D)+!C)+!B !(C))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(354[17:26])
    defparam i9438_4_lut.init = 16'hca0a;
    LUT4 i9430_4_lut (.A(staging_q[2]), .B(\build_level[2] ), .C(build_mod), 
         .D(n15), .Z(\event_level[2] )) /* synthesis lut_function=(A (B ((D)+!C)+!B !(C))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(354[17:26])
    defparam i9430_4_lut.init = 16'hca0a;
    LUT4 i9446_4_lut (.A(staging_q[1]), .B(\build_level[1] ), .C(build_mod), 
         .D(n15), .Z(\event_level[1] )) /* synthesis lut_function=(A (B ((D)+!C)+!B !(C))+!A (B (C (D)))) */ ;   // d:/data/onedrive/projects/umh/software/umh controller/fpga/src/umh_fpga_top.v(354[17:26])
    defparam i9446_4_lut.init = 16'hca0a;
    LUT4 i7_4_lut (.A(staging_q[1]), .B(n14), .C(n10), .D(\staging_q[6] ), 
         .Z(n15)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i7_4_lut.init = 16'hfffe;
    LUT4 i6_4_lut (.A(\staging_q[5] ), .B(\staging_q[0] ), .C(\staging_q[3] ), 
         .D(\staging_q[4] ), .Z(n14)) /* synthesis lut_function=(A+(B+(C+(D)))) */ ;
    defparam i6_4_lut.init = 16'hfffe;
    LUT4 i2_2_lut (.A(staging_q[2]), .B(\staging_q[7] ), .Z(n10)) /* synthesis lut_function=(A+(B)) */ ;
    defparam i2_2_lut.init = 16'heeee;
    PFUMX i21_adj_133 (.BLUT(n8_adj_3219), .ALUT(n25730), .C0(ev_fall_N_2693), 
          .Z(n25209));
    
endmodule
