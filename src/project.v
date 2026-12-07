/*
 * Copyright (c) 2026 cider
 * SPDX-License-Identifier: Apache-2.0
 *
 * Kitchen e-ink 7-segment display for Tiny Tapeout (GF180 1x1).
 * Drives a 1.54" 200x200 e-paper panel (SSD1681) with no framebuffer,
 * computing pixels on the fly while streaming over SPI mode 0.
 *
 * Modes (ui_in[7]):
 *   1 = TEXT  : debounced KEY shifts 4-char ASCII buffer left and appends ui_in[6:0]
 *               (the lock compares the last LOCK_LEN typed characters)
 *   0 = TIMER : debounced KEY loads MM = ui_in[5:0] (0 -> 1), SS = 00 and counts down
 *               to 00:00 ("donE" + 2 kHz piezo alarm, auto-stops after 60 s or KEY).
 */

`default_nettype none
`timescale 1ns / 1ps

module tt_um_pcider_eink_kitchen #(
    parameter integer CLK_HZ       = 10_000_000,
    parameter integer TICKS_PER_MS = CLK_HZ / 1000, // 1 ms
    parameter integer DEBOUNCE_MS  = 20,            // 20 ms
    parameter integer SEC_MS       = 1000,          // 1 s (1000 ms)
    parameter integer RESET_MS     = 10,            // 10 ms
    parameter integer BUSY_TO_MS   = 5000,          // 5 s (5000 ms)
    parameter integer BUZZER_BIT   = 11             // ~2.4 kHz from ms_cnt[11] at 10 MHz
) (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // 10 MHz clock
    input  wire       rst_n     // active-low reset
);

    // -------------------------------------------------------------------------
    // Sized timing thresholds & free-running 1 ms prescaler
    // -------------------------------------------------------------------------
    localparam [13:0] MS_LAST      = TICKS_PER_MS - 1;
    localparam [4:0]  DEB_LAST     = DEBOUNCE_MS - 1;
    localparam [9:0]  SEC_LAST     = SEC_MS - 1;
    localparam [12:0] RESET_LAST   = RESET_MS - 1;
    localparam [12:0] BUSY_TO_LAST = BUSY_TO_MS - 1;

    reg [13:0] ms_cnt;
    wire       ms_tick = (ms_cnt == MS_LAST);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ms_cnt <= 14'd0;
        end else if (ms_tick) begin
            ms_cnt <= 14'd0;
        end else begin
            ms_cnt <= ms_cnt + 14'd1;
        end
    end

    // -------------------------------------------------------------------------
    // 2-FF synchronizers for asynchronous external inputs (KEY and BUSY)
    // -------------------------------------------------------------------------
    reg key_s1,  key_s2;
    reg busy_s1, busy_s2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            key_s1  <= 1'b0;
            key_s2  <= 1'b0;
            busy_s1 <= 1'b0;
            busy_s2 <= 1'b0;
        end else begin
            key_s1  <= uio_in[2];
            key_s2  <= key_s1;
            busy_s1 <= uio_in[6];
            busy_s2 <= busy_s1;
        end
    end

    // -------------------------------------------------------------------------
    // KEY debouncer (require stable level for DEBOUNCE_MS)
    // -------------------------------------------------------------------------
    reg       key_stable;
    reg       key_prev;
    reg [4:0] deb_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            key_stable <= 1'b0;
            key_prev   <= 1'b0;
            deb_cnt    <= 5'd0;
        end else begin
            key_prev <= key_stable;
            if (key_s2 == key_stable) begin
                deb_cnt <= 5'd0;
            end else if (ms_tick) begin
                if (deb_cnt == DEB_LAST) begin
                    key_stable <= key_s2;
                    deb_cnt    <= 5'd0;
                end else begin
                    deb_cnt <= deb_cnt + 5'd1;
                end
            end
        end
    end

    wire key_rise = key_stable && !key_prev;

    // -------------------------------------------------------------------------
    // Binary (0..63, 0->1) to BCD conversion for TIMER load
    // -------------------------------------------------------------------------
    wire [5:0] load_min_raw = (ui_in[5:0] == 6'd0) ? 6'd1 : ui_in[5:0];
    reg  [2:0] load_min_tens;
    reg  [5:0] load_min_rem;

    always @(*) begin
        if (load_min_raw >= 6'd60) begin
            load_min_tens = 3'd6;
            load_min_rem  = load_min_raw - 6'd60;
        end else if (load_min_raw >= 6'd50) begin
            load_min_tens = 3'd5;
            load_min_rem  = load_min_raw - 6'd50;
        end else if (load_min_raw >= 6'd40) begin
            load_min_tens = 3'd4;
            load_min_rem  = load_min_raw - 6'd40;
        end else if (load_min_raw >= 6'd30) begin
            load_min_tens = 3'd3;
            load_min_rem  = load_min_raw - 6'd30;
        end else if (load_min_raw >= 6'd20) begin
            load_min_tens = 3'd2;
            load_min_rem  = load_min_raw - 6'd20;
        end else if (load_min_raw >= 6'd10) begin
            load_min_tens = 3'd1;
            load_min_rem  = load_min_raw - 6'd10;
        end else begin
            load_min_tens = 3'd0;
            load_min_rem  = load_min_raw;
        end
    end

    wire [3:0] load_min_ones = load_min_rem[3:0];

    // -------------------------------------------------------------------------
    // TEXT buffer, TIMER countdown, ALARM, and display content selection
    // -------------------------------------------------------------------------
    localparam [1:0] DISP_TEXT  = 2'd0;
    localparam [1:0] DISP_TIMER = 2'd1;
    localparam [1:0] DISP_DONE  = 2'd2;

    reg [6:0]  text_buf0;
    reg [6:0]  text_buf1;
    reg [6:0]  text_buf2;
    reg [6:0]  text_buf3;
    reg        unlocked;

    reg [1:0]  disp_kind;
    reg        timer_running;
    reg        alarm_on;
    reg [2:0]  min_tens;
    reg [3:0]  min_ones;
    reg [2:0]  sec_tens;
    reg [3:0]  sec_ones;
    reg [9:0]  sec_cnt;

    // Next BCD value when decrementing timer by 10 seconds
    reg [2:0] nxt_min_tens;
    reg [3:0] nxt_min_ones;
    reg [2:0] nxt_sec_tens;

    always @(*) begin
        nxt_min_tens = min_tens;
        nxt_min_ones = min_ones;

        if (sec_tens != 3'd0) begin
            nxt_sec_tens = sec_tens - 3'd1;
        end else begin
            nxt_sec_tens = 3'd5;
            if (min_ones != 4'd0) begin
                nxt_min_ones = min_ones - 4'd1;
            end else begin
                nxt_min_ones = 4'd9;
                if (min_tens != 3'd0) begin
                    nxt_min_tens = min_tens - 3'd1;
                end
            end
        end
    end

    wire last_ten_sec = (min_tens == 3'd0) && (min_ones == 4'd0) && (sec_tens == 3'd1);

    // 1-second tick pulse (active when timer is running or alarm is active)
    wire sec_tick = (timer_running || alarm_on) && ms_tick && (sec_cnt == SEC_LAST);
    wire ten_sec_tick = timer_running && sec_tick && (sec_ones == 4'd9);

    // Redraw request pulse
    wire redraw_req = (key_rise && !alarm_on) || ten_sec_tick;

    // Lock history: the last LOCK_LEN typed characters are text_buf0..3 plus
    // LOCK_LEN-4 older ones in lock_hist (oldest in the MSBs). LOCK_LEN must
    // match the lock_core ports c0..c4 generated by tools/gen_lock.py.
    localparam integer LOCK_LEN  = 5;
    localparam integer HIST_BITS = 7 * (LOCK_LEN - 4);

    reg  [HIST_BITS-1:0]   lock_hist;
    wire [HIST_BITS+6:0]   lock_hist_next = {lock_hist, text_buf0};
    wire [7*LOCK_LEN-1:0]  lock_code = {lock_hist, text_buf0, text_buf1, text_buf2, text_buf3};
    wire                   text_shift = key_rise && !alarm_on && ui_in[7];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lock_hist <= {(LOCK_LEN - 4){7'h20}};
        end else if (text_shift) begin
            lock_hist <= lock_hist_next[HIST_BITS-1:0];
        end
    end

    wire       lock_match;
    wire [6:0] flag0;
    wire [6:0] flag1;
    wire [6:0] flag2;
    wire [6:0] flag3;

    lock_core u_lock (
        .c0   (lock_code[34:28]),
        .c1   (lock_code[27:21]),
        .c2   (lock_code[20:14]),
        .c3   (lock_code[13:7]),
        .c4   (lock_code[6:0]),
        .match(lock_match),
        .flag0(flag0),
        .flag1(flag1),
        .flag2(flag2),
        .flag3(flag3)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            text_buf0     <= 7'h20;
            text_buf1     <= 7'h20;
            text_buf2     <= 7'h20;
            text_buf3     <= 7'h20;
            unlocked      <= 1'b0;
            disp_kind     <= DISP_TEXT;
            timer_running <= 1'b0;
            alarm_on      <= 1'b0;
            min_tens      <= 3'd0;
            min_ones      <= 4'd0;
            sec_tens      <= 3'd0;
            sec_ones      <= 4'd0;
            sec_cnt       <= 10'd0;
        end else begin
            // Latch lock status once the last LOCK_LEN chars match; cleared only by rst_n
            if (lock_match) begin
                unlocked <= 1'b1;
            end

            // 1-second millisecond counter
            if (!(timer_running || alarm_on)) begin
                sec_cnt <= 10'd0;
            end else if (ms_tick) begin
                if (sec_cnt == SEC_LAST) begin
                    sec_cnt <= 10'd0;
                end else begin
                    sec_cnt <= sec_cnt + 10'd1;
                end
            end

            // KEY press handling
            if (key_rise) begin
                if (alarm_on) begin
                    // Silence active alarm
                    alarm_on  <= 1'b0;
                end else if (ui_in[7]) begin
                    // TEXT mode: shift left and append ui_in[6:0]
                    text_buf0 <= text_buf1;
                    text_buf1 <= text_buf2;
                    text_buf2 <= text_buf3;
                    text_buf3 <= ui_in[6:0];
                    disp_kind <= DISP_TEXT;
                end else begin
                    // TIMER mode: load MM:00, start countdown
                    min_tens      <= load_min_tens;
                    min_ones      <= load_min_ones;
                    sec_tens      <= 3'd0;
                    sec_ones      <= 4'd0;
                    timer_running <= 1'b1;
                    alarm_on      <= 1'b0;
                            sec_cnt       <= 10'd0;
                    disp_kind     <= DISP_TIMER;
                end
            end else if (timer_running && sec_tick) begin
                // Countdown 1 second (update displayed 10s digits every 10th second)
                if (sec_ones != 4'd9) begin
                    sec_ones <= sec_ones + 4'd1;
                end else begin
                    sec_ones <= 4'd0;
                    min_tens <= nxt_min_tens;
                    min_ones <= nxt_min_ones;
                    sec_tens <= nxt_sec_tens;
                    if (last_ten_sec) begin
                        timer_running <= 1'b0;
                        alarm_on      <= 1'b1;
                        sec_tens      <= 3'd0;
                        disp_kind     <= DISP_DONE;
                    end
                end
            end else if (alarm_on && sec_tick) begin
                // Auto-stop alarm after 60 s
                if ((sec_tens == 3'd5) && (sec_ones == 4'd9)) begin
                    alarm_on <= 1'b0;
                end else if (sec_ones == 4'd9) begin
                    sec_ones <= 4'd0;
                    sec_tens <= sec_tens + 3'd1;
                end else begin
                    sec_ones <= sec_ones + 4'd1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Piezo buzzer (~2-2.4 kHz from prescaler bit while alarm_on)
    // -------------------------------------------------------------------------
    wire buz_out = alarm_on && ms_cnt[BUZZER_BIT];

    // -------------------------------------------------------------------------
    // SSD1681 Command ROM (30 entries: {dc, cs_end, byte})
    // -------------------------------------------------------------------------
    reg [4:0] cmd_idx;
    reg [9:0] rom_entry;

    always @(*) begin
        case (cmd_idx)
            5'd0:  rom_entry = {1'b0, 1'b1, 8'h12}; // SW reset
            5'd1:  rom_entry = {1'b0, 1'b1, 8'h01}; // Driver output control
            5'd2:  rom_entry = {1'b1, 1'b0, 8'hC7}; //   MUX low (199)
            5'd3:  rom_entry = {1'b1, 1'b0, 8'h00}; //   MUX high
            5'd4:  rom_entry = {1'b1, 1'b1, 8'h00}; //   GD/SM/TB
            5'd5:  rom_entry = {1'b0, 1'b1, 8'h11}; // Data entry mode
            5'd6:  rom_entry = {1'b1, 1'b1, 8'h03}; //   X+, Y+
            5'd7:  rom_entry = {1'b0, 1'b1, 8'h44}; // Set RAM X window
            5'd8:  rom_entry = {1'b1, 1'b0, 8'h00}; //   X start = 0
            5'd9:  rom_entry = {1'b1, 1'b1, 8'h18}; //   X end = 24
            5'd10: rom_entry = {1'b0, 1'b1, 8'h45}; // Set RAM Y window
            5'd11: rom_entry = {1'b1, 1'b0, 8'h00}; //   Y start low = 0
            5'd12: rom_entry = {1'b1, 1'b0, 8'h00}; //   Y start high = 0
            5'd13: rom_entry = {1'b1, 1'b0, 8'hC7}; //   Y end low = 199
            5'd14: rom_entry = {1'b1, 1'b1, 8'h00}; //   Y end high = 0
            5'd15: rom_entry = {1'b0, 1'b1, 8'h3C}; // Border waveform
            5'd16: rom_entry = {1'b1, 1'b1, 8'h05}; //   VBD
            5'd17: rom_entry = {1'b0, 1'b1, 8'h18}; // Temp sensor control
            5'd18: rom_entry = {1'b1, 1'b1, 8'h80}; //   Internal sensor
            5'd19: rom_entry = {1'b0, 1'b1, 8'h4E}; // Set RAM X counter
            5'd20: rom_entry = {1'b1, 1'b1, 8'h00}; //   X = 0
            5'd21: rom_entry = {1'b0, 1'b1, 8'h4F}; // Set RAM Y counter
            5'd22: rom_entry = {1'b1, 1'b0, 8'h00}; //   Y low = 0
            5'd23: rom_entry = {1'b1, 1'b1, 8'h00}; //   Y high = 0
            5'd24: rom_entry = {1'b0, 1'b1, 8'h24}; // Write B/W RAM (5000 px follow)
            5'd25: rom_entry = {1'b0, 1'b1, 8'h22}; // Display update control 2
            5'd26: rom_entry = {1'b1, 1'b1, 8'hF7}; //   OTP LUT full update
            5'd27: rom_entry = {1'b0, 1'b1, 8'h20}; // Master activation
            5'd28: rom_entry = {1'b0, 1'b1, 8'h10}; // Deep sleep mode
            5'd29: rom_entry = {1'b1, 1'b1, 8'h01}; //   Mode 1
            default: rom_entry = {1'b0, 1'b1, 8'h00};
        endcase
    end

    wire       rom_dc     = rom_entry[9];
    wire       rom_cs_end = rom_entry[8];
    wire [7:0] rom_byte   = rom_entry[7:0];

    // -------------------------------------------------------------------------
    // On-the-fly pixel generator (1 pixel/clk -> 8 clk/byte, 0 framebuffer)
    // -------------------------------------------------------------------------
    reg [7:0]  pix_x;
    reg [7:0]  pix_y;
    reg        pix_in_x;
    reg [1:0]  pix_slot;
    reg [5:0]  pix_lx;
    reg        pix_in_y;
    reg [6:0]  pix_ly;
    reg        pix_last_sent;

    // Select active slot's ASCII code directly from live state via shared single LUT
    reg [6:0] cur_ascii;
    always @(*) begin
        case (disp_kind)
            DISP_TIMER: begin
                case (pix_slot)
                    2'd0: cur_ascii = {4'b0110, min_tens};
                    2'd1: cur_ascii = {3'b011,  min_ones};
                    2'd2: cur_ascii = {4'b0110, sec_tens};
                    2'd3: cur_ascii = 7'h30; // '0'
                endcase
            end
            DISP_DONE: begin
                case (pix_slot)
                    2'd0: cur_ascii = 7'h64; // 'd'
                    2'd1: cur_ascii = 7'h6F; // 'o'
                    2'd2: cur_ascii = 7'h6E; // 'n'
                    2'd3: cur_ascii = 7'h45; // 'E'
                endcase
            end
            default: begin // DISP_TEXT
                if (unlocked) begin
                    case (pix_slot)
                        2'd0: cur_ascii = flag0;
                        2'd1: cur_ascii = flag1;
                        2'd2: cur_ascii = flag2;
                        2'd3: cur_ascii = flag3;
                    endcase
                end else begin
                    case (pix_slot)
                        2'd0: cur_ascii = text_buf0;
                        2'd1: cur_ascii = text_buf1;
                        2'd2: cur_ascii = text_buf2;
                        2'd3: cur_ascii = text_buf3;
                    endcase
                end
            end
        endcase
    end

    wire [7:0] cur_glyph;
    ascii_7seg u_glyph (
        .ascii(cur_ascii),
        .seg  (cur_glyph)
    );

    // Geometry hit tests (inclusive ranges)
    wire border_hit = (pix_x <= 8'd1) || (pix_x >= 8'd198) ||
                      (pix_y <= 8'd1) || (pix_y >= 8'd198);

    wire colon_hit  = (disp_kind == DISP_TIMER) &&
                      (pix_x >= 8'd97) && (pix_x <= 8'd102) &&
                      (((pix_y >= 8'd72)  && (pix_y <= 8'd79)) ||
                       ((pix_y >= 8'd116) && (pix_y <= 8'd123)));

    wire x_left  = (pix_lx <= 6'd7);
    wire x_mid   = (pix_lx >= 6'd4)  && (pix_lx <= 6'd35);
    wire x_right = (pix_lx >= 6'd32) && (pix_lx <= 6'd39);
    wire x_err   = (pix_lx >= 6'd41) && (pix_lx <= 6'd46);

    wire y_a     = (pix_ly <= 7'd7);
    wire y_upper = (pix_ly >= 7'd4)  && (pix_ly <= 7'd47);
    wire y_mid   = (pix_ly >= 7'd44) && (pix_ly <= 7'd51);
    wire y_lower = (pix_ly >= 7'd48) && (pix_ly <= 7'd91);
    wire y_d     = (pix_ly >= 7'd88); // pix_ly <= 95 guaranteed by pix_in_y
    wire y_err   = (pix_ly >= 7'd90);

    wire seg_hit = pix_in_x && pix_in_y && (
        (cur_glyph[0] && x_mid   && y_a)     ||
        (cur_glyph[1] && x_right && y_upper) ||
        (cur_glyph[2] && x_right && y_lower) ||
        (cur_glyph[3] && x_mid   && y_d)     ||
        (cur_glyph[4] && x_left  && y_lower) ||
        (cur_glyph[5] && x_left  && y_upper) ||
        (cur_glyph[6] && x_mid   && y_mid)   ||
        (cur_glyph[7] && x_err   && y_err)
    );

    wire pix_val = ~(border_hit || colon_hit || seg_hit); // 1 = white, 0 = black

    // -------------------------------------------------------------------------
    // SSD1681 Controller FSM + SPI Mode 0 Master (SCK = clk/4)
    // -------------------------------------------------------------------------
    localparam [3:0] S_IDLE          = 4'd0;
    localparam [3:0] S_RST_LOW       = 4'd1;
    localparam [3:0] S_RST_HIGH      = 4'd2;
    localparam [3:0] S_WAIT_BUSY_RST = 4'd3;
    localparam [3:0] S_SEND_CMD      = 4'd4;
    localparam [3:0] S_CMD_WAIT      = 4'd5;
    localparam [3:0] S_CMD_GAP       = 4'd6;
    localparam [3:0] S_SETTLE_SW     = 4'd7;
    localparam [3:0] S_WAIT_BUSY_SW  = 4'd8;
    localparam [3:0] S_PIX_PRE       = 4'd9;
    localparam [3:0] S_PIX_STREAM    = 4'd10;
    localparam [3:0] S_PIX_DONE      = 4'd11;
    localparam [3:0] S_SETTLE_ACT    = 4'd12;
    localparam [3:0] S_WAIT_BUSY_ACT = 4'd13;

    localparam [1:0] SPI_IDLE  = 2'd0;
    localparam [1:0] SPI_SHIFT = 2'd1;
    localparam [1:0] SPI_HOLD  = 2'd2;
    localparam [1:0] SPI_GAP   = 2'd3;

    reg [3:0]  fsm_state;
    reg        redraw_pending;
    reg [12:0] wait_cnt;
    reg        rstb_r;
    reg        cur_cs_end;

    reg [1:0]  spi_state;
    reg [1:0]  spi_div;
    reg [2:0]  spi_bit;
    reg [7:0]  spi_shift;
    reg        sck_r;
    reg        cs_n_r;
    reg        dc_r;

    wire start_redraw  = (fsm_state == S_IDLE) && redraw_pending;
    wire spi_byte_done = (spi_state == SPI_SHIFT) && (spi_bit == 3'd7) && (spi_div == 2'd3);
    wire pix_bit_edge  = (spi_state == SPI_SHIFT) && (spi_div == 2'd3);
    wire pix_adv       = (fsm_state == S_PIX_PRE) || ((fsm_state == S_PIX_STREAM) && pix_bit_edge && !pix_last_sent);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fsm_state      <= S_IDLE;
            redraw_pending <= 1'b1; // draw initial blank frame after reset
            wait_cnt       <= 13'd0;
            rstb_r         <= 1'b1;
            cmd_idx        <= 5'd0;
            cur_cs_end     <= 1'b1;

            spi_state      <= SPI_IDLE;
            spi_div        <= 2'd0;
            spi_bit        <= 3'd0;
            spi_shift      <= 8'd0;
            sck_r          <= 1'b0;
            cs_n_r         <= 1'b1;
            dc_r           <= 1'b0;

            pix_x          <= 8'd0;
            pix_y          <= 8'd0;
            pix_in_x       <= 1'b0;
            pix_slot       <= 2'd0;
            pix_lx         <= 6'd0;
            pix_in_y       <= 1'b0;
            pix_ly         <= 7'd0;
            pix_last_sent  <= 1'b0;
        end else begin
            // Latch redraw requests so they are never lost
            if (redraw_req) begin
                redraw_pending <= 1'b1;
            end else if (start_redraw) begin
                redraw_pending <= 1'b0;
            end

            // -----------------------------------------------------------------
            // Pixel generator step (runs 8 clocks to build 1 byte)
            // -----------------------------------------------------------------
            if (pix_adv) begin

                if (pix_x == 8'd199) begin
                    pix_x    <= 8'd0;
                    pix_in_x <= 1'b0;
                    pix_slot <= 2'd0;
                    pix_lx   <= 6'd0;
                    pix_y    <= pix_y + 8'd1;
                    if (pix_y == 8'd51) begin
                        pix_in_y <= 1'b1;
                        pix_ly   <= 7'd0;
                    end else if (pix_y == 8'd147) begin
                        pix_in_y <= 1'b0;
                        pix_ly   <= 7'd0;
                    end else if (pix_in_y) begin
                        pix_ly <= pix_ly + 7'd1;
                    end
                end else begin
                    pix_x <= pix_x + 8'd1;
                    if (pix_x == 8'd7) begin
                        pix_in_x <= 1'b1;
                        pix_slot <= 2'd0;
                        pix_lx   <= 6'd0;
                    end else if (pix_in_x) begin
                        if (pix_lx == 6'd47) begin
                            pix_lx   <= 6'd0;
                            pix_slot <= pix_slot + 2'd1;
                        end else begin
                            pix_lx <= pix_lx + 6'd1;
                        end
                    end
                end

            end

            // -----------------------------------------------------------------
            // SPI Mode 0 TX Engine
            // -----------------------------------------------------------------
            case (spi_state)
                SPI_IDLE: begin
                    sck_r  <= 1'b0;
                    cs_n_r <= 1'b1;
                end

                SPI_SHIFT: begin
                    if (spi_div == 2'd0) begin
                        sck_r   <= 1'b0;
                        spi_div <= 2'd1;
                    end else if (spi_div == 2'd1) begin
                        sck_r   <= 1'b1; // rising edge next cycle
                        spi_div <= 2'd2;
                    end else if (spi_div == 2'd2) begin
                        sck_r   <= 1'b1;
                        spi_div <= 2'd3;
                    end else begin
                        // spi_div == 2'd3: falling edge next cycle
                        sck_r   <= 1'b0;
                        spi_div <= 2'd0;
                        if (spi_bit != 3'd7) begin
                            spi_bit   <= spi_bit + 3'd1;
                            spi_shift <= {spi_shift[6:0], 1'b0};
                        end else begin
                            // Byte finished; FSM below decides whether to chain next byte or end CS
                            spi_bit <= 3'd0;
                        end
                    end
                end

                SPI_HOLD: begin
                    sck_r  <= 1'b0;
                    cs_n_r <= 1'b0;
                    if (spi_div == 2'd1) begin
                        cs_n_r    <= 1'b1;
                        spi_div   <= 2'd0;
                        spi_state <= SPI_GAP;
                    end else begin
                        spi_div <= spi_div + 2'd1;
                    end
                end

                SPI_GAP: begin
                    sck_r  <= 1'b0;
                    cs_n_r <= 1'b1;
                    if (spi_div == 2'd1) begin
                        spi_div   <= 2'd0;
                        spi_state <= SPI_IDLE;
                    end else begin
                        spi_div <= spi_div + 2'd1;
                    end
                end
            endcase

            // -----------------------------------------------------------------
            // SSD1681 Main Redraw FSM
            // -----------------------------------------------------------------
            case (fsm_state)
                S_IDLE: begin
                    rstb_r <= 1'b1;
                    if (redraw_pending) begin
                        rstb_r    <= 1'b0;
                        wait_cnt  <= 13'd0;
                        fsm_state <= S_RST_LOW;
                    end
                end

                S_RST_LOW: begin
                    rstb_r <= 1'b0;
                    if (ms_tick) begin
                        if (wait_cnt == RESET_LAST) begin
                            rstb_r    <= 1'b1;
                            wait_cnt  <= 13'd0;
                            fsm_state <= S_RST_HIGH;
                        end else begin
                            wait_cnt <= wait_cnt + 13'd1;
                        end
                    end
                end

                S_RST_HIGH: begin
                    rstb_r <= 1'b1;
                    if (ms_tick) begin
                        if (wait_cnt == RESET_LAST) begin
                            wait_cnt  <= 13'd0;
                            fsm_state <= S_WAIT_BUSY_RST;
                        end else begin
                            wait_cnt <= wait_cnt + 13'd1;
                        end
                    end
                end

                S_WAIT_BUSY_RST: begin
                    if (!busy_s2 || (ms_tick && (wait_cnt == BUSY_TO_LAST))) begin
                        wait_cnt  <= 13'd0;
                        cmd_idx   <= 5'd0;
                        fsm_state <= S_SEND_CMD;
                    end else if (ms_tick) begin
                        wait_cnt <= wait_cnt + 13'd1;
                    end
                end

                S_SEND_CMD: begin
                    if (spi_state == SPI_IDLE) begin
                        dc_r       <= rom_dc;
                        cs_n_r     <= 1'b0;
                        sck_r      <= 1'b0;
                        spi_div    <= 2'd0;
                        spi_bit    <= 3'd0;
                        spi_shift  <= rom_byte;
                        cur_cs_end <= rom_cs_end;
                        cmd_idx    <= cmd_idx + 5'd1;
                        spi_state  <= SPI_SHIFT;
                        fsm_state  <= S_CMD_WAIT;
                    end
                end

                S_CMD_WAIT: begin
                    if (spi_byte_done) begin
                        if (!cur_cs_end) begin
                            // Chain next parameter byte in same CS-low group
                            spi_shift  <= rom_byte;
                            cur_cs_end <= rom_cs_end;
                            cmd_idx    <= cmd_idx + 5'd1;
                        end else begin
                            spi_state <= SPI_HOLD;
                            fsm_state <= S_CMD_GAP;
                        end
                    end
                end

                S_CMD_GAP: begin
                    if (spi_state == SPI_IDLE) begin
                        if (cmd_idx == 5'd1) begin
                            // Just finished 0x12 SW reset
                            wait_cnt  <= 13'd0;
                            fsm_state <= S_SETTLE_SW;
                        end else if (cmd_idx == 5'd25) begin
                            // Just finished 0x24 Write RAM cmd; start pixel stream
                            pix_x          <= 8'd0;
                            pix_y          <= 8'd0;
                            pix_in_x       <= 1'b0;
                            pix_slot       <= 2'd0;
                            pix_lx         <= 6'd0;
                            pix_in_y       <= 1'b0;
                            pix_ly         <= 7'd0;
                            pix_last_sent  <= 1'b0;
                            fsm_state      <= S_PIX_PRE;
                        end else if (cmd_idx == 5'd28) begin
                            // Just finished 0x20 Master Activation
                            wait_cnt  <= 13'd0;
                            fsm_state <= S_SETTLE_ACT;
                        end else if (cmd_idx == 5'd30) begin
                            // Just finished 0x10 0x01 Deep Sleep
                            fsm_state <= S_IDLE;
                        end else begin
                            fsm_state <= S_SEND_CMD;
                        end
                    end
                end

                S_SETTLE_SW: begin
                    if (ms_tick) begin
                        if (wait_cnt == 13'd1) begin
                            wait_cnt  <= 13'd0;
                            fsm_state <= S_WAIT_BUSY_SW;
                        end else begin
                            wait_cnt <= wait_cnt + 13'd1;
                        end
                    end
                end

                S_WAIT_BUSY_SW: begin
                    if (!busy_s2 || (ms_tick && (wait_cnt == BUSY_TO_LAST))) begin
                        wait_cnt  <= 13'd0;
                        fsm_state <= S_SEND_CMD;
                    end else if (ms_tick) begin
                        wait_cnt <= wait_cnt + 13'd1;
                    end
                end

                S_PIX_PRE: begin
                    dc_r          <= 1'b1;
                    cs_n_r        <= 1'b0;
                    sck_r         <= 1'b0;
                    spi_div       <= 2'd0;
                    spi_bit       <= 3'd0;
                    spi_shift     <= {pix_val, 7'd0};
                    spi_state     <= SPI_SHIFT;
                    pix_last_sent <= 1'b0;
                    fsm_state     <= S_PIX_STREAM;
                end

                S_PIX_STREAM: begin
                    if (pix_bit_edge) begin
                        if ((spi_bit == 3'd7) && pix_last_sent) begin
                            spi_state <= SPI_HOLD;
                            fsm_state <= S_PIX_DONE;
                        end else begin
                            spi_shift     <= {pix_val, 7'd0};
                            pix_last_sent <= (pix_x == 8'd199) && (pix_y == 8'd199);
                        end
                    end
                end

                S_PIX_DONE: begin
                    if (spi_state == SPI_IDLE) begin
                        fsm_state <= S_SEND_CMD;
                    end
                end

                S_SETTLE_ACT: begin
                    if (ms_tick) begin
                        if (wait_cnt == 13'd1) begin
                            wait_cnt  <= 13'd0;
                            fsm_state <= S_WAIT_BUSY_ACT;
                        end else begin
                            wait_cnt <= wait_cnt + 13'd1;
                        end
                    end
                end

                S_WAIT_BUSY_ACT: begin
                    if (!busy_s2 || (ms_tick && (wait_cnt == BUSY_TO_LAST))) begin
                        wait_cnt  <= 13'd0;
                        fsm_state <= S_SEND_CMD;
                    end else if (ms_tick) begin
                        wait_cnt <= wait_cnt + 13'd1;
                    end
                end

                default: begin
                    fsm_state <= S_IDLE;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Top-level I/O assignments
    // -------------------------------------------------------------------------
    wire panel_busy = (fsm_state != S_IDLE);

    assign uo_out  = {3'b000, unlocked, panel_busy, alarm_on, timer_running, buz_out};

    // uio: [7]=D/C, [6]=BUSY(in), [5]=RSTB, [4]=SRCS(1), [3]=SCK, [2]=KEY(in), [1]=MOSI, [0]=ECS
    assign uio_out = {dc_r, 1'b0, rstb_r, 1'b1, sck_r, 1'b0, spi_shift[7], cs_n_r};
    assign uio_oe  = 8'b1011_1011;

    // Prevent unused-input warnings
    wire _unused = &{ena, uio_in[7], uio_in[5:3], uio_in[1:0], 1'b0};

endmodule
