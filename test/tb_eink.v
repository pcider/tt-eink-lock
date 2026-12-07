`default_nettype none
`timescale 1ns / 1ps

`ifndef LOCK_N
`include "lock_params.vh"
`endif

module tb_eink;

    // Fast timing parameters for simulation
    localparam integer CLK_HZ       = 10_000_000;
    localparam integer TICKS_PER_MS = 20;           // 10 s = 200,000 clks (> ~162k clks/frame)
    localparam integer DEBOUNCE_MS  = 20;
    localparam integer BUZZER_BIT   = 2;

    // DUT signals
    reg        clk;
    reg        rst_n;
    reg        ena;
    reg  [7:0] ui_in;
    reg  [7:0] uio_in;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    // Decoded DUT pins
    wire ecs    = uio_out[0];
    wire mosi   = uio_out[1];
    wire sck    = uio_out[3];
    wire srcs   = uio_out[4];
    wire rstb   = uio_out[5];
    wire dc     = uio_out[7];

    wire buzzer      = uo_out[0];
    wire timer_run   = uo_out[1];
    wire alarm_out   = uo_out[2];
    wire panel_busy  = uo_out[3];
    wire lock_status = uo_out[4];

    reg  key_drv;
    reg  busy_drv;

    always @(*) begin
        uio_in = 8'h00;
        uio_in[2] = key_drv;
        uio_in[6] = busy_drv;
    end

    tt_um_pcider_eink_kitchen #(
        .CLK_HZ      (CLK_HZ),
        .TICKS_PER_MS(TICKS_PER_MS),
        .DEBOUNCE_MS (DEBOUNCE_MS),
        .BUZZER_BIT  (BUZZER_BIT)
    ) dut (
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );

    // 10 MHz clock (100 ns period)
    initial clk = 1'b0;
    always #50 clk = ~clk;

    // =========================================================================
    // SSD1681 Behavioral Model & Protocol Checker
    // =========================================================================
    reg [7:0] ram [0:199][0:24]; // 200 rows x 25 bytes (1=white, 0=black)

    reg [2:0]  entry_mode;
    reg [7:0]  ram_x_start, ram_x_end;
    reg [15:0] ram_y_start, ram_y_end;
    reg [7:0]  ram_x;
    reg [15:0] ram_y;

    reg        has_cmd;
    reg [7:0]  cur_cmd;
    integer    cmd_data_cnt;
    reg [7:0]  cmd_data_buf [0:7];

    reg        deep_sleep_seen;
    reg        need_deep_sleep;
    reg        pending_busy_sw;
    reg        pending_busy_act;
    integer    busy_cnt;

    reg [2:0]  spi_bit_cnt;
    reg [7:0]  spi_shift_rx;
    reg        spi_dc_latched;

    reg        prev_sck;
    reg        prev_ecs;
    reg        prev_rstb;

    integer    frame_count;
    integer    err_count;
    integer    spi_busy_err_logged;
    integer    cmd_count_total;
    integer    deep_sleep_count;

    // Task to validate the completed command's data byte count and arguments
    task automatic check_completed_cmd;
        begin
            if (!has_cmd) begin
                // nothing to check
            end else begin
                case (cur_cmd)
                    8'h12: begin
                        if (cmd_data_cnt != 0) begin
                            $display("ERROR [SSD1681]: cmd 0x12 expected 0 data bytes, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h20: begin
                        if (cmd_data_cnt != 0) begin
                            $display("ERROR [SSD1681]: cmd 0x20 expected 0 data bytes, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h01: begin
                        if (cmd_data_cnt != 3) begin
                            $display("ERROR [SSD1681]: cmd 0x01 expected 3 data bytes, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h11: begin
                        if (cmd_data_cnt != 1) begin
                            $display("ERROR [SSD1681]: cmd 0x11 expected 1 data byte, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h44: begin
                        if (cmd_data_cnt != 2) begin
                            $display("ERROR [SSD1681]: cmd 0x44 expected 2 data bytes, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h45: begin
                        if (cmd_data_cnt != 4) begin
                            $display("ERROR [SSD1681]: cmd 0x45 expected 4 data bytes, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h3C: begin
                        if (cmd_data_cnt != 1) begin
                            $display("ERROR [SSD1681]: cmd 0x3C expected 1 data byte, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h18: begin
                        if (cmd_data_cnt != 1) begin
                            $display("ERROR [SSD1681]: cmd 0x18 expected 1 data byte, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h4E: begin
                        if (cmd_data_cnt != 1) begin
                            $display("ERROR [SSD1681]: cmd 0x4E expected 1 data byte, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h4F: begin
                        if (cmd_data_cnt != 2) begin
                            $display("ERROR [SSD1681]: cmd 0x4F expected 2 data bytes, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h24: begin
                        if (cmd_data_cnt != 5000) begin
                            $display("ERROR [SSD1681]: cmd 0x24 expected 5000 pixel bytes, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h22: begin
                        if (cmd_data_cnt != 1) begin
                            $display("ERROR [SSD1681]: cmd 0x22 expected 1 data byte, got %0d", cmd_data_cnt);
                            err_count = err_count + 1;
                        end
                    end
                    8'h10: begin
                        if (cmd_data_cnt != 1 || cmd_data_buf[0] !== 8'h01) begin
                            $display("ERROR [SSD1681]: cmd 0x10 expected 1 data byte 0x01, got cnt=%0d val=0x%02x",
                                     cmd_data_cnt, cmd_data_buf[0]);
                            err_count = err_count + 1;
                        end else begin
                            deep_sleep_seen  = 1'b1;
                            need_deep_sleep  = 1'b0;
                            deep_sleep_count = deep_sleep_count + 1;
                        end
                    end
                    default: begin
                        $display("ERROR [SSD1681]: unexpected command 0x%02x", cur_cmd);
                        err_count = err_count + 1;
                    end
                endcase
            end
        end
    endtask

    // Task to dump 200x200 RAM as ASCII PBM (P1; 1 = black, 0 = white)
    task automatic dump_pbm(input integer fnum);
        integer fd, y, xb, b;
        reg [1023:0] fname;
        reg [7:0] pbyte;
        begin
            $sformat(fname, "test/out/frame_%0d.pbm", fnum);
            fd = $fopen(fname, "w");
            if (fd == 0) begin
                $display("ERROR [TB]: failed to open %0s for writing", fname);
                err_count = err_count + 1;
            end else begin
                $fwrite(fd, "P1\n200 200\n");
                for (y = 0; y < 200; y = y + 1) begin
                    for (xb = 0; xb < 25; xb = xb + 1) begin
                        pbyte = ram[y][xb];
                        for (b = 7; b >= 0; b = b - 1) begin
                            // Panel bit 1=white, 0=black -> PBM 0=white, 1=black
                            if (pbyte[b] == 1'b0)
                                $fwrite(fd, "1");
                            else
                                $fwrite(fd, "0");
                        end
                    end
                    $fwrite(fd, "\n");
                end
                $fclose(fd);
                $display("[SSD1681] Dumped frame %0d -> %0s (time=%0t)", fnum, fname, $time);
            end
        end
    endtask

    // Process a received SPI byte
    task automatic process_spi_byte(input [7:0] rbyte, input rdc);
        begin
            if (rdc == 1'b0) begin
                // Command byte: first validate previous command
                check_completed_cmd();
                has_cmd      = 1'b1;
                cur_cmd      = rbyte;
                cmd_data_cnt = 0;
                cmd_data_buf[0] = 8'h00;
                cmd_count_total = cmd_count_total + 1;

                if (rbyte == 8'h12) begin
                    // SW reset restores POR registers and triggers BUSY after CS high
                    entry_mode      = 3'b011;
                    ram_x_start     = 8'h00;
                    ram_x_end       = 8'h18;
                    ram_y_start     = 16'h0000;
                    ram_y_end       = 16'h00C7;
                    ram_x           = 8'h00;
                    ram_y           = 16'h0000;
                    pending_busy_sw = 1'b1;
                end else if (rbyte == 8'h20) begin
                    // Master activation: dump frame and trigger BUSY after CS high
                    dump_pbm(frame_count);
                    frame_count      = frame_count + 1;
                    pending_busy_act = 1'b1;
                    need_deep_sleep  = 1'b1;
                end
            end else begin
                // Data byte
                if (!has_cmd) begin
                    $display("ERROR [SSD1681]: data byte 0x%02x received with no prior command", rbyte);
                    err_count = err_count + 1;
                end else begin
                    if (cur_cmd == 8'h12 || cur_cmd == 8'h20) begin
                        $display("ERROR [SSD1681]: data byte 0x%02x received for no-data cmd 0x%02x", rbyte, cur_cmd);
                        err_count = err_count + 1;
                    end

                    if (cmd_data_cnt < 8) begin
                        cmd_data_buf[cmd_data_cnt] = rbyte;
                    end

                    // Apply command effects
                    case (cur_cmd)
                        8'h11: begin
                            if (cmd_data_cnt == 0) entry_mode = rbyte[2:0];
                        end
                        8'h44: begin
                            if (cmd_data_cnt == 0) ram_x_start = rbyte;
                            else if (cmd_data_cnt == 1) ram_x_end = rbyte;
                        end
                        8'h45: begin
                            if (cmd_data_cnt == 0) ram_y_start[7:0]  = rbyte;
                            else if (cmd_data_cnt == 1) ram_y_start[15:8] = rbyte;
                            else if (cmd_data_cnt == 2) ram_y_end[7:0]    = rbyte;
                            else if (cmd_data_cnt == 3) ram_y_end[15:8]   = rbyte;
                        end
                        8'h4E: begin
                            if (cmd_data_cnt == 0) ram_x = rbyte;
                        end
                        8'h4F: begin
                            if (cmd_data_cnt == 0) ram_y[7:0]  = rbyte;
                            else if (cmd_data_cnt == 1) ram_y[15:8] = rbyte;
                        end
                        8'h24: begin
                            if (ram_y < 16'd200 && ram_x < 8'd25) begin
                                ram[ram_y][ram_x] = rbyte;
                            end else begin
                                $display("ERROR [SSD1681]: RAM write out of range x=%0d y=%0d", ram_x, ram_y);
                                err_count = err_count + 1;
                            end
                            // Auto-increment address honouring 0x11 (entry_mode) and 0x44/0x45 windows
                            if (entry_mode[2] == 1'b0) begin
                                // X-major
                                if (entry_mode[0] == 1'b1) begin
                                    if (ram_x == ram_x_end) begin
                                        ram_x = ram_x_start;
                                        if (entry_mode[1] == 1'b1)
                                            ram_y = (ram_y == ram_y_end) ? ram_y_start : (ram_y + 16'd1);
                                        else
                                            ram_y = (ram_y == ram_y_start) ? ram_y_end : (ram_y - 16'd1);
                                    end else begin
                                        ram_x = ram_x + 8'd1;
                                    end
                                end else begin
                                    if (ram_x == ram_x_start) begin
                                        ram_x = ram_x_end;
                                        if (entry_mode[1] == 1'b1)
                                            ram_y = (ram_y == ram_y_end) ? ram_y_start : (ram_y + 16'd1);
                                        else
                                            ram_y = (ram_y == ram_y_start) ? ram_y_end : (ram_y - 16'd1);
                                    end else begin
                                        ram_x = ram_x - 8'd1;
                                    end
                                end
                            end else begin
                                // Y-major
                                if (entry_mode[1] == 1'b1) begin
                                    if (ram_y == ram_y_end) begin
                                        ram_y = ram_y_start;
                                        if (entry_mode[0] == 1'b1)
                                            ram_x = (ram_x == ram_x_end) ? ram_x_start : (ram_x + 8'd1);
                                        else
                                            ram_x = (ram_x == ram_x_start) ? ram_x_end : (ram_x - 8'd1);
                                    end else begin
                                        ram_y = ram_y + 16'd1;
                                    end
                                end else begin
                                    if (ram_y == ram_y_start) begin
                                        ram_y = ram_y_end;
                                        if (entry_mode[0] == 1'b1)
                                            ram_x = (ram_x == ram_x_end) ? ram_x_start : (ram_x + 8'd1);
                                        else
                                            ram_x = (ram_x == ram_x_start) ? ram_x_end : (ram_x - 8'd1);
                                    end else begin
                                        ram_y = ram_y - 16'd1;
                                    end
                                end
                            end
                        end
                        default: ;
                    endcase

                    cmd_data_cnt = cmd_data_cnt + 1;
                end
            end
        end
    endtask

    // Initialize SSD1681 RAM and model state
    integer iy, ix;
    initial begin
        for (iy = 0; iy < 200; iy = iy + 1)
            for (ix = 0; ix < 25; ix = ix + 1)
                ram[iy][ix] = 8'hFF;
        entry_mode          = 3'b011;
        ram_x_start         = 8'h00;
        ram_x_end           = 8'h18;
        ram_y_start         = 16'h0000;
        ram_y_end           = 16'h00C7;
        ram_x               = 8'h00;
        ram_y               = 16'h0000;
        has_cmd             = 1'b0;
        cur_cmd             = 8'h00;
        cmd_data_cnt        = 0;
        deep_sleep_seen     = 1'b0;
        need_deep_sleep     = 1'b0;
        pending_busy_sw     = 1'b0;
        pending_busy_act    = 1'b0;
        busy_cnt            = 0;
        busy_drv            = 1'b0;
        spi_bit_cnt         = 3'd0;
        spi_shift_rx        = 8'h00;
        spi_dc_latched      = 1'b0;
        prev_sck            = 1'b0;
        prev_ecs            = 1'b1;
        prev_rstb           = 1'b1;
        frame_count         = 0;
        err_count           = 0;
        spi_busy_err_logged = 0;
        cmd_count_total     = 0;
        deep_sleep_count    = 0;
    end

    // Synchronous sampling of DUT SPI & control pins
    always @(posedge clk) begin
        if (rst_n) begin
            // Static pin invariants
            if (uio_oe !== 8'b1011_1011) begin
                $display("ERROR [PIN]: uio_oe = %b, expected 10111011", uio_oe);
                err_count = err_count + 1;
            end
            if (srcs !== 1'b1) begin
                $display("ERROR [PIN]: SRCS (uio[4]) = %b, expected 1", srcs);
                err_count = err_count + 1;
            end
            if (uo_out[7:5] !== 3'b000) begin
                $display("ERROR [PIN]: uo[7:5] = %b, expected 000", uo_out[7:5]);
                err_count = err_count + 1;
            end

            // Check no SPI activity while BUSY is high
            if (busy_drv && (!ecs || sck)) begin
                if (spi_busy_err_logged < 10) begin
                    $display("ERROR [SSD1681]: SPI activity while BUSY=1 (ecs=%b sck=%b) at t=%0t", ecs, sck, $time);
                    spi_busy_err_logged = spi_busy_err_logged + 1;
                end
                err_count = err_count + 1;
            end

            // BUSY countdown
            if (busy_cnt > 0) begin
                busy_cnt = busy_cnt - 1;
                if (busy_cnt == 0) begin
                    busy_drv = 1'b0;
                end
            end

            // Hardware reset falling edge closes any prior command and wakes panel
            if (prev_rstb && !rstb) begin
                check_completed_cmd();
                if (need_deep_sleep) begin
                    $display("ERROR [SSD1681]: HW reset before deep sleep 0x10 0x01 after 0x20");
                    err_count = err_count + 1;
                end
                has_cmd          = 1'b0;
                cmd_data_cnt     = 0;
                deep_sleep_seen  = 1'b0;
                need_deep_sleep  = 1'b0;
                spi_bit_cnt      = 3'd0;
                pending_busy_sw  = 1'b0;
                pending_busy_act = 1'b0;
            end

            // SPI Mode 0 decode: sample MOSI & D/C on SCK rising edge while ECS=0
            if (!ecs && !prev_sck && sck) begin
                if (spi_bit_cnt == 3'd0) begin
                    spi_dc_latched = dc;
                end else if (dc !== spi_dc_latched) begin
                    $display("ERROR [SSD1681]: D/C changed mid-byte");
                    err_count = err_count + 1;
                end

                spi_shift_rx = {spi_shift_rx[6:0], mosi};
                if (spi_bit_cnt == 3'd7) begin
                    spi_bit_cnt = 3'd0;
                    process_spi_byte(spi_shift_rx, dc);
                end else begin
                    spi_bit_cnt = spi_bit_cnt + 3'd1;
                end
            end

            // ECS rising edge
            if (!prev_ecs && ecs) begin
                if (spi_bit_cnt != 3'd0) begin
                    $display("ERROR [SSD1681]: ECS rose mid-byte (bit_cnt=%0d)", spi_bit_cnt);
                    err_count = err_count + 1;
                    spi_bit_cnt = 3'd0;
                end
                if (pending_busy_sw) begin
                    pending_busy_sw = 1'b0;
                    busy_drv = 1'b1;
                    busy_cnt = 50;
                end else if (pending_busy_act) begin
                    pending_busy_act = 1'b0;
                    busy_drv = 1'b1;
                    busy_cnt = 100;
                end
            end

            prev_sck  <= sck;
            prev_ecs  <= ecs;
            prev_rstb <= rstb;
        end else begin
            prev_sck  <= 1'b0;
            prev_ecs  <= 1'b1;
            prev_rstb <= 1'b1;
        end
    end

    // =========================================================================
    // Helper Tasks for Scenario
    // =========================================================================
    task automatic wait_clks(input integer n);
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) @(posedge clk);
        end
    endtask

    task automatic wait_panel_idle(input integer max_clks);
        integer c;
        begin
            c = 0;
            // Wait a few cycles first so panel_busy has time to assert if triggered
            wait_clks(5);
            while (panel_busy && c < max_clks) begin
                @(posedge clk);
                c = c + 1;
            end
            if (panel_busy) begin
                $display("ERROR [TB]: timeout waiting for panel_busy to clear");
                err_count = err_count + 1;
            end
        end
    endtask

    task automatic press_key;
        begin
            // Brief bounce glitch (< DEBOUNCE_MS * TICKS_PER_MS) to verify debouncer rejects noise
            key_drv = 1'b1;
            wait_clks(3);
            key_drv = 1'b0;
            wait_clks(3);
            // Solid press (> DEBOUNCE_MS * TICKS_PER_MS)
            key_drv = 1'b1;
            wait_clks((DEBOUNCE_MS + 1) * TICKS_PER_MS + 12);
            key_drv = 1'b0;
            wait_clks((DEBOUNCE_MS + 1) * TICKS_PER_MS + 12);
        end
    endtask

    // =========================================================================
    // Lock model: the DUT unlocks once the last LOCK_N typed chars equal the
    // secret from tools/gen_lock.py; the panel shows the last 4 typed chars
    // (or the 4-char flag once unlocked).
    // =========================================================================
    localparam integer LOCK_N = `LOCK_N;

    reg [6:0] secret [0:7];
    reg [6:0] hist   [0:7];
    reg       exp_unlocked;
    integer   exp_frames;
    integer   mi;

    initial begin
        secret[0] = `LOCK_S0;
        secret[1] = `LOCK_S1;
        secret[2] = `LOCK_S2;
        secret[3] = `LOCK_S3;
`ifdef LOCK_S4
        secret[4] = `LOCK_S4;
`endif
`ifdef LOCK_S5
        secret[5] = `LOCK_S5;
`endif
`ifdef LOCK_S6
        secret[6] = `LOCK_S6;
`endif
`ifdef LOCK_S7
        secret[7] = `LOCK_S7;
`endif
        for (mi = 0; mi < 8; mi = mi + 1) hist[mi] = 7'h20;
        exp_unlocked = 1'b0;
        exp_frames   = 1;
    end

    // Type one char in TEXT mode, update the model and check frames + uo[4]
    task automatic type_char(input [6:0] ch);
        integer m;
        reg     hit;
        begin
            ui_in = {1'b1, ch};
            wait_clks(5);
            press_key();
            wait_panel_idle(250_000);

            for (m = 0; m < LOCK_N - 1; m = m + 1) hist[m] = hist[m + 1];
            hist[LOCK_N - 1] = ch;
            hit = 1'b1;
            for (m = 0; m < LOCK_N; m = m + 1)
                if (hist[m] !== secret[m]) hit = 1'b0;
            if (hit) exp_unlocked = 1'b1;
            exp_frames = exp_frames + 1;

            if (frame_count != exp_frames) begin
                $display("ERROR [TB]: expected %0d frames after char 0x%02h, got %0d",
                         exp_frames, ch, frame_count);
                err_count = err_count + 1;
            end
            if (lock_status !== exp_unlocked) begin
                $display("ERROR [TB]: lock_status=%b after char 0x%02h, expected %b",
                         lock_status, ch, exp_unlocked);
                err_count = err_count + 1;
            end
        end
    endtask

    task automatic expect_locked_model(input [8*24-1:0] where);
        begin
            if (exp_unlocked) begin
                $display("ERROR [TB]: test sequence unlocks the secret early (%0s); change the test words",
                         where);
                err_count = err_count + 1;
            end
        end
    endtask

    // =========================================================================
    // Main Test Scenario
    // =========================================================================
    integer buz_edges;
    reg     prev_buz;
    integer k;
    integer j;

    initial begin
        ena     = 1'b1;
        rst_n   = 1'b0;
        ui_in   = 8'h80; // TEXT mode
        key_drv = 1'b0;

        wait_clks(10);
        rst_n = 1'b1;

        // 1. Expect frame 0 (blank + border) right after reset
        $display("=== Phase 1: Post-reset blank frame ===");
        wait_panel_idle(250_000);
        if (frame_count != 1) begin
            $display("ERROR [TB]: expected 1 frame after reset, got %0d", frame_count);
            err_count = err_count + 1;
        end

        // 2. TEXT mode: enter 'E', 'G', 'G', 'S' (locked)
        $display("=== Phase 2: TEXT mode (E, G, G, S) ===");
        type_char(7'h45); // 'E'
        type_char(7'h47); // 'G'
        type_char(7'h47); // 'G'
        type_char(7'h53); // 'S'
        expect_locked_model("EGGS");

        // 2b. Wrong code: first LOCK_N-1 secret chars, last char wrong -> stays locked
        $display("=== Phase 2b: wrong code (last char wrong, %0d chars) ===", LOCK_N);
        for (j = 0; j < LOCK_N - 1; j = j + 1) type_char(secret[j]);
        type_char(secret[LOCK_N - 1] ^ 7'h01);
        expect_locked_model("wrong last char");

        // 2c. Wrong code: first char wrong, rest right. The panel then shows the
        // correct last 4 chars, but all LOCK_N chars count -> stays locked
        $display("=== Phase 2c: wrong code (first char wrong) ===");
        type_char(secret[0] ^ 7'h01);
        for (j = 1; j < LOCK_N; j = j + 1) type_char(secret[j]);
        expect_locked_model("wrong first char");
        if (lock_status !== 1'b0) begin
            $display("ERROR [TB]: unlocked with a wrong first char (only the last 4 matched)");
            err_count = err_count + 1;
        end

        // 2d. Correct code typed after other chars -> unlocks on the last char
        $display("=== Phase 2d: secret code after other chars ===");
        for (j = 0; j < LOCK_N - 1; j = j + 1) type_char(secret[j]);
        expect_locked_model("secret prefix");
        if (lock_status !== 1'b0) begin
            $display("ERROR [TB]: expected lock_status=0 before final secret char");
            err_count = err_count + 1;
        end
        type_char(secret[LOCK_N - 1]);
        if (!exp_unlocked || lock_status !== 1'b1) begin
            $display("ERROR [TB]: expected lock_status=1 after secret code");
            err_count = err_count + 1;
        end

        // Enter another character in TEXT mode: lock_status stays 1 and flag stays displayed
        type_char(7'h58); // 'X'
        if (lock_status !== 1'b1) begin
            $display("ERROR [TB]: expected lock_status=1 to remain latched after extra char");
            err_count = err_count + 1;
        end

        // 3. TIMER mode: ui[5:0] = 1 (1 minute) -- unchanged while unlocked
        $display("=== Phase 3: TIMER mode (1 minute countdown) ===");
        ui_in = {1'b0, 1'b0, 6'd1};
        wait_clks(5);
        press_key();

        if (timer_run !== 1'b1) begin
            $display("ERROR [TB]: expected timer_run=1 after KEY in TIMER mode");
            err_count = err_count + 1;
        end

        // Wait until timer reaches 00:00 (alarm_out asserts) and 'donE' frame finishes
        k = 0;
        while (!alarm_out && k < 1_500_000) begin
            @(posedge clk);
            k = k + 1;
        end
        if (!alarm_out) begin
            $display("ERROR [TB]: timeout waiting for alarm_out=1");
            err_count = err_count + 1;
        end
        if (timer_run !== 1'b0) begin
            $display("ERROR [TB]: expected timer_run=0 when alarm is on");
            err_count = err_count + 1;
        end

        // Wait for 'donE' frame to finish redrawing
        wait_panel_idle(250_000);

        if (frame_count != exp_frames + 7) begin
            $display("ERROR [TB]: expected %0d total frames, got %0d", exp_frames + 7, frame_count);
            err_count = err_count + 1;
        end
        if (lock_status !== 1'b1) begin
            $display("ERROR [TB]: expected lock_status=1 to persist through TIMER mode");
            err_count = err_count + 1;
        end

        // 4. Verify alarm_out==1 and buzzer toggles
        $display("=== Phase 4: Alarm & Buzzer check ===");
        if (alarm_out !== 1'b1) begin
            $display("ERROR [TB]: expected alarm_out=1 after donE frame");
            err_count = err_count + 1;
        end
        buz_edges = 0;
        prev_buz  = buzzer;
        for (k = 0; k < 400; k = k + 1) begin
            @(posedge clk);
            if (buzzer !== prev_buz) begin
                buz_edges = buz_edges + 1;
                prev_buz  = buzzer;
            end
        end
        $display("[TB] Buzzer transitions in 400 clks while alarm on: %0d", buz_edges);
        if (buz_edges < 8) begin
            $display("ERROR [TB]: buzzer did not toggle as expected (edges=%0d)", buz_edges);
            err_count = err_count + 1;
        end

        // 5. Press KEY to silence alarm and verify it stops without restarting timer
        $display("=== Phase 5: Silence alarm with KEY ===");
        press_key();

        if (alarm_out !== 1'b0) begin
            $display("ERROR [TB]: expected alarm_out=0 after KEY silence");
            err_count = err_count + 1;
        end
        if (timer_run !== 1'b0) begin
            $display("ERROR [TB]: expected timer_run=0 after KEY silence");
            err_count = err_count + 1;
        end

        buz_edges = 0;
        for (k = 0; k < 200; k = k + 1) begin
            @(posedge clk);
            if (buzzer !== 1'b0) buz_edges = buz_edges + 1;
        end
        if (buz_edges != 0) begin
            $display("ERROR [TB]: buzzer still active after KEY silence (high clks=%0d)", buz_edges);
            err_count = err_count + 1;
        end
        if (lock_status !== 1'b1) begin
            $display("ERROR [TB]: expected lock_status=1 to persist after alarm silence");
            err_count = err_count + 1;
        end

        // Finalize last command check (deep sleep 0x10 0x01 after frame 11)
        check_completed_cmd();
        if (need_deep_sleep) begin
            $display("ERROR [SSD1681]: missing deep sleep 0x10 0x01 after last frame");
            err_count = err_count + 1;
        end
        if (deep_sleep_count != frame_count) begin
            $display("ERROR [SSD1681]: deep_sleep_count (%0d) != frame_count (%0d)",
                     deep_sleep_count, frame_count);
            err_count = err_count + 1;
        end

        $display("=========================================");
        $display("SUMMARY: frames=%0d deep_sleeps=%0d cmds=%0d errors=%0d",
                 frame_count, deep_sleep_count, cmd_count_total, err_count);
        if (err_count == 0) begin
            $display("RESULT: PASS");
        end else begin
            $display("RESULT: FAIL");
        end
        $display("=========================================");
        $finish;
    end

endmodule
