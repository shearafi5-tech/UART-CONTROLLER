`timescale 1ns/1ps

module uart_tb;

    localparam CLK_FREQ   = 50_000_000;
    localparam BAUD_RATE  = 115200;
    localparam FIFO_DEPTH = 16;
    localparam CLK_PERIOD_NS = 1_000_000_000 / CLK_FREQ; // 20ns @ 50MHz
    // Real-time bit period, used ONLY by the bit-bang error-injection
    // driver (independent of the DUT's internal divider), so injected
    // frames are timed the same way a real external transmitter would be.
    real BIT_PERIOD_NS;

    reg clk;
    reg rst_n;

    // ---------------- pass/fail bookkeeping ----------------
    integer pass_count = 0;
    integer fail_count = 0;

    task check(input cond, input [8*40-1:0] name);
        begin
            if (cond) begin
                pass_count = pass_count + 1;
                $display("[PASS] %0s", name);
            end else begin
                fail_count = fail_count + 1;
                $display("[FAIL] %0s", name);
            end
        end
    endtask

    // ---------------- clock ----------------
    always #(CLK_PERIOD_NS/2) clk = ~clk;

    // =====================================================================
    // DUT pair A <-> B, full duplex, for system-level (happy path + FIFO)
    // tests. This exercises the whole stack exactly as it would run on
    // two boards talking to each other.
    // =====================================================================
    reg  [1:0] parity_mode;
    reg  [7:0] a_tx_data;
    reg        a_tx_wr_en;
    wire       a_tx_fifo_full, a_tx_fifo_empty;
    wire [7:0] a_rx_data;
    wire       a_rx_fifo_empty, a_rx_fifo_full;
    reg        a_rx_rd_en;
    wire       a_parity_error, a_frame_error;
    wire       a_overrun;
    reg        a_err_clear;
    wire       a_txd, b_txd;
    wire       a_tx_busy, b_tx_busy;

    reg  [7:0] b_tx_data;
    reg        b_tx_wr_en;
    wire       b_tx_fifo_full, b_tx_fifo_empty;
    wire [7:0] b_rx_data;
    wire       b_rx_fifo_empty, b_rx_fifo_full;
    reg        b_rx_rd_en;
    wire       b_parity_error, b_frame_error;
    wire       b_overrun;
    reg        b_err_clear;

    uart_top #(.CLK_FREQ(CLK_FREQ), .BAUD_RATE(BAUD_RATE), .FIFO_DEPTH(FIFO_DEPTH)) u_A (
        .clk(clk), .rst_n(rst_n), .parity_mode(parity_mode),
        .tx_data(a_tx_data), .tx_wr_en(a_tx_wr_en),
        .tx_fifo_full(a_tx_fifo_full), .tx_fifo_empty(a_tx_fifo_empty), .tx_busy(a_tx_busy),
        .rx_data(a_rx_data), .rx_fifo_empty(a_rx_fifo_empty), .rx_rd_en(a_rx_rd_en), .rx_fifo_full(a_rx_fifo_full),
        .rx_parity_error(a_parity_error), .rx_frame_error(a_frame_error), .rx_overrun(a_overrun), .err_clear(a_err_clear),
        .uart_rxd(b_txd), .uart_txd(a_txd)
    );

    uart_top #(.CLK_FREQ(CLK_FREQ), .BAUD_RATE(BAUD_RATE), .FIFO_DEPTH(FIFO_DEPTH)) u_B (
        .clk(clk), .rst_n(rst_n), .parity_mode(parity_mode),
        .tx_data(b_tx_data), .tx_wr_en(b_tx_wr_en),
        .tx_fifo_full(b_tx_fifo_full), .tx_fifo_empty(b_tx_fifo_empty), .tx_busy(b_tx_busy),
        .rx_data(b_rx_data), .rx_fifo_empty(b_rx_fifo_empty), .rx_rd_en(b_rx_rd_en), .rx_fifo_full(b_rx_fifo_full),
        .rx_parity_error(b_parity_error), .rx_frame_error(b_frame_error), .rx_overrun(b_overrun), .err_clear(b_err_clear),
        .uart_rxd(a_txd), .uart_txd(b_txd)
    );

    // ---------------- helper tasks (system level) ----------------
    // Backpressure-aware push: waits for FIFO space instead of assuming
    // it's free. Pushing into a full FIFO without checking is exactly the
    // bug that looks fine in a quick test and silently drops data in a
    // real driver -- this exercises the correct usage pattern.
    task automatic push_byte_A(input [7:0] d);
        begin
            @(posedge clk); #1;
            while (a_tx_fifo_full) begin @(posedge clk); #1; end
            a_tx_data  = d;
            a_tx_wr_en = 1'b1;
            @(posedge clk); #1;
            a_tx_wr_en = 1'b0;
        end
    endtask

    task automatic push_byte_B(input [7:0] d);
        begin
            @(posedge clk); #1;
            while (b_tx_fifo_full) begin @(posedge clk); #1; end
            b_tx_data  = d;
            b_tx_wr_en = 1'b1;
            @(posedge clk); #1;
            b_tx_wr_en = 1'b0;
        end
    endtask

    // Blocks until A has nothing queued or in flight.
    task automatic wait_A_tx_idle;
        begin
            while (!a_tx_fifo_empty || a_tx_busy) begin @(posedge clk); #1; end
            repeat (5) @(posedge clk);
        end
    endtask

    task automatic wait_B_tx_idle;
        begin
            while (!b_tx_fifo_empty || b_tx_busy) begin @(posedge clk); #1; end
            repeat (5) @(posedge clk);
        end
    endtask

    // Discards whatever is sitting in B's RX fifo so stale bytes from a
    // prior test can't be misread as the current test's expected data.
    task automatic drain_B_rxfifo;
        begin
            while (!b_rx_fifo_empty) begin
                @(posedge clk); #1; b_rx_rd_en = 1'b1;
                @(posedge clk); #1; b_rx_rd_en = 1'b0;
            end
        end
    endtask

    task automatic drain_A_rxfifo;
        begin
            while (!a_rx_fifo_empty) begin
                @(posedge clk); #1; a_rx_rd_en = 1'b1;
                @(posedge clk); #1; a_rx_rd_en = 1'b0;
            end
        end
    endtask

    // Pops one byte from B's RX fifo, waits (with timeout) until data
    // is available. Returns via output arg.
    task automatic pop_byte_B(output [7:0] d, output timed_out);
        integer wait_cycles;
        begin
            wait_cycles = 0;
            timed_out = 1'b0;
            while (b_rx_fifo_empty && wait_cycles < 200000) begin
                @(posedge clk); #1;
                wait_cycles = wait_cycles + 1;
            end
            if (b_rx_fifo_empty) begin
                timed_out = 1'b1;
                d = 8'hXX;
            end else begin
                d = b_rx_data;       // show-ahead: valid before pop
                @(posedge clk); #1;
                b_rx_rd_en = 1'b1;
                @(posedge clk); #1;
                b_rx_rd_en = 1'b0;
            end
        end
    endtask

    task automatic pop_byte_A(output [7:0] d, output timed_out);
        integer wait_cycles;
        begin
            wait_cycles = 0;
            timed_out = 1'b0;
            while (a_rx_fifo_empty && wait_cycles < 200000) begin
                @(posedge clk); #1;
                wait_cycles = wait_cycles + 1;
            end
            if (a_rx_fifo_empty) begin
                timed_out = 1'b1;
                d = 8'hXX;
            end else begin
                d = a_rx_data;       // show-ahead: valid before pop
                @(posedge clk); #1;
                a_rx_rd_en = 1'b1;
                @(posedge clk); #1;
                a_rx_rd_en = 1'b0;
            end
        end
    endtask

    reg [7:0] got;
    reg       timed_out;

    // =====================================================================
    // Standalone uart_rx DUT for precise, timing-controlled error
    // injection (bad parity bit, bad stop bit). Bit-banged directly so we
    // are not at the mercy of the paired TX core's own correctness.
    // =====================================================================
    reg        dut_rxd;
    wire       dut_tick16;
    wire [7:0] dut_data;
    wire       dut_valid, dut_perr, dut_ferr;

    baud_gen #(.CLK_FREQ(CLK_FREQ), .BAUD_RATE(BAUD_RATE), .OVERSAMPLE(16)) u_dut_baud (
        .clk(clk), .rst_n(rst_n), .tick(dut_tick16)
    );

    uart_rx #(.OVERSAMPLE(16)) u_dut_rx (
        .clk(clk), .rst_n(rst_n), .tick16(dut_tick16),
        .parity_mode(parity_mode), .rxd(dut_rxd),
        .data_out(dut_data), .data_valid(dut_valid),
        .parity_error(dut_perr), .frame_error(dut_ferr)
    );

    // Drives one manually-constructed frame onto dut_rxd. force_parity/
    // force_stop let us deliberately inject a wrong parity bit or a
    // malformed stop bit to prove the error flags actually work.
    task automatic drive_frame(
        input [7:0] data,
        input [1:0] pmode,
        input       use_bad_parity,
        input       bad_parity_value,
        input       stop_bit_value
    );
        integer i;
        reg correct_parity;
        reg parity_to_send;
        begin
            correct_parity = (^data) ^ (pmode == 2'b10);
            parity_to_send = use_bad_parity ? bad_parity_value : correct_parity;

            dut_rxd = 1'b1; #(BIT_PERIOD_NS);      // idle/mark
            dut_rxd = 1'b0; #(BIT_PERIOD_NS);      // start bit
            for (i = 0; i < 8; i = i + 1) begin
                dut_rxd = data[i];
                #(BIT_PERIOD_NS);
            end
            if (pmode != 2'b00) begin
                dut_rxd = parity_to_send;
                #(BIT_PERIOD_NS);
            end
            dut_rxd = stop_bit_value;              // 1 = valid stop, 0 = framing error
            #(BIT_PERIOD_NS);
            dut_rxd = 1'b1;                         // back to idle
            #(BIT_PERIOD_NS);
        end
    endtask

    // =====================================================================
    // Test sequence
    // =====================================================================
    integer i;
    reg [7:0] burst_expected [0:19];
    reg [7:0] a2b_expected [0:9];
    reg [7:0] b2a_expected [0:9];
    reg [7:0] got_a;
    reg       timed_out_a;
    // Dedicated loop indices for the two concurrent fork branches in TC9.
    // Reusing the shared `i` above across two truly-parallel loops is a
    // classic testbench race (both branches read/increment the same
    // variable), NOT a DUT bug -- caught this exact issue while building
    // the test, worth keeping the comment as a reminder not to repeat it.
    integer i_a, i_b;

    initial begin
        clk = 0;
        rst_n = 0;
        parity_mode = 2'b00;
        a_tx_data = 0; a_tx_wr_en = 0; a_rx_rd_en = 0; a_err_clear = 0;
        b_tx_data = 0; b_tx_wr_en = 0; b_rx_rd_en = 0; b_err_clear = 0;
        dut_rxd = 1'b1;
        BIT_PERIOD_NS = 1_000_000_000.0 / BAUD_RATE;

        $dumpfile("uart_tb.vcd");
        $dumpvars(0, uart_tb);

        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (5) @(posedge clk);

        // ---------------- TC1: single byte, no parity ----------------
        $display("\n--- TC1: single byte, 8N1 ---");
        push_byte_A(8'h55);
        pop_byte_B(got, timed_out);
        check(!timed_out, "TC1: byte arrived without timeout");
        check(got === 8'h55, "TC1: received data matches (0x55)");
        check(b_frame_error === 1'b0, "TC1: no framing error");
        check(b_parity_error === 1'b0, "TC1: no parity error (parity disabled)");

        push_byte_A(8'h00);
        pop_byte_B(got, timed_out);
        check(got === 8'h00, "TC1: all-zeros byte received correctly");

        push_byte_A(8'hFF);
        pop_byte_B(got, timed_out);
        check(got === 8'hFF, "TC1: all-ones byte received correctly");

        // ---------------- TC2: back-to-back burst / FIFO exercise -------
        // push_byte_A now blocks on tx_fifo_full, so this legitimately
        // pushes 20 bytes through a 16-deep FIFO -- exercising real
        // backpressure instead of assuming infinite buffering.
        $display("\n--- TC2: 20-byte back-to-back burst through 16-deep FIFO ---");
        for (i = 0; i < 20; i = i + 1) begin
            burst_expected[i] = i * 7 + 3; // arbitrary pattern
            push_byte_A(burst_expected[i]);
        end
        for (i = 0; i < 20; i = i + 1) begin
            pop_byte_B(got, timed_out);
            check(!timed_out && got === burst_expected[i], "TC2: burst byte received in order");
        end

        // Make sure everything has actually drained and both sides are
        // idle before changing parity_mode -- changing it mid-transmission
        // would corrupt whatever frame is still in flight and cascade
        // failures into every test that follows (this bit me in the first
        // simulation run).
        wait_A_tx_idle();
        drain_B_rxfifo();

        // ---------------- TC3: even parity ----------------
        $display("\n--- TC3: even parity, clean channel ---");
        parity_mode = 2'b01;
        repeat (5) @(posedge clk);
        push_byte_A(8'hA5);
        pop_byte_B(got, timed_out);
        check(got === 8'hA5, "TC3: even-parity byte data correct");
        check(b_parity_error === 1'b0, "TC3: even-parity, no parity error on clean channel");

        // ---------------- TC4: odd parity ----------------
        $display("\n--- TC4: odd parity, clean channel ---");
        parity_mode = 2'b10;
        repeat (5) @(posedge clk);
        push_byte_A(8'h3C);
        pop_byte_B(got, timed_out);
        check(got === 8'h3C, "TC4: odd-parity byte data correct");
        check(b_parity_error === 1'b0, "TC4: odd-parity, no parity error on clean channel");
        wait_A_tx_idle();
        drain_B_rxfifo();

        // ---------------- TC5: injected parity error (raw RX DUT) -------
        $display("\n--- TC5: injected bad parity bit ---");
        parity_mode = 2'b01; // even
        repeat (5) @(posedge clk);
        // dut_valid pulses mid-way through drive_frame (during the STOP
        // bit sample), not after it returns -- so we must catch the edge
        // concurrently, not with a sequential wait after join.
        fork
            drive_frame(8'h5A, 2'b01, 1'b1, 1'b1 /*wrong value*/, 1'b1);
            @(posedge dut_valid);
        join
        check(dut_perr === 1'b1, "TC5: parity_error asserted on corrupted parity bit");
        check(dut_data === 8'h5A, "TC5: data still correctly recovered despite parity mismatch");

        // ---------------- TC6: injected framing error (raw RX DUT) ------
        $display("\n--- TC6: injected bad stop bit (framing error) ---");
        parity_mode = 2'b00;
        repeat (5) @(posedge clk);
        fork
            drive_frame(8'h99, 2'b00, 1'b0, 1'b0, 1'b0 /*bad stop bit*/);
            @(posedge dut_valid);
        join
        check(dut_ferr === 1'b1, "TC6: frame_error asserted on bad stop bit");

        // ---------------- TC7: TX FIFO full behavior ----------------
        $display("\n--- TC7: TX FIFO full / backpressure ---");
        parity_mode = 2'b00;
        repeat (5) @(posedge clk);
        // Flood A's TX fifo faster than it can drain (16 deep) by writing
        // wr_en every cycle with NO full check -- this is deliberately the
        // "wrong" way to push, to prove the FIFO itself refuses extra
        // writes (wr_ok = wr_en && !full) rather than silently overflowing
        // its internal pointers/counter.
        for (i = 0; i < 30; i = i + 1) begin
            @(posedge clk);
            a_tx_data  = i;
            a_tx_wr_en = 1'b1;
        end
        @(posedge clk);
        a_tx_wr_en = 1'b0;
        check(a_tx_fifo_full === 1'b1, "TC7: tx_fifo_full asserted under flood (excess writes correctly rejected)");
        // Let everything in flight finish, discard it (values are the
        // flood pattern, not interesting), then prove the link still
        // works correctly afterward -- a real regression here would be a
        // FIFO whose pointers got corrupted by the overflow attempt.
        wait_A_tx_idle();
        drain_B_rxfifo();
        push_byte_A(8'h42);
        pop_byte_B(got, timed_out);
        check(!timed_out && got === 8'h42, "TC7: UART still functional after FIFO overflow pressure");

        // ---------------- TC8: RX FIFO overrun ----------------
        $display("\n--- TC8: RX FIFO overrun (receiver never drained) ---");
        parity_mode = 2'b00;
        b_err_clear = 1'b1; @(posedge clk); #1; b_err_clear = 1'b0;
        // Send more than FIFO_DEPTH bytes to B while B's software never
        // calls rx_rd_en -- later bytes MUST be dropped and rx_overrun
        // MUST latch, not silently overwrite old data.
        for (i = 0; i < FIFO_DEPTH + 5; i = i + 1) begin
            push_byte_A(8'h11);
        end
        // push_byte_A only guarantees the byte is QUEUED in A's tx fifo,
        // not that it has finished transmitting -- must wait for A to go
        // fully idle before judging B's final RX/overrun state, otherwise
        // we're checking before the last frame(s) have even arrived.
        wait_A_tx_idle();
        check(b_overrun === 1'b1, "TC8: rx_overrun latched after exceeding FIFO depth");
        check(b_rx_fifo_full === 1'b1, "TC8: rx fifo reports full, did not silently grow");
        b_err_clear = 1'b1; @(posedge clk); #1; b_err_clear = 1'b0;
        check(b_overrun === 1'b0, "TC8: rx_overrun clears on err_clear");
        // drain the fifo back to empty for cleanliness
        while (!b_rx_fifo_empty) begin
            @(posedge clk); #1; b_rx_rd_en = 1'b1; @(posedge clk); #1; b_rx_rd_en = 1'b0;
        end

        // ---------------- TC9: simultaneous full-duplex traffic --------
        // Gap in the original suite: every prior test only drove data in
        // ONE direction at a time. A real full-duplex link must handle
        // A and B transmitting to each other AT THE SAME TIME without
        // cross-talk, dropped bytes, or FSM interference between the
        // independent TX/RX cores sharing a uart_top instance.
        $display("\n--- TC9: simultaneous bidirectional (full-duplex) traffic ---");
        parity_mode = 2'b00;
        repeat (5) @(posedge clk);
        for (i = 0; i < 10; i = i + 1) begin
            a2b_expected[i] = 8'hA0 + i;
            b2a_expected[i] = 8'h50 + i;
        end
        fork
            begin : a_sender
                for (i_a = 0; i_a < 10; i_a = i_a + 1) push_byte_A(a2b_expected[i_a]);
            end
            begin : b_sender
                for (i_b = 0; i_b < 10; i_b = i_b + 1) push_byte_B(b2a_expected[i_b]);
            end
        join
        for (i = 0; i < 10; i = i + 1) begin
            pop_byte_B(got, timed_out);
            $display("DEBUG A->B[%0d]: expected=%02h got=%02h timeout=%0d", i, a2b_expected[i], got, timed_out);
            check(!timed_out && got === a2b_expected[i], "TC9: A->B byte correct under simultaneous duplex load");
        end
        for (i = 0; i < 10; i = i + 1) begin
            pop_byte_A(got_a, timed_out_a);
            $display("DEBUG B->A[%0d]: expected=%02h got=%02h timeout=%0d", i, b2a_expected[i], got_a, timed_out_a);
            check(!timed_out_a && got_a === b2a_expected[i], "TC9: B->A byte correct under simultaneous duplex load");
        end
        wait_A_tx_idle();
        wait_B_tx_idle();
        drain_A_rxfifo();
        drain_B_rxfifo();

        // ---------------- summary ----------------
        $display("\n=====================================================");
        $display(" RESULTS: %0d passed, %0d failed", pass_count, fail_count);
        $display("=====================================================");
        if (fail_count == 0)
            $display(" ALL TESTS PASSED");
        else
            $display(" TESTS FAILED -- review log above");

        #(BIT_PERIOD_NS*20);
        $finish;
    end

    // safety timeout so a hang doesn't run forever
    initial begin
        #50_000_000; // 50ms sim time ceiling
        $display("[FAIL] Global testbench timeout -- simulation hung");
        $finish;
    end

endmodule
