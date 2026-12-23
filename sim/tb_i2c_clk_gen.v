// =============================================================================
// Testbench   : tb_i2c_clk_gen
// Description : Unit testbench for i2c_clk_gen
//               Verifies:
//                 1. No ticks generated while reset or i_en == 0
//                 2. Exact QUARTER_DIV cycle spacing between consecutive ticks
//                 3. 1-clock pulse width of o_tick_4x
//                 4. Counter clean reset when i_en drops mid-count
// =============================================================================
`timescale 1ns / 1ps

module tb_i2c_clk_gen;

    localparam integer CLK_FREQ    = 125_000_000;
    localparam integer I2C_FREQ    = 100_000;
    localparam integer QUARTER_DIV = (CLK_FREQ + (I2C_FREQ * 4) - 1) / (I2C_FREQ * 4); // 313
    localparam integer CLK_PERIOD  = 8; // 125 MHz -> 8 ns

    reg  r_clk;
    reg  r_rst_n;
    reg  r_en;
    wire w_tick_4x;

    integer err_cnt;
    integer cyc_cnt;
    integer tick_cnt;

    i2c_clk_gen #(
        .CLK_FREQ (CLK_FREQ),
        .I2C_FREQ (I2C_FREQ)
    ) u_dut (
        .i_clk     (r_clk),
        .i_rst_n   (r_rst_n),
        .i_en      (r_en),
        .o_tick_4x (w_tick_4x)
    );

    // 125 MHz clock generation
    initial r_clk = 1'b0;
    always #(CLK_PERIOD / 2) r_clk = ~r_clk;

    initial begin
        err_cnt  = 0;
        r_rst_n  = 1'b0;
        r_en     = 1'b0;

        // -----------------------------------------------------------------
        // Test 1: Reset & Disabled (i_en == 0) check -> no tick expected
        // -----------------------------------------------------------------
        repeat (5) @(posedge r_clk);
        r_rst_n = 1'b1;

        repeat (QUARTER_DIV + 20) begin
            @(posedge r_clk);
            #1;
            if (w_tick_4x !== 1'b0) begin
                err_cnt = err_cnt + 1;
            end
        end

        // -----------------------------------------------------------------
        // Test 2: Enable and verify 8 consecutive ticks (spacing = 313 clks, 1-clk pulse)
        // -----------------------------------------------------------------
        @(negedge r_clk);
        r_en = 1'b1;

        for (tick_cnt = 1; tick_cnt <= 8; tick_cnt = tick_cnt + 1) begin
            cyc_cnt = 0;
            begin : wait_tick
                while (1) begin
                    @(posedge r_clk);
                    cyc_cnt = cyc_cnt + 1;
                    #1;
                    if (w_tick_4x === 1'b1) begin
                        if (cyc_cnt !== QUARTER_DIV) begin
                            err_cnt = err_cnt + 1;
                        end
                        disable wait_tick;
                    end
                    if (cyc_cnt > QUARTER_DIV + 10) begin
                        err_cnt = err_cnt + 1;
                        disable wait_tick;
                    end
                end
            end
        end
        // Verify tick drops back to 0 on the very next clock (1-clk pulse width)
        @(posedge r_clk);
        #1;
        if (w_tick_4x !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 3: Mid-count disable & re-enable phase reset check (first tick = 313 clks)
        // -----------------------------------------------------------------
        @(negedge r_clk);
        r_en = 1'b0;
        repeat (5) @(posedge r_clk);

        // Run halfway (100 cycles), then disable again
        @(negedge r_clk);
        r_en = 1'b1;
        repeat (100) @(posedge r_clk);
        @(negedge r_clk);
        r_en = 1'b0;
        repeat (5) @(posedge r_clk);

        // Re-enable and verify first tick takes full QUARTER_DIV cycles
        @(negedge r_clk);
        r_en = 1'b1;
        cyc_cnt = 0;
        while (w_tick_4x !== 1'b1 && cyc_cnt < QUARTER_DIV + 10) begin
            @(posedge r_clk);
            cyc_cnt = cyc_cnt + 1;
            #1;
        end
        if (cyc_cnt !== QUARTER_DIV) begin
            err_cnt = err_cnt + 1;
        end

        // Check err_cnt == 0 in waveform
        $finish;
    end

endmodule
