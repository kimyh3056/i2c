// =============================================================================
// Testbench   : tb_i2c_byte_ctrl
// Description : Unit testbench for i2c_byte_ctrl (with i2c_clk_gen)
//               Uses open-drain pullup wires for SCL and SDA, and a simple
//               bus monitor / slave responder to verify all 5 commands:
//                 1. CMD_START   : Verify SDA falling while SCL == 1
//                 2. CMD_WRITE   : Send 8'hA5, Slave responds ACK (0)
//                 3. CMD_WRITE   : Send 8'h3C, Slave responds NACK (1)
//                 4. CMD_RESTART : Verify Repeated START (SDA falling while SCL == 1)
//                 5. CMD_READ    : Slave drives 8'h5A, Master sends ACK (0)
//                 6. CMD_READ    : Slave drives 8'hF1, Master sends NACK (1)
//                 7. CMD_STOP    : Verify SDA rising while SCL == 1
// =============================================================================
`timescale 1ns / 1ps

module tb_i2c_byte_ctrl;

    // Speed up sim slightly? No, 100 kHz takes only ~0.5 ms total (< 1 sec in xsim!)
    localparam integer CLK_FREQ   = 125_000_000;
    localparam integer I2C_FREQ   = 100_000;
    localparam integer CLK_PERIOD = 8; // 125 MHz -> 8 ns

    localparam [2:0] CMD_START   = 3'd0;
    localparam [2:0] CMD_RESTART = 3'd1;
    localparam [2:0] CMD_WRITE   = 3'd2;
    localparam [2:0] CMD_READ    = 3'd3;
    localparam [2:0] CMD_STOP    = 3'd4;

    reg        r_clk;
    reg        r_rst_n;
    reg        r_cmd_start;
    reg  [2:0] r_cmd;
    reg  [7:0] r_tx_data;
    reg        r_tx_ack;

    wire       w_tick_4x;
    wire [7:0] w_rx_data;
    wire       w_rx_ack;
    wire       w_busy;
    wire       w_cmd_done;
    wire       w_scl_oe;
    wire       w_sda_oe;

    // Open-drain I2C bus modeling (external pull-up resistors)
    wire scl;
    wire sda;
    reg  r_slave_sda_oe; // Testbench slave open-drain control (1: pull LOW, 0: release)

    pullup (scl);
    pullup (sda);

    assign scl = w_scl_oe ? 1'b0 : 1'bz;
    assign sda = (w_sda_oe || r_slave_sda_oe) ? 1'b0 : 1'bz;

    integer err_cnt;

    // Event flags detected on the physical bus
    reg r_start_seen;
    reg r_stop_seen;

    always @(negedge sda) begin
        if (scl === 1'b1) r_start_seen = 1'b1;
    end
    always @(posedge sda) begin
        if (scl === 1'b1) r_stop_seen = 1'b1;
    end

    // Instantiate clock generator + byte controller
    i2c_clk_gen #(
        .CLK_FREQ (CLK_FREQ),
        .I2C_FREQ (I2C_FREQ)
    ) u_clk_gen (
        .i_clk     (r_clk),
        .i_rst_n   (r_rst_n),
        .i_en      (w_busy),
        .o_tick_4x (w_tick_4x)
    );

    i2c_byte_ctrl u_dut (
        .i_clk       (r_clk),
        .i_rst_n     (r_rst_n),
        .i_tick_4x   (w_tick_4x),
        .i_cmd_start (r_cmd_start),
        .i_cmd       (r_cmd),
        .i_tx_data   (r_tx_data),
        .i_tx_ack    (r_tx_ack),
        .o_rx_data   (w_rx_data),
        .o_rx_ack    (w_rx_ack),
        .o_busy      (w_busy),
        .o_cmd_done  (w_cmd_done),
        .o_scl_oe    (w_scl_oe),
        .o_sda_oe    (w_sda_oe),
        .i_sda_in    (sda)
    );

    // 125 MHz clock
    initial r_clk = 1'b0;
    always #(CLK_PERIOD / 2) r_clk = ~r_clk;

    // Task: issue a command and wait for o_cmd_done
    task automatic exec_cmd(
        input [2:0] cmd,
        input [7:0] tx_data,
        input       tx_ack
    );
        begin
            @(negedge r_clk);
            r_cmd       = cmd;
            r_tx_data   = tx_data;
            r_tx_ack    = tx_ack;
            r_cmd_start = 1'b1;
            @(negedge r_clk);
            r_cmd_start = 1'b0;
            @(posedge w_cmd_done);
            @(negedge r_clk);
        end
    endtask

    // Task: Slave-side receiver for CMD_WRITE (captures 8 bits on posedge scl, drives ACK/NACK)
    task automatic slave_recv_byte(
        input        send_nack,
        output [7:0] captured_byte
    );
        integer i;
        begin
            captured_byte = 8'h00;
            for (i = 7; i >= 0; i = i - 1) begin
                @(posedge scl);
                captured_byte[i] = sda;
            end
            // After 8th bit falls, drive ACK (0) or release for NACK (1)
            @(negedge scl);
            r_slave_sda_oe = ~send_nack;
            // Release after 9th ACK bit falls
            @(negedge scl);
            r_slave_sda_oe = 1'b0;
        end
    endtask

    // Task: Slave-side transmitter for CMD_READ (drives 8 bits on negedge scl, samples Master ACK/NACK)
    task automatic slave_send_byte(
        input  [7:0] byte_to_send,
        output       master_ack
    );
        integer i;
        begin
            // Drive MSB immediately while SCL is LOW
            r_slave_sda_oe = ~byte_to_send[7];
            for (i = 6; i >= 0; i = i - 1) begin
                @(negedge scl);
                r_slave_sda_oe = ~byte_to_send[i];
            end
            // Release SDA after 8th bit falls so Master can drive ACK/NACK
            @(negedge scl);
            r_slave_sda_oe = 1'b0;
            // Sample Master's ACK/NACK on 9th rising edge of SCL
            @(posedge scl);
            master_ack = sda;
        end
    endtask

    reg [7:0] tb_captured;
    reg       tb_master_ack;

    initial begin
        err_cnt        = 0;
        r_rst_n        = 1'b0;
        r_cmd_start    = 1'b0;
        r_cmd          = CMD_START;
        r_tx_data      = 8'h00;
        r_tx_ack       = 1'b1;
        r_slave_sda_oe = 1'b0;
        r_start_seen   = 1'b0;
        r_stop_seen    = 1'b0;

        repeat (10) @(posedge r_clk);
        r_rst_n = 1'b1;
        repeat (5) @(posedge r_clk);

        // -----------------------------------------------------------------
        // Test 1: CMD_START (expect r_start_seen == 1, scl == 0)
        // -----------------------------------------------------------------
        r_start_seen = 1'b0;
        exec_cmd(CMD_START, 8'h00, 1'b0);
        if (!r_start_seen || scl !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 2: CMD_WRITE 8'hA5 -> Slave responds ACK (expect tb_captured == 8'hA5, w_rx_ack == 0)
        // -----------------------------------------------------------------
        fork
            exec_cmd(CMD_WRITE, 8'hA5, 1'b0);
            slave_recv_byte(1'b0, tb_captured);
        join
        if (tb_captured !== 8'hA5 || w_rx_ack !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 3: CMD_WRITE 8'h3C -> Slave responds NACK (expect tb_captured == 8'h3C, w_rx_ack == 1)
        // -----------------------------------------------------------------
        fork
            exec_cmd(CMD_WRITE, 8'h3C, 1'b0);
            slave_recv_byte(1'b1, tb_captured);
        join
        if (tb_captured !== 8'h3C || w_rx_ack !== 1'b1) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 4: CMD_RESTART (expect r_start_seen == 1, r_stop_seen == 0, scl == 0)
        // -----------------------------------------------------------------
        r_start_seen = 1'b0;
        r_stop_seen  = 1'b0;
        exec_cmd(CMD_RESTART, 8'h00, 1'b0);
        if (!r_start_seen || r_stop_seen || scl !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 5: CMD_READ 8'h5A -> Master drives ACK (expect w_rx_data == 8'h5A, tb_master_ack == 0)
        // -----------------------------------------------------------------
        fork
            exec_cmd(CMD_READ, 8'h00, 1'b0);
            slave_send_byte(8'h5A, tb_master_ack);
        join
        if (w_rx_data !== 8'h5A || tb_master_ack !== 1'b0) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 6: CMD_READ 8'hF1 -> Master drives NACK (expect w_rx_data == 8'hF1, tb_master_ack == 1)
        // -----------------------------------------------------------------
        fork
            exec_cmd(CMD_READ, 8'h00, 1'b1);
            slave_send_byte(8'hF1, tb_master_ack);
        join
        if (w_rx_data !== 8'hF1 || tb_master_ack !== 1'b1) begin
            err_cnt = err_cnt + 1;
        end

        // -----------------------------------------------------------------
        // Test 7: CMD_STOP (expect r_stop_seen == 1, scl == 1, sda == 1)
        // -----------------------------------------------------------------
        r_stop_seen = 1'b0;
        exec_cmd(CMD_STOP, 8'h00, 1'b0);
        if (!r_stop_seen || scl !== 1'b1 || sda !== 1'b1) begin
            err_cnt = err_cnt + 1;
        end

        // Check err_cnt == 0 in waveform
        $finish;
    end

endmodule
