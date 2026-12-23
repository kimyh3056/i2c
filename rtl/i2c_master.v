// =============================================================================
// Module      : i2c_master
// Description : Reusable I2C Master Core IP (Register-based Write & Read)
//               Integrates i2c_clk_gen and i2c_byte_ctrl with a high-level
//               transaction FSM supporting:
//                 - Single-byte Register Write:
//                   START -> ADDR(W) -> ACK -> REG_ADDR -> ACK -> DATA -> ACK -> STOP
//                 - Single-byte Register Read (with Repeated START):
//                   START -> ADDR(W) -> ACK -> REG_ADDR -> ACK ->
//                   RESTART -> ADDR(R) -> ACK -> DATA -> NACK -> STOP
//                 - Automatic NACK abort (sets o_ack_error, generates STOP)
//                 - True Open-Drain io_scl and io_sda at Top level
//
// Parameters  : CLK_FREQ - System clock frequency in Hz (default: 125 MHz)
//               I2C_FREQ - Target I2C SCL frequency in Hz (default: 100 kHz)
// =============================================================================
`timescale 1ns / 1ps

module i2c_master #(
    parameter integer CLK_FREQ = 125_000_000,
    parameter integer I2C_FREQ = 100_000
) (
    input  wire       i_clk,
    input  wire       i_rst_n,

    // User / Upper-module parallel interface
    input  wire       i_start,      // 1-clock pulse to start transaction
    input  wire       i_rw,         // 0: Write, 1: Read
    input  wire [6:0] i_slave_addr, // 7-bit target Slave address
    input  wire [7:0] i_reg_addr,   // 8-bit internal register address
    input  wire [7:0] i_tx_data,    // 8-bit data to write (when i_rw == 0)

    output reg  [7:0] o_rx_data,    // 8-bit data read (when i_rw == 1)
    output wire       o_busy,       // 0: Idle, 1: Transaction in progress
    output reg        o_done,       // 1-clock pulse when STOP completes
    output reg        o_ack_error,  // 1 if Slave NACKed (cleared on next i_start)

    // Physical Open-Drain I2C bus pins (external pull-up resistors required)
    inout  wire       io_scl,
    inout  wire       io_sda
);

    // Command codes matching i2c_byte_ctrl
    localparam [2:0] CMD_START   = 3'd0;
    localparam [2:0] CMD_RESTART = 3'd1;
    localparam [2:0] CMD_WRITE   = 3'd2;
    localparam [2:0] CMD_READ    = 3'd3;
    localparam [2:0] CMD_STOP    = 3'd4;

    // High-level Transaction FSM states
    localparam [3:0] S_IDLE       = 4'd0;
    localparam [3:0] S_START      = 4'd1;
    localparam [3:0] S_ADDR_W     = 4'd2;
    localparam [3:0] S_REG_ADDR   = 4'd3;
    localparam [3:0] S_WRITE_DATA = 4'd4;
    localparam [3:0] S_RESTART    = 4'd5;
    localparam [3:0] S_ADDR_R     = 4'd6;
    localparam [3:0] S_READ_DATA  = 4'd7;
    localparam [3:0] S_STOP       = 4'd8;

    reg [3:0] r_state;

    // Latched transaction inputs (prevents mid-transaction changes)
    reg       r_rw;
    reg [6:0] r_slave_addr;
    reg [7:0] r_reg_addr;
    reg [7:0] r_tx_data;

    // Submodule interconnect wires
    wire       w_tick_4x;
    reg        r_cmd_start;
    reg  [2:0] r_cmd;
    reg  [7:0] r_cmd_tx_data;
    reg        r_cmd_tx_ack;
    wire [7:0] w_cmd_rx_data;
    wire       w_cmd_rx_ack;
    wire       w_byte_busy;
    wire       w_cmd_done;
    wire       w_scl_oe;
    wire       w_sda_oe;

    // Top-level Open-Drain tri-state buffers
    assign io_scl = w_scl_oe ? 1'b0 : 1'bz;
    assign io_sda = w_sda_oe ? 1'b0 : 1'bz;

    assign o_busy = (r_state != S_IDLE);

    // -------------------------------------------------------------------------
    // Submodule 1: 4-Phase Quarter-Bit Tick Generator
    // -------------------------------------------------------------------------
    i2c_clk_gen #(
        .CLK_FREQ (CLK_FREQ),
        .I2C_FREQ (I2C_FREQ)
    ) u_clk_gen (
        .i_clk     (i_clk),
        .i_rst_n   (i_rst_n),
        .i_en      (w_byte_busy),
        .o_tick_4x (w_tick_4x)
    );

    // -------------------------------------------------------------------------
    // Submodule 2: Low-Level I2C Byte & Bus-Condition Engine
    // -------------------------------------------------------------------------
    i2c_byte_ctrl u_byte_ctrl (
        .i_clk       (i_clk),
        .i_rst_n     (i_rst_n),
        .i_tick_4x   (w_tick_4x),
        .i_cmd_start (r_cmd_start),
        .i_cmd       (r_cmd),
        .i_tx_data   (r_cmd_tx_data),
        .i_tx_ack    (r_cmd_tx_ack),
        .o_rx_data   (w_cmd_rx_data),
        .o_rx_ack    (w_cmd_rx_ack),
        .o_busy      (w_byte_busy),
        .o_cmd_done  (w_cmd_done),
        .o_scl_oe    (w_scl_oe),
        .o_sda_oe    (w_sda_oe),
        .i_sda_in    (io_sda)
    );

    // -------------------------------------------------------------------------
    // High-Level Register Write / Read Transaction FSM
    // -------------------------------------------------------------------------
    always @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            r_state       <= S_IDLE;
            r_rw          <= 1'b0;
            r_slave_addr  <= 7'd0;
            r_reg_addr    <= 8'd0;
            r_tx_data     <= 8'd0;
            r_cmd_start   <= 1'b0;
            r_cmd         <= CMD_START;
            r_cmd_tx_data <= 8'd0;
            r_cmd_tx_ack  <= 1'b1;
            o_rx_data     <= 8'd0;
            o_done        <= 1'b0;
            o_ack_error   <= 1'b0;
        end else begin
            // Default 1-clock pulses
            r_cmd_start <= 1'b0;
            o_done      <= 1'b0;

            case (r_state)
                S_IDLE: begin
                    if (i_start) begin
                        // Latch inputs & clear previous error flag
                        r_rw         <= i_rw;
                        r_slave_addr <= i_slave_addr;
                        r_reg_addr   <= i_reg_addr;
                        r_tx_data    <= i_tx_data;
                        o_ack_error  <= 1'b0;

                        // Step 1: Issue START condition
                        r_cmd        <= CMD_START;
                        r_cmd_start  <= 1'b1;
                        r_state      <= S_START;
                    end
                end

                S_START: begin
                    if (w_cmd_done) begin
                        // Step 2: Send {Slave Addr, Write(0)}
                        r_cmd         <= CMD_WRITE;
                        r_cmd_tx_data <= {r_slave_addr, 1'b0};
                        r_cmd_start   <= 1'b1;
                        r_state       <= S_ADDR_W;
                    end
                end

                S_ADDR_W: begin
                    if (w_cmd_done) begin
                        if (w_cmd_rx_ack) begin
                            // NACK on Slave Address -> abort with STOP
                            o_ack_error <= 1'b1;
                            r_cmd       <= CMD_STOP;
                            r_cmd_start <= 1'b1;
                            r_state     <= S_STOP;
                        end else begin
                            // ACK -> Send Register Address
                            r_cmd         <= CMD_WRITE;
                            r_cmd_tx_data <= r_reg_addr;
                            r_cmd_start   <= 1'b1;
                            r_state       <= S_REG_ADDR;
                        end
                    end
                end

                S_REG_ADDR: begin
                    if (w_cmd_done) begin
                        if (w_cmd_rx_ack) begin
                            // NACK on Register Address -> abort with STOP
                            o_ack_error <= 1'b1;
                            r_cmd       <= CMD_STOP;
                            r_cmd_start <= 1'b1;
                            r_state     <= S_STOP;
                        end else if (!r_rw) begin
                            // Write transaction -> Send TX Data
                            r_cmd         <= CMD_WRITE;
                            r_cmd_tx_data <= r_tx_data;
                            r_cmd_start   <= 1'b1;
                            r_state       <= S_WRITE_DATA;
                        end else begin
                            // Read transaction -> Repeated START
                            r_cmd       <= CMD_RESTART;
                            r_cmd_start <= 1'b1;
                            r_state     <= S_RESTART;
                        end
                    end
                end

                S_WRITE_DATA: begin
                    if (w_cmd_done) begin
                        if (w_cmd_rx_ack) begin
                            o_ack_error <= 1'b1;
                        end
                        r_cmd       <= CMD_STOP;
                        r_cmd_start <= 1'b1;
                        r_state     <= S_STOP;
                    end
                end

                S_RESTART: begin
                    if (w_cmd_done) begin
                        // Send {Slave Addr, Read(1)}
                        r_cmd         <= CMD_WRITE;
                        r_cmd_tx_data <= {r_slave_addr, 1'b1};
                        r_cmd_start   <= 1'b1;
                        r_state       <= S_ADDR_R;
                    end
                end

                S_ADDR_R: begin
                    if (w_cmd_done) begin
                        if (w_cmd_rx_ack) begin
                            // NACK on Read Address -> abort with STOP
                            o_ack_error <= 1'b1;
                            r_cmd       <= CMD_STOP;
                            r_cmd_start <= 1'b1;
                            r_state     <= S_STOP;
                        end else begin
                            // ACK -> Read 1 byte and send Master NACK (1)
                            r_cmd        <= CMD_READ;
                            r_cmd_tx_ack <= 1'b1; // NACK ends 1-byte read
                            r_cmd_start  <= 1'b1;
                            r_state      <= S_READ_DATA;
                        end
                    end
                end

                S_READ_DATA: begin
                    if (w_cmd_done) begin
                        o_rx_data   <= w_cmd_rx_data;
                        r_cmd       <= CMD_STOP;
                        r_cmd_start <= 1'b1;
                        r_state     <= S_STOP;
                    end
                end

                S_STOP: begin
                    if (w_cmd_done) begin
                        o_done  <= 1'b1;
                        r_state <= S_IDLE;
                    end
                end

                default: begin
                    r_state <= S_IDLE;
                end
            endcase
        end
    end

endmodule
