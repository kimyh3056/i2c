// =============================================================================
// Module      : i2c_byte_ctrl
// Description : Low-level I2C Master byte & bus-condition engine
//               Executes primitive I2C bus commands using 4x quarter-bit ticks
//               from i2c_clk_gen:
//                 - CMD_START   (3'd0) : Generate START condition
//                 - CMD_RESTART (3'd1) : Generate Repeated START condition
//                 - CMD_WRITE   (3'd2) : Send 8-bit i_tx_data + sample Slave ACK
//                 - CMD_READ    (3'd3) : Recv 8-bit o_rx_data + drive Master ACK/NACK
//                 - CMD_STOP    (3'd4) : Generate STOP condition & release bus
//
// Open-Drain Convention (connected to inout pins at Top level):
//   o_scl_oe == 1'b1 -> Drive SCL LOW (0),  o_scl_oe == 1'b0 -> Release SCL (Z -> 1)
//   o_sda_oe == 1'b1 -> Drive SDA LOW (0),  o_sda_oe == 1'b0 -> Release SDA (Z -> 1)
//
// Timing Compliance (at 100 kHz Standard Mode, 1 tick = 2.504 us):
//   t_LOW = 5.0 us (>= 4.7 us), t_HIGH = 5.0 us (>= 4.0 us)
//   t_HD;STA = 5.0 us (>= 4.0 us), t_SU;STA = 5.0 us (>= 4.7 us)
//   t_SU;STO = 5.0 us (>= 4.0 us), t_BUF    = 5.0 us (>= 4.7 us)
// =============================================================================
`timescale 1ns / 1ps

module i2c_byte_ctrl (
    input  wire       i_clk,
    input  wire       i_rst_n,
    input  wire       i_tick_4x,    // 4x quarter-bit tick from i2c_clk_gen

    // Command interface (from i2c_master FSM)
    input  wire       i_cmd_start,  // 1-clock pulse to start command
    input  wire [2:0] i_cmd,        // Command code (CMD_START .. CMD_STOP)
    input  wire [7:0] i_tx_data,    // Byte to transmit on CMD_WRITE
    input  wire       i_tx_ack,     // Master ACK/NACK on CMD_READ (0: ACK, 1: NACK)

    output reg  [7:0] o_rx_data,    // Byte received on CMD_READ
    output reg        o_rx_ack,     // Slave ACK/NACK sampled on CMD_WRITE (0: ACK, 1: NACK)
    output wire       o_busy,       // 1 while executing a command (also enables i2c_clk_gen)
    output reg        o_cmd_done,   // 1-clock pulse when command finishes

    // Open-drain I2C bus signals (connect to IOBUF / tri-state at Top)
    output reg        o_scl_oe,
    output reg        o_sda_oe,
    input  wire       i_sda_in
);

    // Command encodings
    localparam [2:0] CMD_START   = 3'd0;
    localparam [2:0] CMD_RESTART = 3'd1;
    localparam [2:0] CMD_WRITE   = 3'd2;
    localparam [2:0] CMD_READ    = 3'd3;
    localparam [2:0] CMD_STOP    = 3'd4;

    // FSM states
    localparam [2:0] ST_IDLE      = 3'd0;
    localparam [2:0] ST_START     = 3'd1;
    localparam [2:0] ST_RESTART   = 3'd2;
    localparam [2:0] ST_WRITE_BIT = 3'd3;
    localparam [2:0] ST_WRITE_ACK = 3'd4;
    localparam [2:0] ST_READ_BIT  = 3'd5;
    localparam [2:0] ST_READ_ACK  = 3'd6;
    localparam [2:0] ST_STOP      = 3'd7;

    reg [2:0] r_state;
    reg [2:0] r_phase;      // Quarter-bit sub-phase counter (0..5)
    reg [2:0] r_bit_cnt;    // Bit counter for 8-bit transfer (0..7)
    reg [7:0] r_shift_reg;  // Shift register shared for TX and RX
    reg       r_tx_ack;     // Latched ACK/NACK to send during CMD_READ

    // 2-FF Synchronizer for asynchronous external SDA input
    reg r_sda_sync1;
    reg r_sda_sync2;

    always @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            r_sda_sync1 <= 1'b1;
            r_sda_sync2 <= 1'b1;
        end else begin
            r_sda_sync1 <= i_sda_in;
            r_sda_sync2 <= r_sda_sync1;
        end
    end

    assign o_busy = (r_state != ST_IDLE);

    // Main byte/bus-condition FSM
    always @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            r_state     <= ST_IDLE;
            r_phase     <= 3'd0;
            r_bit_cnt   <= 3'd0;
            r_shift_reg <= 8'h00;
            r_tx_ack    <= 1'b1;
            o_rx_data   <= 8'h00;
            o_rx_ack    <= 1'b1;
            o_cmd_done  <= 1'b0;
            o_scl_oe    <= 1'b0; // Release SCL (HIGH)
            o_sda_oe    <= 1'b0; // Release SDA (HIGH)
        end else begin
            o_cmd_done <= 1'b0; // Default 1-clock pulse

            case (r_state)
                // -------------------------------------------------------------
                // IDLE: Wait for command; hold last SCL/SDA state glitch-free
                // -------------------------------------------------------------
                ST_IDLE: begin
                    if (i_cmd_start) begin
                        r_phase   <= 3'd0;
                        r_bit_cnt <= 3'd0;

                        case (i_cmd)
                            CMD_START: begin
                                // Phase 0: Ensure SCL=1, SDA=1 before falling edge
                                o_scl_oe <= 1'b0;
                                o_sda_oe <= 1'b0;
                                r_state  <= ST_START;
                            end

                            CMD_RESTART: begin
                                // Phase 0: Keep SCL=0, release SDA=1
                                o_scl_oe <= 1'b1;
                                o_sda_oe <= 1'b0;
                                r_state  <= ST_RESTART;
                            end

                            CMD_WRITE: begin
                                // Phase 0: Keep SCL=0, put MSB onto SDA
                                r_shift_reg <= i_tx_data;
                                o_scl_oe    <= 1'b1;
                                o_sda_oe    <= ~i_tx_data[7];
                                r_state     <= ST_WRITE_BIT;
                            end

                            CMD_READ: begin
                                // Phase 0: Keep SCL=0, release SDA for Slave
                                r_shift_reg <= 8'h00;
                                r_tx_ack    <= i_tx_ack;
                                o_scl_oe    <= 1'b1;
                                o_sda_oe    <= 1'b0;
                                r_state     <= ST_READ_BIT;
                            end

                            CMD_STOP: begin
                                // Phase 0: Keep SCL=0, pull SDA=0 before rising SCL
                                o_scl_oe <= 1'b1;
                                o_sda_oe <= 1'b1;
                                r_state  <= ST_STOP;
                            end

                            default: begin
                                r_state <= ST_IDLE;
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // START: SCL=1,SDA=1 -> SDA=0 (hold 2q) -> SCL=0
                // -------------------------------------------------------------
                ST_START: begin
                    if (i_tick_4x) begin
                        case (r_phase)
                            3'd0: begin
                                o_scl_oe <= 1'b0;
                                o_sda_oe <= 1'b1; // SDA falling while SCL=1 (START!)
                                r_phase  <= 3'd1;
                            end
                            3'd1: begin
                                // Hold START condition (t_HD;STA = 2 quarters = 5.0 us)
                                r_phase  <= 3'd2;
                            end
                            3'd2: begin
                                o_scl_oe <= 1'b1; // Pull SCL LOW
                                r_phase  <= 3'd3;
                            end
                            default: begin // 3'd3
                                o_cmd_done <= 1'b1;
                                r_state    <= ST_IDLE;
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // RESTART: SCL=0,SDA=1 -> SCL=1 (2q) -> SDA=0 (2q) -> SCL=0
                // -------------------------------------------------------------
                ST_RESTART: begin
                    if (i_tick_4x) begin
                        case (r_phase)
                            3'd0: begin
                                o_scl_oe <= 1'b0; // Release SCL HIGH while SDA=1
                                o_sda_oe <= 1'b0;
                                r_phase  <= 3'd1;
                            end
                            3'd1: begin
                                // Hold setup time (t_SU;STA = 2 quarters = 5.0 us)
                                r_phase  <= 3'd2;
                            end
                            3'd2: begin
                                o_sda_oe <= 1'b1; // SDA falling while SCL=1 (RESTART!)
                                r_phase  <= 3'd3;
                            end
                            3'd3: begin
                                // Hold START time (t_HD;STA = 2 quarters = 5.0 us)
                                r_phase  <= 3'd4;
                            end
                            3'd4: begin
                                o_scl_oe <= 1'b1; // Pull SCL LOW
                                r_phase  <= 3'd5;
                            end
                            default: begin // 3'd5
                                o_cmd_done <= 1'b1;
                                r_state    <= ST_IDLE;
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // WRITE 8 DATA BITS (MSB first)
                // -------------------------------------------------------------
                ST_WRITE_BIT: begin
                    if (i_tick_4x) begin
                        case (r_phase)
                            3'd0: begin
                                o_scl_oe <= 1'b0; // SCL rising (25%)
                                r_phase  <= 3'd1;
                            end
                            3'd1: begin
                                // Hold SCL HIGH (50%)
                                r_phase  <= 3'd2;
                            end
                            3'd2: begin
                                o_scl_oe <= 1'b1; // SCL falling (75%)
                                r_phase  <= 3'd3;
                            end
                            default: begin // 3'd3 (end of bit)
                                r_phase <= 3'd0;
                                if (r_bit_cnt == 3'd7) begin
                                    // 8 bits done -> release SDA for Slave ACK
                                    o_sda_oe <= 1'b0;
                                    r_state  <= ST_WRITE_ACK;
                                end else begin
                                    r_bit_cnt   <= r_bit_cnt + 3'd1;
                                    r_shift_reg <= {r_shift_reg[6:0], 1'b0};
                                    o_sda_oe    <= ~r_shift_reg[6]; // Next MSB
                                end
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // WRITE 9th BIT: Sample Slave ACK/NACK (0 = ACK, 1 = NACK)
                // -------------------------------------------------------------
                ST_WRITE_ACK: begin
                    if (i_tick_4x) begin
                        case (r_phase)
                            3'd0: begin
                                o_scl_oe <= 1'b0; // SCL rising
                                r_phase  <= 3'd1;
                            end
                            3'd1: begin
                                // Mid-HIGH: hold before sampling
                                r_phase  <= 3'd2;
                            end
                            3'd2: begin
                                // Sample synchronized SDA right before SCL falls
                                o_rx_ack <= r_sda_sync2;
                                o_scl_oe <= 1'b1; // SCL falling
                                r_phase  <= 3'd3;
                            end
                            default: begin // 3'd3
                                o_cmd_done <= 1'b1;
                                r_state    <= ST_IDLE;
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // READ 8 DATA BITS (MSB first)
                // -------------------------------------------------------------
                ST_READ_BIT: begin
                    if (i_tick_4x) begin
                        case (r_phase)
                            3'd0: begin
                                o_scl_oe <= 1'b0; // SCL rising
                                r_phase  <= 3'd1;
                            end
                            3'd1: begin
                                // Mid-HIGH: hold before sampling
                                r_phase  <= 3'd2;
                            end
                            3'd2: begin
                                // Sample synchronized SDA right before SCL falls
                                r_shift_reg <= {r_shift_reg[6:0], r_sda_sync2};
                                o_scl_oe    <= 1'b1; // SCL falling
                                r_phase     <= 3'd3;
                            end
                            default: begin // 3'd3
                                r_phase <= 3'd0;
                                if (r_bit_cnt == 3'd7) begin
                                    // 8 bits received -> latch & drive Master ACK/NACK
                                    o_rx_data <= r_shift_reg;
                                    o_sda_oe  <= ~r_tx_ack; // 0: ACK(drive 0), 1: NACK(release)
                                    r_state   <= ST_READ_ACK;
                                end else begin
                                    r_bit_cnt <= r_bit_cnt + 3'd1;
                                end
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // READ 9th BIT: Drive Master ACK/NACK to Slave
                // -------------------------------------------------------------
                ST_READ_ACK: begin
                    if (i_tick_4x) begin
                        case (r_phase)
                            3'd0: begin
                                o_scl_oe <= 1'b0; // SCL rising
                                r_phase  <= 3'd1;
                            end
                            3'd1: begin
                                // Hold SCL HIGH
                                r_phase  <= 3'd2;
                            end
                            3'd2: begin
                                o_scl_oe <= 1'b1; // SCL falling
                                r_phase  <= 3'd3;
                            end
                            default: begin // 3'd3
                                o_cmd_done <= 1'b1;
                                r_state    <= ST_IDLE;
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // STOP: SCL=0,SDA=0 -> SCL=1 (2q) -> SDA=1 (2q, bus free)
                // -------------------------------------------------------------
                ST_STOP: begin
                    if (i_tick_4x) begin
                        case (r_phase)
                            3'd0: begin
                                o_scl_oe <= 1'b0; // Release SCL HIGH while SDA=0
                                o_sda_oe <= 1'b1;
                                r_phase  <= 3'd1;
                            end
                            3'd1: begin
                                // Hold setup time (t_SU;STO = 2 quarters = 5.0 us)
                                r_phase  <= 3'd2;
                            end
                            3'd2: begin
                                o_sda_oe <= 1'b0; // Release SDA HIGH while SCL=1 (STOP!)
                                r_phase  <= 3'd3;
                            end
                            3'd3: begin
                                // Bus free time (t_BUF = 2 quarters = 5.0 us)
                                r_phase  <= 3'd4;
                            end
                            default: begin // 3'd4
                                o_cmd_done <= 1'b1;
                                r_state    <= ST_IDLE;
                            end
                        endcase
                    end
                end

                default: begin
                    r_state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
