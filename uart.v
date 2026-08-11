module baud_gen #(
    parameter CLK_FREQ   = 50_000_000,
    parameter BAUD_RATE  = 115200,
    parameter OVERSAMPLE = 16
)(
    input  wire clk,
    input  wire rst_n,
    output reg  tick
);

    localparam integer DIVISOR = CLK_FREQ / (BAUD_RATE * OVERSAMPLE);
    localparam integer CW      = (DIVISOR <= 1) ? 1 : $clog2(DIVISOR);

    reg [CW-1:0] cnt;

    initial begin
        if (DIVISOR < 1) begin
            $display("FATAL: baud_gen DIVISOR=%0d (<1). CLK_FREQ=%0d too low for BAUD_RATE=%0d x OVERSAMPLE=%0d",
                      DIVISOR, CLK_FREQ, BAUD_RATE, OVERSAMPLE);
            $finish;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt  <= {CW{1'b0}};
            tick <= 1'b0;
        end else if (cnt == DIVISOR - 1) begin
            cnt  <= {CW{1'b0}};
            tick <= 1'b1;
        end else begin
            cnt  <= cnt + 1'b1;
            tick <= 1'b0;
        end
    end

endmodule

module uart_fifo #(
    parameter WIDTH = 8,
    parameter DEPTH = 16
)(
    input  wire                   clk,
    input  wire                   rst_n,

    input  wire                   wr_en,
    input  wire [WIDTH-1:0]       wr_data,

    input  wire                   rd_en,
    output wire [WIDTH-1:0]       rd_data,

    output wire                   full,
    output wire                   empty,
    output wire [$clog2(DEPTH+1)-1:0] count
);

    localparam AW = $clog2(DEPTH);

    reg [WIDTH-1:0] mem [0:DEPTH-1];
    reg [AW-1:0]    wr_ptr, rd_ptr;
    reg [$clog2(DEPTH+1)-1:0] cnt;

    assign full  = (cnt == DEPTH);
    assign empty = (cnt == 0);
    assign count = cnt;

    assign rd_data = mem[rd_ptr];

    wire wr_ok = wr_en && !full;
    wire rd_ok = rd_en && !empty;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= {AW{1'b0}};
            rd_ptr <= {AW{1'b0}};
            cnt    <= 0;
        end else begin
            if (wr_ok) begin
                mem[wr_ptr] <= wr_data;
                wr_ptr      <= wr_ptr + 1'b1;
            end
            if (rd_ok) begin
                rd_ptr <= rd_ptr + 1'b1;
            end
            case ({wr_ok, rd_ok})
                2'b10:   cnt <= cnt + 1'b1;
                2'b01:   cnt <= cnt - 1'b1;
                default: cnt <= cnt;
            endcase
        end
    end

endmodule

module uart_tx #(
    parameter OVERSAMPLE = 16
)(
    input  wire       clk,
    input  wire       rst_n,

    input  wire        tick16,       
    input  wire [1:0]  parity_mode,  

    input  wire        load,         
    input  wire [7:0]  data_in,

    output reg          busy,
    output reg          txd
);

    localparam IDLE=3'd0, START=3'd1, DATA=3'd2, PARITY=3'd3, STOP=3'd4;

    reg [2:0] state;
    reg [3:0] tick_cnt;
    reg [2:0] bit_idx;
    reg [7:0] shifter;
    reg       parity_bit;

    wire parity_en = (parity_mode != 2'b00);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= IDLE;
            txd        <= 1'b1;   
            busy       <= 1'b0;
            tick_cnt   <= 4'd0;
            bit_idx    <= 3'd0;
            shifter    <= 8'd0;
            parity_bit <= 1'b0;
        end else begin
            case (state)
                IDLE: begin
                    txd <= 1'b1;
                    if (load) begin
                        busy       <= 1'b1;
                        shifter    <= data_in;
                        parity_bit <= (^data_in) ^ (parity_mode == 2'b10);
                        state      <= START;
                        tick_cnt   <= 4'd0;
                    end
                end

                START: begin
                    txd <= 1'b0;
                    if (tick16) begin
                        if (tick_cnt == OVERSAMPLE-1) begin
                            tick_cnt <= 4'd0;
                            bit_idx  <= 3'd0;
                            state    <= DATA;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                DATA: begin
                    txd <= shifter[0];
                    if (tick16) begin
                        if (tick_cnt == OVERSAMPLE-1) begin
                            tick_cnt <= 4'd0;
                            shifter  <= shifter >> 1;
                            if (bit_idx == 3'd7)
                                state <= parity_en ? PARITY : STOP;
                            else
                                bit_idx <= bit_idx + 1'b1;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                PARITY: begin
                    txd <= parity_bit;
                    if (tick16) begin
                        if (tick_cnt == OVERSAMPLE-1) begin
                            tick_cnt <= 4'd0;
                            state    <= STOP;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                STOP: begin
                    txd <= 1'b1;
                    if (tick16) begin
                        if (tick_cnt == OVERSAMPLE-1) begin
                            tick_cnt <= 4'd0;
                            busy     <= 1'b0;
                            state    <= IDLE;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule

module uart_rx #(
    parameter OVERSAMPLE = 16
)(
    input  wire       clk,
    input  wire       rst_n,

    input  wire       tick16,
    input  wire [1:0] parity_mode,   

    input  wire        rxd,

    output reg  [7:0]  data_out,
    output reg          data_valid,   
    output reg          parity_error, 
    output reg          frame_error   
);

    localparam IDLE=3'd0, START=3'd1, DATA=3'd2, PARITY=3'd3, STOP=3'd4;
    localparam MID = (OVERSAMPLE/2) - 1; 

    reg [2:0] state;
    reg [3:0] tick_cnt;
    reg [2:0] bit_idx;
    reg [7:0] shifter;
    reg       rx_parity_bit;
    reg rxd_meta, rxd_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rxd_meta <= 1'b1;
            rxd_sync <= 1'b1;
        end else begin
            rxd_meta <= rxd;
            rxd_sync <= rxd_meta;
        end
    end

    wire parity_en = (parity_mode != 2'b00);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= IDLE;
            tick_cnt      <= 4'd0;
            bit_idx       <= 3'd0;
            shifter       <= 8'd0;
            rx_parity_bit <= 1'b0;
            data_valid    <= 1'b0;
            data_out      <= 8'd0;
            parity_error  <= 1'b0;
            frame_error   <= 1'b0;
        end else begin
            data_valid <= 1'b0; 

            case (state)
                IDLE: begin
                    if (!rxd_sync) begin 
                        state    <= START;
                        tick_cnt <= 4'd0;
                    end
                end

                START: begin
                    if (tick16) begin
                        if (tick_cnt == MID) begin
                            if (rxd_sync) begin
                                state    <= IDLE;
                                tick_cnt <= 4'd0;
                            end else begin
                                tick_cnt <= tick_cnt + 1'b1;
                            end
                        end else if (tick_cnt == OVERSAMPLE-1) begin
                            tick_cnt <= 4'd0;
                            bit_idx  <= 3'd0;
                            state    <= DATA;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                DATA: begin
                    if (tick16) begin
                        if (tick_cnt == MID) begin
                            shifter <= {rxd_sync, shifter[7:1]};
                        end
                        if (tick_cnt == OVERSAMPLE-1) begin
                            tick_cnt <= 4'd0;
                            if (bit_idx == 3'd7)
                                state <= parity_en ? PARITY : STOP;
                            else
                                bit_idx <= bit_idx + 1'b1;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                PARITY: begin
                    if (tick16) begin
                        if (tick_cnt == MID)
                            rx_parity_bit <= rxd_sync;
                        if (tick_cnt == OVERSAMPLE-1) begin
                            tick_cnt <= 4'd0;
                            state    <= STOP;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                STOP: begin
                    if (tick16) begin
                        if (tick_cnt == MID) begin
                            frame_error <= !rxd_sync; 
                            if (parity_en)
                                parity_error <= ((^shifter) ^ rx_parity_bit) != (parity_mode == 2'b10);
                            else
                                parity_error <= 1'b0;
                            data_out   <= shifter;
                            data_valid <= 1'b1;
                        end
                        if (tick_cnt == OVERSAMPLE-1) begin
                            tick_cnt <= 4'd0;
                            state    <= IDLE;
                        end else begin
                            tick_cnt <= tick_cnt + 1'b1;
                        end
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule
module uart_top #(
    parameter CLK_FREQ   = 50_000_000,
    parameter BAUD_RATE  = 115200,
    parameter FIFO_DEPTH = 16
)(
    input  wire        clk,
    input  wire        rst_n,

   
    input  wire [1:0]  parity_mode,    

    input  wire [7:0]  tx_data,
    input  wire        tx_wr_en,
    output wire         tx_fifo_full,
    output wire         tx_fifo_empty,
    output wire         tx_busy,        
    output wire [7:0]   rx_data,
    output wire          rx_fifo_empty,  
    input  wire          rx_rd_en,
    output wire          rx_fifo_full,

    output wire          rx_parity_error,
    output wire          rx_frame_error,
    output reg            rx_overrun,
    input  wire           err_clear,

    input  wire        uart_rxd,
    output wire        uart_txd
);

    localparam OVERSAMPLE = 16;

    wire tick16;
    baud_gen #(
        .CLK_FREQ  (CLK_FREQ),
        .BAUD_RATE (BAUD_RATE),
        .OVERSAMPLE(OVERSAMPLE)
    ) u_baud_gen (
        .clk  (clk),
        .rst_n(rst_n),
        .tick (tick16)
    );

    wire [7:0] tx_pop_data;
    reg        tx_load;

    uart_fifo #(.WIDTH(8), .DEPTH(FIFO_DEPTH)) u_tx_fifo (
        .clk    (clk),
        .rst_n  (rst_n),
        .wr_en  (tx_wr_en),
        .wr_data(tx_data),
        .rd_en  (tx_load),      
        .rd_data(tx_pop_data),
        .full   (tx_fifo_full),
        .empty  (tx_fifo_empty),
        .count  ()
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            tx_load <= 1'b0;
        else
            tx_load <= (!tx_fifo_empty) && (!tx_busy) && (!tx_load);
    end

    uart_tx #(.OVERSAMPLE(OVERSAMPLE)) u_tx (
        .clk        (clk),
        .rst_n      (rst_n),
        .tick16     (tick16),
        .parity_mode(parity_mode),
        .load       (tx_load),
        .data_in    (tx_pop_data),
        .busy       (tx_busy),
        .txd        (uart_txd)
    );

    wire [7:0] rx_core_data;
    wire       rx_core_valid;

    uart_rx #(.OVERSAMPLE(OVERSAMPLE)) u_rx (
        .clk         (clk),
        .rst_n       (rst_n),
        .tick16      (tick16),
        .parity_mode (parity_mode),
        .rxd         (uart_rxd),
        .data_out    (rx_core_data),
        .data_valid  (rx_core_valid),
        .parity_error(rx_parity_error),
        .frame_error (rx_frame_error)
    );

    wire rx_push = rx_core_valid && !rx_fifo_full;

    uart_fifo #(.WIDTH(8), .DEPTH(FIFO_DEPTH)) u_rx_fifo (
        .clk    (clk),
        .rst_n  (rst_n),
        .wr_en  (rx_push),
        .wr_data(rx_core_data),
        .rd_en  (rx_rd_en),
        .rd_data(rx_data),
        .full   (rx_fifo_full),
        .empty  (rx_fifo_empty),
        .count  ()
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rx_overrun <= 1'b0;
        else if (rx_core_valid && rx_fifo_full)
            rx_overrun <= 1'b1;
        else if (err_clear)
            rx_overrun <= 1'b0;
    end

endmodule
