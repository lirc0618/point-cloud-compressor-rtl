// One depth bank for a lazy-split OBUF tree. A and B children occupy a
// contiguous pair; allocation takes two write clocks on the BRAM port.
`timescale 1ns/1ps
module obuf_node_bank #(
    parameter ADDR_W = 11,
    parameter DATA_W = 48,
    parameter DEPTH = 1 << ADDR_W,
    parameter RESET_ALLOC = 0
) (
    input  wire                  clk,
    input  wire                  rst,
    input  wire                  frame_start,
    input  wire                  rd_en,
    input  wire [ADDR_W-1:0]     rd_addr,
    output reg                   rd_valid,
    output wire [DATA_W-1:0]     rd_data,
    input  wire                  wr_en,
    output wire                  wr_ready,
    input  wire [ADDR_W-1:0]     wr_addr,
    input  wire [DATA_W-1:0]     wr_data,
    input  wire                  alloc_valid,
    output wire                  alloc_ready,
    input  wire [DATA_W-1:0]     alloc_left,
    input  wire [DATA_W-1:0]     alloc_right,
    output reg                   alloc_done,
    output reg  [ADDR_W-1:0]     alloc_base,
    output reg                   overflow,
    output wire [ADDR_W:0]      used
);
    (* ram_style = "block" *) reg [DATA_W-1:0] memory [0:DEPTH-1];
    reg [DATA_W-1:0] memory_read, forwarded_data;
    reg forwarded_valid;
    reg [ADDR_W:0] next_free;
    reg second_write;
    reg [DATA_W-1:0] right_latched;
    assign used = next_free;
    // A normal write wins if both clients request the sole write port.
    assign wr_ready = !second_write && !frame_start;
    assign alloc_ready = !second_write && !wr_en && !frame_start &&
                         (next_free <= DEPTH-2);
    wire alloc_fire = alloc_valid && alloc_ready;
    wire wr_fire = wr_en && wr_ready;
    wire [ADDR_W-1:0] write_addr = second_write ? alloc_base + 1'b1 :
                                   alloc_fire ? next_free[ADDR_W-1:0] : wr_addr;
    wire [DATA_W-1:0] write_data = second_write ? right_latched :
                                   alloc_fire ? alloc_left : wr_data;
    wire write_fire = second_write || alloc_fire || wr_fire;
    assign rd_data = forwarded_valid ? forwarded_data : memory_read;

    // Port A reads; port B writes. Explicit forwarding defines same-address
    // read/write behavior independently of the FPGA BRAM collision mode.
    always @(posedge clk) begin
        rd_valid <= rd_en && !rst && !frame_start;
        if(rst || frame_start) forwarded_valid <= 0;
        else if(rd_en)
            forwarded_valid <= write_fire && rd_addr == write_addr;
        if(rd_en) forwarded_data <= write_data;
        if(rd_en && !rst && !frame_start) begin
            memory_read <= memory[rd_addr];
        end
        if(write_fire && !rst && !frame_start)
            memory[write_addr] <= write_data;
    end

    always @(posedge clk) begin
        if(rst || frame_start) begin
            next_free <= RESET_ALLOC;
            second_write <= 0;
            right_latched <= 0;
            alloc_done <= 0;
            alloc_base <= 0;
            overflow <= 0;
        end else begin
            alloc_done <= 0;
            if(second_write) begin
                second_write <= 0;
                alloc_done <= 1;
            end else if(alloc_fire) begin
                alloc_base <= next_free[ADDR_W-1:0];
                right_latched <= alloc_right;
                next_free <= next_free + 2'd2;
                second_write <= 1;
            end else if(alloc_valid && next_free > DEPTH-2) begin
                overflow <= 1;
            end
        end
    end
endmodule
