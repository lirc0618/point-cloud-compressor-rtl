// Byte-addressed dynamic-OBUF leaf storage. Frame clearing is sequential
// so the array remains a true dual-port BRAM rather than resettable FFs.
`timescale 1ns/1ps
module obuf_leaf_bank #(
    parameter ADDR_W=17,
    parameter DEPTH=1 << ADDR_W
) (
    input  wire              clk,
    input  wire              rst,
    input  wire              frame_start,
    output wire              ready,
    output reg               clear_done,
    input  wire              rd_en,
    input  wire [ADDR_W-1:0] rd_addr,
    output reg               rd_valid,
    output wire [7:0]        rd_data,
    input  wire              wr_en,
    output wire              wr_ready,
    input  wire [ADDR_W-1:0] wr_addr,
    input  wire [7:0]        wr_data
);
    // Each bank fits one 7-series RAMB36 (4096 x 8). A monolithic
    // 131072 x 8 array triggers illegal ADDR15 cascade connections in
    // Vivado 2024.1 on xc7z020. Explicit banks preserve one-cycle reads.
    localparam BANK_AW = ADDR_W > 12 ? 12 : ADDR_W;
    localparam BANK_DEPTH = 1 << BANK_AW;
    localparam BANKS = (DEPTH + BANK_DEPTH - 1) / BANK_DEPTH;
    wire [7:0] bank_read [0:BANKS-1];
    reg [ADDR_W-1:0] read_bank;
    reg clearing;
    reg initialized;
    reg [ADDR_W-1:0] clear_addr;
    wire [7:0] memory_read = bank_read[read_bank];
    reg [7:0] forwarded_data;
    reg forwarded_valid;
    assign ready=initialized && !clearing;
    assign wr_ready=ready && !frame_start;
    wire ordinary_write=wr_en && wr_ready;
    wire write_fire=clearing || ordinary_write;
    wire [ADDR_W-1:0] write_addr=clearing ? clear_addr : wr_addr;
    wire [7:0] write_data=clearing ? 8'd0 : wr_data;
    assign rd_data=forwarded_valid ? forwarded_data : memory_read;

    genvar bank;
    generate for(bank=0;bank<BANKS;bank=bank+1) begin : g_bank
        (* ram_style = "block" *) reg [7:0] memory [0:BANK_DEPTH-1];
        reg [7:0] read_q;
        assign bank_read[bank] = read_q;
        always @(posedge clk) begin
            if(rd_en && ready && !rst && !frame_start &&
               (rd_addr >> BANK_AW) == bank)
                read_q <= memory[rd_addr[BANK_AW-1:0]];
            if(write_fire && !rst && !frame_start &&
               (write_addr >> BANK_AW) == bank)
                memory[write_addr[BANK_AW-1:0]] <= write_data;
        end
    end endgenerate

    always @(posedge clk) begin
        rd_valid<=rd_en && ready && !rst && !frame_start;
        if(rst || frame_start) forwarded_valid<=0;
        else if(rd_en && ready) begin
            forwarded_valid<=write_fire && rd_addr==write_addr;
            if(write_fire && rd_addr==write_addr)
                forwarded_data<=write_data;
        end
        if(rst || frame_start) read_bank<=0;
        else if(rd_en && ready) read_bank<=rd_addr >> BANK_AW;
    end
    always @(posedge clk) begin
        if(rst) begin
            clearing<=0;
            initialized<=0;
            clear_addr<=0;
            clear_done<=0;
        end else begin
            clear_done<=0;
            if(frame_start) begin
                clearing<=1;
                initialized<=0;
                clear_addr<=0;
            end else if(clearing) begin
                if(clear_addr==DEPTH-1) begin
                    clearing<=0;
                    initialized<=1;
                    clear_done<=1;
                end else clear_addr<=clear_addr+1'b1;
            end
        end
    end
endmodule
