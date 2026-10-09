// One pipeline level of the lazy OBUF tree. Normal context updates are
// one-per-clock with same-address forwarding from obuf_node_bank. A split
// or leaf creation is reported to the global exception sequencer.
`timescale 1ns/1ps
module obuf_node_stage #(
    parameter STAGE=0,
    parameter ADDR_W=11,
    parameter DEPTH=1 << ADDR_W,
    parameter RESET_ALLOC=0
) (
    input  wire              clk,
    input  wire              rst,
    input  wire              frame_start,
    input  wire              advance,
    input  wire              in_valid,
    input  wire              in_resolved,
    input  wire              in_leaf_pending,
    input  wire [ADDR_W-1:0] in_addr,
    input  wire [3:0]        in_map,
    input  wire              in_bit,
    input  wire [12:0]       in_i,
    input  wire [6:0]        in_j,
    input  wire [3:0]        in_root_level,
    input  wire [8:0]        in_leaf_idx,
    input  wire [7:0]        in_obuf,
    input  wire              exception_done,
    output reg               out_valid,
    output wire              out_resolved,
    output wire              out_leaf_pending,
    output wire [ADDR_W-1:0] out_addr,
    output reg  [3:0]        out_map,
    output reg               out_bit,
    output reg  [12:0]       out_i,
    output reg  [6:0]        out_j,
    output reg  [3:0]        out_root_level,
    output wire [8:0]        out_leaf_idx,
    output wire [7:0]        out_obuf,
    output wire              split_req,
    output wire              leaf_create_req,
    output wire [7:0]        event_ctxnew,
    output reg  [ADDR_W-1:0] event_addr,
    // Maintenance port: used during global stalls for root init and splits.
    input  wire              ext_wr_en,
    input  wire [ADDR_W-1:0] ext_wr_addr,
    input  wire [47:0]       ext_wr_data,
    input  wire              ext_alloc_valid,
    output wire              ext_alloc_ready,
    input  wire [47:0]       ext_alloc_left,
    input  wire [47:0]       ext_alloc_right,
    output wire              ext_alloc_done,
    output wire [ADDR_W-1:0] ext_alloc_base,
    output wire              overflow,
    output wire [ADDR_W:0]  used
);
    reg hold_resolved,hold_leaf_pending;
    reg [8:0] hold_leaf_idx;
    reg [7:0] hold_obuf;
    wire [47:0] node_word;
    wire node_valid,wr_ready;
    wire node_split=node_word[0];
    wire node_leaf=node_word[1];
    wire [ADDR_W-1:0] child_base=node_word[12:2];
    wire [8:0] node_leaf_idx=node_word[21:13];
    wire [7:0] node_ctx=node_word[35:28];
    wire [7:0] node_nseen=node_word[43:36];
    function [7:0] delta_of;
        input [3:0] index;
        case(index)
        0:delta_of=0; 1:delta_of=1; 2:delta_of=1; 3:delta_of=2;
        4:delta_of=4; 5:delta_of=7; 6:delta_of=9; 7:delta_of=11;
        8:delta_of=14; 9:delta_of=16; 10:delta_of=19; 11:delta_of=23;
        12:delta_of=22; 13:delta_of=22; 14:delta_of=20;
        default:delta_of=15;
        endcase
    endfunction
    wire [7:0] new_ctx=out_bit ?
        node_ctx+delta_of((8'hFF-node_ctx)>>4) :
        node_ctx-delta_of(node_ctx>>4);
    assign event_ctxnew=new_ctx;
    // The threshold is a function of the old byte and bit only. A small
    // combinational ROM removes the update/absolute-value chain from the
    // same-cycle write-enable path.
    reg [3:0] threshold_rom [0:511];
    initial begin
`include "obuf_threshold.vh"
    end
    wire [3:0] threshold=threshold_rom[{out_bit,node_ctx}];
    wire [7:0] new_nseen=node_nseen+8'd1;
    wire active=out_valid && !hold_resolved && !node_split && !node_leaf;
    wire reached=active && new_nseen>=threshold;
    assign split_req=reached && out_root_level>STAGE && !exception_done;
    assign leaf_create_req=reached && out_root_level==STAGE && !exception_done;
    wire [47:0] updated_word={4'd0,new_nseen,new_ctx,node_word[27:0]};
    // Commit a held token once, even if another stage stalls the pipeline.
    // An exceptional token's provisional write is replaced by maintenance
    // before any later read. This removes the global stall network from the
    // local BRAM write path and prevents repeated writes while held.
    reg committed;
    wire normal_wr=active && !committed && !exception_done;
    wire bank_wr=ext_wr_en || normal_wr;
    wire [ADDR_W-1:0] bank_wr_addr=ext_wr_en ? ext_wr_addr : event_addr;
    wire [47:0] bank_wr_data=ext_wr_en ? ext_wr_data : updated_word;
    wire [3:0] child_bit_index=out_root_level-STAGE-1;
    wire child_bit=(out_i>>4)>>child_bit_index;
    assign out_addr=hold_resolved || !node_split ? event_addr :
                    child_base+child_bit;
    assign out_resolved=hold_resolved ||
                        (out_valid && !hold_resolved && !node_split);
    assign out_leaf_pending=hold_leaf_pending ||
                            (out_valid && !hold_resolved && node_leaf);
    assign out_leaf_idx=hold_leaf_pending ? hold_leaf_idx :
                        node_leaf ? node_leaf_idx : 9'd0;
    assign out_obuf=hold_resolved ? hold_obuf : node_ctx;
    obuf_node_bank #(.ADDR_W(ADDR_W),.DATA_W(48),.DEPTH(DEPTH),
                     .RESET_ALLOC(RESET_ALLOC)) bank (
        .clk(clk),.rst(rst),.frame_start(frame_start),
        .rd_en(advance && in_valid && !in_resolved),.rd_addr(in_addr),
        .rd_valid(node_valid),.rd_data(node_word),
        .wr_en(bank_wr),.wr_ready(wr_ready),.wr_addr(bank_wr_addr),
        .wr_data(bank_wr_data),.alloc_valid(ext_alloc_valid),
        .alloc_ready(ext_alloc_ready),.alloc_left(ext_alloc_left),
        .alloc_right(ext_alloc_right),.alloc_done(ext_alloc_done),
        .alloc_base(ext_alloc_base),.overflow(overflow),.used(used)
    );
    always @(posedge clk) begin
        if(rst || frame_start) begin
            committed<=0;
            out_valid<=0;
            hold_resolved<=0;
            hold_leaf_pending<=0;
            event_addr<=0;
            out_map<=0;out_bit<=0;out_i<=0;out_j<=0;
            out_root_level<=0;hold_leaf_idx<=0;hold_obuf<=0;
        end else if(advance) begin
            committed<=0;
            out_valid<=in_valid;
            hold_resolved<=in_resolved;
            hold_leaf_pending<=in_leaf_pending;
            event_addr<=in_addr;
            out_map<=in_map;out_bit<=in_bit;out_i<=in_i;out_j<=in_j;
            out_root_level<=in_root_level;
            hold_leaf_idx<=in_leaf_idx;hold_obuf<=in_obuf;
        end else if(normal_wr) committed<=1;
    end
endmodule
