// Pipelined, BRAM-resident dynamic OBUF for the M2c command path.
// Ordered output is separated from tree maintenance by a leaf-result slot
// and one registered output slot. Capacity overflow is sticky.
`timescale 1ns/1ps
module obuf_evolve_sparse (
    input  wire        clk,
    input  wire        rst,
    input  wire        frame_start,
    output wire        frame_ready,
    input  wire        cmd_valid,
    output wire        cmd_ready,
    input  wire [3:0]  cmd_map,
    input  wire        cmd_bit,
    input  wire [12:0] cmd_i,
    input  wire [6:0]  cmd_j,
    output reg         out_valid,
    input  wire        out_ready,
    output reg  [7:0]  out_obuf,
    output reg  [3:0]  out_map,
    output reg         out_bit,
    output wire        error,
    output wire [31:0] split_count,
    output wire [31:0] leaf_count,
    output wire [31:0] reuse_count
);
    localparam STAGES=10,AW=11;
    localparam [47:0] ROOT_NODE=
        {4'd0,8'd0,8'd127,15'd0,11'd0,1'b0,1'b0};
    reg root_init,init_seen;
    reg [10:0] root_init_addr;
    always @(posedge clk) begin
        if(rst) begin
            root_init<=0;init_seen<=0;root_init_addr<=0;
        end else if(frame_start) begin
            root_init<=1;init_seen<=1;root_init_addr<=0;
        end else if(root_init) begin
            if(root_init_addr==11'd1183) root_init<=0;
            else root_init_addr<=root_init_addr+11'd1;
        end
    end

    wire tree_bad,tree_out_valid,tree_leaf_pending,tree_out_bit;
    wire [8:0] tree_leaf_idx;
    wire [7:0] tree_obuf;
    wire [3:0] tree_map;
    wire [12:0] tree_i;
    wire [6:0] tree_j;
    wire [STAGES-1:0] split_req,leaf_req,node_overflow;
    wire [STAGES*8-1:0] event_ctxnew;
    wire [STAGES*AW-1:0] event_addr,alloc_base;
    wire [STAGES*4-1:0] event_map;
    wire [STAGES*13-1:0] event_i;
    wire [STAGES*(AW+1)-1:0] node_used;
    wire [STAGES-1:0] alloc_ready,alloc_done;
    wire [STAGES-1:0] split_done,leaf_done;
    wire [STAGES-1:0] split_wr_en,leaf_wr_en_node,split_alloc_valid;
    wire [STAGES*AW-1:0] split_wr_addr,leaf_wr_addr_node;
    wire [STAGES*48-1:0] split_wr_data,leaf_wr_data_node;
    wire [STAGES*48-1:0] alloc_left,alloc_right;
    wire split_busy,split_active,split_error,leaf_busy,leaf_active,leaf_error;
    wire global_advance;
    reg commit_phase;
    reg event_captured;
    reg [STAGES-1:0] split_req_q,leaf_req_q;
    reg [STAGES*8-1:0] event_ctxnew_q;
    reg [STAGES*AW-1:0] event_addr_q;
    reg [STAGES*4-1:0] event_map_q;
    reg [STAGES*13-1:0] event_i_q;
    wire [STAGES-1:0] split_pending=split_req_q & ~split_done;
    wire [STAGES-1:0] leaf_pending=leaf_req_q & ~leaf_done;
    wire [STAGES-1:0] tree_wr_en=split_wr_en | leaf_wr_en_node |
                                    {{(STAGES-1){1'b0}},root_init};
    wire [STAGES*AW-1:0] tree_wr_addr=split_wr_addr | leaf_wr_addr_node |
                                             (root_init ?
                                              {{((STAGES-1)*AW){1'b0}},root_init_addr} :
                                              {(STAGES*AW){1'b0}});
    wire [STAGES*48-1:0] tree_wr_data=split_wr_data | leaf_wr_data_node |
                                             (root_init ?
                                              {{((STAGES-1)*48){1'b0}},ROOT_NODE} :
                                              {(STAGES*48){1'b0}});
    assign error=tree_bad || split_error || leaf_error || (|node_overflow);
    wire leaf_ready;
    assign frame_ready=init_seen && !root_init && leaf_ready && !error;
    // A bank read advances all tokens on one edge. The following edge
    // commits ordinary updates and registers any exception before another
    // read can advance. This breaks the BRAM->global-stall timing path.
    always @(posedge clk) begin
        if(rst || frame_start) begin
            commit_phase<=0;event_captured<=0;
            split_req_q<=0;leaf_req_q<=0;
            event_ctxnew_q<=0;event_addr_q<=0;
            event_map_q<=0;event_i_q<=0;
        end else if(global_advance) begin
            commit_phase<=1;
            event_captured<=0;
            split_req_q<=0;leaf_req_q<=0;
        end else begin
            if(commit_phase && !event_captured) begin
                event_captured<=1;
                split_req_q<=split_req;
                leaf_req_q<=leaf_req;
                event_ctxnew_q<=event_ctxnew;
                event_addr_q<=event_addr;
                event_map_q<=event_map;
                event_i_q<=event_i;
            end
            if(commit_phase && !split_active && !leaf_active &&
                    !(|split_pending) && !(|leaf_pending) &&
                    (event_captured || (!(|split_req) && !(|leaf_req))))
                commit_phase<=0;
        end
    end

    obuf_tree_pipeline tree (
        .clk(clk),.rst(rst),.frame_start(frame_start),.advance(global_advance),
        .cmd_valid(cmd_valid),.cmd_ready(cmd_ready),.cmd_map(cmd_map),
        .cmd_bit(cmd_bit),.cmd_i(cmd_i),.cmd_j(cmd_j),
        .bad_config(tree_bad),.out_valid(tree_out_valid),
        .out_leaf_pending(tree_leaf_pending),.out_leaf_idx(tree_leaf_idx),
        .out_obuf(tree_obuf),.out_map(tree_map),.out_bit(tree_out_bit),
        .out_i(tree_i),.out_j(tree_j),.split_req(split_req),
        .leaf_create_req(leaf_req),.event_ctxnew(event_ctxnew),
        .event_addr(event_addr),.event_map(event_map),.event_i(event_i),
        .exception_done(split_done | leaf_done),
        .ext_wr_en(tree_wr_en),.ext_wr_addr(tree_wr_addr),
        .ext_wr_data(tree_wr_data),.ext_alloc_valid(split_alloc_valid),
        .ext_alloc_ready(alloc_ready),.ext_alloc_left(alloc_left),
        .ext_alloc_right(alloc_right),.ext_alloc_done(alloc_done),
        .ext_alloc_base(alloc_base),.overflow(node_overflow),.used(node_used)
    );
    obuf_split_sequencer split_seq (
        .clk(clk),.rst(rst),.frame_start(frame_start),
        .pipeline_advance(global_advance),.split_req(split_pending),
        .event_ctxnew(event_ctxnew_q),.event_addr(event_addr_q),
        .alloc_ready(alloc_ready),.alloc_done(alloc_done),
        .alloc_base(alloc_base),.bank_overflow(node_overflow),
        .busy(split_busy),.active(split_active),.error(split_error),
        .exception_done(split_done),
        .ext_alloc_valid(split_alloc_valid),.ext_alloc_left(alloc_left),
        .ext_alloc_right(alloc_right),.ext_wr_en(split_wr_en),
        .ext_wr_addr(split_wr_addr),.ext_wr_data(split_wr_data),
        .split_count(split_count)
    );

    wire leaf_seq_rd_en,leaf_seq_wr_en,leaf_clear_done,leaf_rd_valid;
    wire [16:0] leaf_seq_rd_addr,leaf_seq_wr_addr;
    wire [7:0] leaf_seq_wr_data,leaf_rd_data;
    wire leaf_wr_ready;
    obuf_leaf_sequencer leaf_seq (
        .clk(clk),.rst(rst),.frame_start(frame_start),
        .enable(frame_ready && !split_busy && !leaf_token_valid),
        .pipeline_advance(global_advance),.leaf_req(leaf_pending),
        .event_ctxnew(event_ctxnew_q),.event_addr(event_addr_q),
        .event_map(event_map_q),.event_i(event_i_q),
        .leaf_ready(leaf_ready),.leaf_rd_en(leaf_seq_rd_en),
        .leaf_rd_addr(leaf_seq_rd_addr),.leaf_rd_data(leaf_rd_data),
        .leaf_wr_en(leaf_seq_wr_en),.leaf_wr_addr(leaf_seq_wr_addr),
        .leaf_wr_data(leaf_seq_wr_data),.busy(leaf_busy),
        .active(leaf_active),
        .error(leaf_error),.exception_done(leaf_done),
        .ext_wr_en(leaf_wr_en_node),.ext_wr_addr(leaf_wr_addr_node),
        .ext_wr_data(leaf_wr_data_node),.leaf_count(leaf_count),
        .reuse_count(reuse_count)
    );

    reg leaf_token_valid,leaf_token_is_leaf,leaf_token_bit;
    reg [3:0] leaf_token_map;
    reg [7:0] leaf_token_obuf;
    reg [16:0] leaf_token_addr;
    wire output_slot=!out_valid || out_ready;
    wire leaf_token_push=leaf_token_valid && output_slot;
    assign global_advance=frame_ready && !commit_phase &&
                          (!leaf_token_valid || output_slot);
    wire tree_leaf_rd_en=global_advance && tree_out_valid && tree_leaf_pending;
    wire [16:0] tree_leaf_addr={tree_map,tree_leaf_idx,tree_i[3:0]};
    wire normal_leaf_wr=leaf_token_push && leaf_token_is_leaf;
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
    wire [7:0] leaf_updated=leaf_token_bit ?
        leaf_rd_data+delta_of((8'hFF-leaf_rd_data)>>4) :
        leaf_rd_data-delta_of(leaf_rd_data>>4);
    obuf_leaf_bank leaf_bank (
        .clk(clk),.rst(rst),.frame_start(frame_start),
        .ready(leaf_ready),.clear_done(leaf_clear_done),
        .rd_en(leaf_seq_rd_en || tree_leaf_rd_en),
        .rd_addr(leaf_seq_rd_en ? leaf_seq_rd_addr : tree_leaf_addr),
        .rd_valid(leaf_rd_valid),.rd_data(leaf_rd_data),
        .wr_en(leaf_seq_wr_en || normal_leaf_wr),
        .wr_ready(leaf_wr_ready),
        .wr_addr(leaf_seq_wr_en ? leaf_seq_wr_addr : leaf_token_addr),
        .wr_data(leaf_seq_wr_en ? leaf_seq_wr_data : leaf_updated)
    );
    always @(posedge clk) begin
        if(rst || frame_start) begin
            leaf_token_valid<=0;leaf_token_is_leaf<=0;
            leaf_token_bit<=0;leaf_token_map<=0;
            leaf_token_obuf<=0;leaf_token_addr<=0;
            out_valid<=0;out_obuf<=0;out_map<=0;out_bit<=0;
        end else begin
            if(output_slot) begin
                if(leaf_token_push) begin
                    out_valid<=1;
                    out_obuf<=leaf_token_is_leaf ? leaf_rd_data : leaf_token_obuf;
                    out_map<=leaf_token_map;
                    out_bit<=leaf_token_bit;
                end else if(out_valid && out_ready) out_valid<=0;
            end
            if(global_advance) begin
                leaf_token_valid<=tree_out_valid;
                leaf_token_is_leaf<=tree_leaf_pending;
                leaf_token_bit<=tree_out_bit;
                leaf_token_map<=tree_map;
                leaf_token_obuf<=tree_obuf;
                leaf_token_addr<=tree_leaf_addr;
            end else if(leaf_token_push) leaf_token_valid<=0;
        end
    end
endmodule
