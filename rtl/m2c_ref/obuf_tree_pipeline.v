// Fixed-latency, ten-level lazy OBUF traversal. Exceptional split/leaf
// creation requests hold the entire pipeline until maintenance completes.
`timescale 1ns/1ps
module obuf_tree_pipeline #(
    parameter ADDR_W=11,
    parameter STAGES=10
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    frame_start,
    input  wire                    advance,
    input  wire                    cmd_valid,
    output wire                    cmd_ready,
    input  wire [3:0]              cmd_map,
    input  wire                    cmd_bit,
    input  wire [12:0]             cmd_i,
    input  wire [6:0]              cmd_j,
    output reg                     bad_config,
    output wire                    out_valid,
    output wire                    out_leaf_pending,
    output wire [8:0]              out_leaf_idx,
    output wire [7:0]              out_obuf,
    output wire [3:0]              out_map,
    output wire                    out_bit,
    output wire [12:0]             out_i,
    output wire [6:0]              out_j,
    output wire [STAGES-1:0]       split_req,
    output wire [STAGES-1:0]       leaf_create_req,
    output wire [STAGES*8-1:0]     event_ctxnew,
    output wire [STAGES*ADDR_W-1:0] event_addr,
    output wire [STAGES*4-1:0]     event_map,
    output wire [STAGES*13-1:0]    event_i,
    input  wire [STAGES-1:0]       exception_done,
    input  wire [STAGES-1:0]       ext_wr_en,
    input  wire [STAGES*ADDR_W-1:0] ext_wr_addr,
    input  wire [STAGES*48-1:0]    ext_wr_data,
    input  wire [STAGES-1:0]       ext_alloc_valid,
    output wire [STAGES-1:0]       ext_alloc_ready,
    input  wire [STAGES*48-1:0]    ext_alloc_left,
    input  wire [STAGES*48-1:0]    ext_alloc_right,
    output wire [STAGES-1:0]       ext_alloc_done,
    output wire [STAGES*ADDR_W-1:0] ext_alloc_base,
    output wire [STAGES-1:0]       overflow,
    output wire [STAGES*(ADDR_W+1)-1:0] used
);
    reg [10:0] root_base;
    reg [3:0] root_level;
    reg [3:0] s1b,s2b;
    always_comb begin
        case(cmd_map)
        0:begin root_base=0;s1b=12;s2b=4;end
        1:begin root_base=16;s1b=12;s2b=7;end
        2:begin root_base=144;s1b=12;s2b=7;end
        3:begin root_base=272;s1b=12;s2b=6;end
        4:begin root_base=336;s1b=12;s2b=4;end
        5:begin root_base=352;s1b=12;s2b=7;end
        6:begin root_base=480;s1b=12;s2b=7;end
        7:begin root_base=608;s1b=12;s2b=6;end
        8:begin root_base=672;s1b=13;s2b=6;end
        9:begin root_base=736;s1b=13;s2b=6;end
        10:begin root_base=800;s1b=13;s2b=6;end
        11:begin root_base=864;s1b=11;s2b=6;end
        12:begin root_base=928;s1b=13;s2b=6;end
        13:begin root_base=992;s1b=13;s2b=6;end
        14:begin root_base=1056;s1b=13;s2b=6;end
        default:begin root_base=1120;s1b=11;s2b=6;end
        endcase
        root_level=s1b-4;
    end
    wire input_legal=({1'b0,cmd_i} < (14'd1 << s1b)) &&
                     ({1'b0,cmd_j} < (8'd1 << s2b));
    assign cmd_ready=advance && !rst && !frame_start && input_legal;
    always @(posedge clk) begin
        if(rst || frame_start) bad_config<=0;
        else if(cmd_valid && advance && !input_legal) bad_config<=1;
    end

    wire valid [0:STAGES];
    wire resolved [0:STAGES];
    wire leaf_pending [0:STAGES];
    wire [ADDR_W-1:0] addr [0:STAGES];
    wire [3:0] map_id [0:STAGES];
    wire bit_value [0:STAGES];
    wire [12:0] ctx_i [0:STAGES];
    wire [6:0] ctx_j [0:STAGES];
    wire [3:0] level [0:STAGES];
    wire [8:0] leaf_idx [0:STAGES];
    wire [7:0] obuf [0:STAGES];
    assign valid[0]=cmd_valid && cmd_ready;
    assign resolved[0]=0;
    assign leaf_pending[0]=0;
    assign addr[0]=root_base+cmd_j;
    assign map_id[0]=cmd_map;
    assign bit_value[0]=cmd_bit;
    assign ctx_i[0]=cmd_i;
    assign ctx_j[0]=cmd_j;
    assign level[0]=root_level;
    assign leaf_idx[0]=0;
    assign obuf[0]=0;
    genvar stage;
    generate for(stage=0;stage<STAGES;stage=stage+1) begin: g_stage
        assign event_map[stage*4 +: 4]=map_id[stage+1];
        assign event_i[stage*13 +: 13]=ctx_i[stage+1];
        obuf_node_stage #(.STAGE(stage),.ADDR_W(ADDR_W),
                          .RESET_ALLOC(stage==0 ? 1184 : 0)) unit (
            .clk(clk),.rst(rst),.frame_start(frame_start),.advance(advance),
            .in_valid(valid[stage]),.in_resolved(resolved[stage]),
            .in_leaf_pending(leaf_pending[stage]),.in_addr(addr[stage]),
            .in_map(map_id[stage]),.in_bit(bit_value[stage]),
            .in_i(ctx_i[stage]),.in_j(ctx_j[stage]),
            .in_root_level(level[stage]),.in_leaf_idx(leaf_idx[stage]),
            .in_obuf(obuf[stage]),.exception_done(exception_done[stage]),
            .out_valid(valid[stage+1]),.out_resolved(resolved[stage+1]),
            .out_leaf_pending(leaf_pending[stage+1]),.out_addr(addr[stage+1]),
            .out_map(map_id[stage+1]),.out_bit(bit_value[stage+1]),
            .out_i(ctx_i[stage+1]),.out_j(ctx_j[stage+1]),
            .out_root_level(level[stage+1]),.out_leaf_idx(leaf_idx[stage+1]),
            .out_obuf(obuf[stage+1]),.split_req(split_req[stage]),
            .leaf_create_req(leaf_create_req[stage]),
            .event_ctxnew(event_ctxnew[stage*8 +: 8]),
            .event_addr(event_addr[stage*ADDR_W +: ADDR_W]),
            .ext_wr_en(ext_wr_en[stage]),
            .ext_wr_addr(ext_wr_addr[stage*ADDR_W +: ADDR_W]),
            .ext_wr_data(ext_wr_data[stage*48 +: 48]),
            .ext_alloc_valid(ext_alloc_valid[stage]),
            .ext_alloc_ready(ext_alloc_ready[stage]),
            .ext_alloc_left(ext_alloc_left[stage*48 +: 48]),
            .ext_alloc_right(ext_alloc_right[stage*48 +: 48]),
            .ext_alloc_done(ext_alloc_done[stage]),
            .ext_alloc_base(ext_alloc_base[stage*ADDR_W +: ADDR_W]),
            .overflow(overflow[stage]),
            .used(used[stage*(ADDR_W+1) +: ADDR_W+1])
        );
    end endgenerate
    assign out_valid=valid[STAGES];
    assign out_leaf_pending=leaf_pending[STAGES];
    assign out_leaf_idx=leaf_idx[STAGES];
    assign out_obuf=obuf[STAGES];
    assign out_map=map_id[STAGES];
    assign out_bit=bit_value[STAGES];
    assign out_i=ctx_i[STAGES];
    assign out_j=ctx_j[STAGES];
endmodule
