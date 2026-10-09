// Services lazy-tree leaf creation. The occupied-row reuse search matches
// the C model's first-minimum choice within the local 512-row capacity.
`timescale 1ns/1ps
module obuf_leaf_sequencer #(
    parameter STAGES=10,
    parameter NODE_ADDR_W=11,
    parameter ROWS_PER_MAP=512
) (
    input  wire                       clk,
    input  wire                       rst,
    input  wire                       frame_start,
    input  wire                       enable,
    input  wire                       pipeline_advance,
    input  wire [STAGES-1:0]          leaf_req,
    input  wire [STAGES*8-1:0]        event_ctxnew,
    input  wire [STAGES*NODE_ADDR_W-1:0] event_addr,
    input  wire [STAGES*4-1:0]        event_map,
    input  wire [STAGES*13-1:0]       event_i,
    input  wire                       leaf_ready,
    output reg                        leaf_rd_en,
    output reg  [16:0]                leaf_rd_addr,
    input  wire [7:0]                 leaf_rd_data,
    output reg                        leaf_wr_en,
    output reg  [16:0]                leaf_wr_addr,
    output reg  [7:0]                 leaf_wr_data,
    output wire                       busy,
    output wire                       active,
    output reg                        error,
    output reg  [STAGES-1:0]          exception_done,
    output reg  [STAGES-1:0]          ext_wr_en,
    output reg  [STAGES*NODE_ADDR_W-1:0] ext_wr_addr,
    output reg  [STAGES*48-1:0]       ext_wr_data,
    output reg  [31:0]                leaf_count,
    output reg  [31:0]                reuse_count
);
    localparam IDLE=0,CHECK_REQ=1,CHECK_RESP=2,FILL=3,
               SEARCH_REQ=4,SEARCH_RESP=5,WRITE_PARENT=6,
               SEARCH_COMMIT=7,SEARCH_EVAL=8;
    reg [3:0] state;
    reg [3:0] selected,selected_map,fill_slot,selected_slot;
    reg [8:0] selected_row,selected_leaf_idx,candidate,best_row;
    reg [8:0] best_distance;
    reg [7:0] search_data;
    reg [8:0] search_distance,search_chosen_row;
    reg search_better,search_last;
    reg [7:0] selected_ctx;
    reg [NODE_ADDR_W-1:0] selected_addr;
    reg [9:0] leaf_n [0:15];
    integer reset_i,pick;
    reg [3:0] first_pending;
    // Each stage already suppresses its request when exception_done is set.
    wire [STAGES-1:0] pending=leaf_req;
    assign active=(state!=IDLE);
    assign busy=active || (|leaf_req);
    always @* begin
        first_pending=0;
        for(pick=STAGES-1;pick>=0;pick=pick-1)
            if(pending[pick]) first_pending=pick[3:0];
    end
    wire [16:0] row_base={selected_map,selected_row,4'd0};
    wire [16:0] candidate_addr={selected_map,candidate,selected_slot};
    wire [8:0] distance=selected_ctx>=search_data ?
                        selected_ctx-search_data : search_data-selected_ctx;
    wire better=distance<best_distance;
    wire [8:0] chosen_row=better ? candidate : best_row;
    wire [9:0] search_end={1'b0,selected_row}+10'd20;
    wire last_candidate=({1'b0,candidate}+10'd1>=search_end) ||
                        candidate==ROWS_PER_MAP-1;
    wire [47:0] parent_word={4'd0,8'd0,8'd0,{6'd0,selected_leaf_idx},
                             11'd0,1'b1,1'b0};
    always @* begin
        leaf_rd_en=0;leaf_rd_addr=0;
        leaf_wr_en=0;leaf_wr_addr=0;leaf_wr_data=0;
        ext_wr_en=0;ext_wr_addr=0;ext_wr_data=0;
        if(state==CHECK_REQ) begin
            leaf_rd_en=1;
            leaf_rd_addr=row_base;
        end else if(state==SEARCH_REQ) begin
            leaf_rd_en=1;
            leaf_rd_addr=candidate_addr;
        end else if(state==FILL) begin
            leaf_wr_en=1;
            leaf_wr_addr=row_base+fill_slot;
            leaf_wr_data=selected_ctx;
        end else if(state==WRITE_PARENT) begin
            ext_wr_en[selected]=1;
            ext_wr_addr[selected*NODE_ADDR_W +: NODE_ADDR_W]=selected_addr;
            ext_wr_data[selected*48 +: 48]=parent_word;
        end
    end
    always @(posedge clk) begin
        if(rst || frame_start) begin
            state<=IDLE;
            selected<=0;selected_map<=0;selected_ctx<=0;selected_slot<=0;
            selected_addr<=0;selected_row<=0;selected_leaf_idx<=0;
            fill_slot<=0;candidate<=0;best_row<=0;best_distance<=0;
            search_data<=0;search_distance<=0;search_chosen_row<=0;
            search_better<=0;search_last<=0;
            error<=0;exception_done<=0;leaf_count<=0;reuse_count<=0;
            for(reset_i=0;reset_i<16;reset_i=reset_i+1) leaf_n[reset_i]<=0;
        end else begin
            if(pipeline_advance) exception_done<=0;
            case(state)
            IDLE: if(enable && |pending && !error) begin
                selected<=first_pending;
                selected_map<=event_map[first_pending*4 +: 4];
                selected_ctx<=event_ctxnew[first_pending*8 +: 8];
                selected_addr<=event_addr[first_pending*NODE_ADDR_W +: NODE_ADDR_W];
                selected_slot<=event_i[first_pending*13 +: 4];
                selected_row<=leaf_n[event_map[first_pending*4 +: 4]];
                if(leaf_n[event_map[first_pending*4 +: 4]]>=ROWS_PER_MAP)
                    error<=1;
                else state<=CHECK_REQ;
            end
            CHECK_REQ: if(leaf_ready) state<=CHECK_RESP;
            CHECK_RESP: if(leaf_rd_data==0) begin
                fill_slot<=0;
                selected_leaf_idx<=selected_row;
                state<=FILL;
            end else begin
                candidate<=selected_row;
                best_row<=selected_row;
                best_distance<=9'd256;
                reuse_count<=reuse_count+32'd1;
                state<=SEARCH_REQ;
            end
            FILL: if(leaf_ready) begin
                if(fill_slot==15) begin
                    leaf_n[selected_map]<={1'b0,selected_row}+10'd1;
                    state<=WRITE_PARENT;
                end else fill_slot<=fill_slot+4'd1;
            end
            SEARCH_REQ: if(leaf_ready) state<=SEARCH_RESP;
            SEARCH_RESP: begin
                search_data<=leaf_rd_data;
                search_last<=last_candidate;
                state<=SEARCH_EVAL;
            end
            SEARCH_EVAL: begin
                search_distance<=distance;
                search_chosen_row<=chosen_row;
                search_better<=better;
                state<=SEARCH_COMMIT;
            end
            SEARCH_COMMIT: begin
                if(search_better) begin
                    best_distance<=search_distance;
                    best_row<=search_chosen_row;
                end
                if(search_last) begin
                    selected_leaf_idx<=search_chosen_row;
                    leaf_n[selected_map]<={1'b0,search_chosen_row}+10'd1;
                    state<=WRITE_PARENT;
                end else begin
                    candidate<=candidate+9'd1;
                    state<=SEARCH_REQ;
                end
            end
            WRITE_PARENT: begin
                exception_done[selected]<=1;
                leaf_count<=leaf_count+32'd1;
                state<=IDLE;
            end
            default: state<=IDLE;
            endcase
        end
    end
endmodule
