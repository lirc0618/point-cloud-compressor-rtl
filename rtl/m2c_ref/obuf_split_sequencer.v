// Services exceptional OBUF node splits while the traversal pipeline holds.
// Two children are allocated in the next depth bank before the parent points
// to them. Several simultaneous split requests are serviced in stage order.
`timescale 1ns/1ps
module obuf_split_sequencer #(
    parameter STAGES=10,
    parameter ADDR_W=11
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    frame_start,
    input  wire                    pipeline_advance,
    input  wire [STAGES-1:0]       split_req,
    input  wire [STAGES*8-1:0]     event_ctxnew,
    input  wire [STAGES*ADDR_W-1:0] event_addr,
    input  wire [STAGES-1:0]       alloc_ready,
    input  wire [STAGES-1:0]       alloc_done,
    input  wire [STAGES*ADDR_W-1:0] alloc_base,
    input  wire [STAGES-1:0]       bank_overflow,
    output wire                    busy,
    output wire                    active,
    output reg                     error,
    output reg  [STAGES-1:0]       exception_done,
    output reg  [STAGES-1:0]       ext_alloc_valid,
    output reg  [STAGES*48-1:0]    ext_alloc_left,
    output reg  [STAGES*48-1:0]    ext_alloc_right,
    output reg  [STAGES-1:0]       ext_wr_en,
    output reg  [STAGES*ADDR_W-1:0] ext_wr_addr,
    output reg  [STAGES*48-1:0]    ext_wr_data,
    output reg  [31:0]             split_count
);
    localparam IDLE=0, ALLOC=1, WAIT_CHILD=2, WRITE_PARENT=3;
    reg [1:0] state;
    reg [3:0] selected;
    reg [7:0] selected_ctx;
    reg [ADDR_W-1:0] selected_addr;
    // Each stage already suppresses its request when exception_done is set.
    wire [STAGES-1:0] pending=split_req;
    assign active=(state!=IDLE);
    assign busy=active || (|split_req);
    integer pick;
    reg [3:0] first_pending;
    always @* begin
        first_pending=0;
        for(pick=STAGES-1;pick>=0;pick=pick-1)
            if(pending[pick]) first_pending=pick[3:0];
    end
    wire [47:0] child_word={4'd0,8'd0,selected_ctx,15'd0,11'd0,1'b0,1'b0};
    wire [ADDR_W-1:0] child_base=
        alloc_base[(selected+1)*ADDR_W +: ADDR_W];
    wire [47:0] parent_word={4'd0,8'd0,selected_ctx,15'd0,
                            child_base,1'b0,1'b1};
    always @* begin
        ext_alloc_valid=0;
        ext_alloc_left=0;
        ext_alloc_right=0;
        ext_wr_en=0;
        ext_wr_addr=0;
        ext_wr_data=0;
        if(state==ALLOC && selected<STAGES-1) begin
            ext_alloc_valid[selected+1]=1;
            ext_alloc_left[(selected+1)*48 +: 48]=child_word;
            ext_alloc_right[(selected+1)*48 +: 48]=child_word;
        end
        if(state==WRITE_PARENT) begin
            ext_wr_en[selected]=1;
            ext_wr_addr[selected*ADDR_W +: ADDR_W]=selected_addr;
            ext_wr_data[selected*48 +: 48]=parent_word;
        end
    end
    always @(posedge clk) begin
        if(rst || frame_start) begin
            state<=IDLE;
            selected<=0;
            selected_ctx<=0;
            selected_addr<=0;
            exception_done<=0;
            error<=0;
            split_count<=0;
        end else begin
            if(|bank_overflow) error<=1;
            if(pipeline_advance) exception_done<=0;
            case(state)
            IDLE: if(|pending && !error) begin
                if(first_pending==STAGES-1) error<=1;
                else begin
                    selected<=first_pending;
                    selected_ctx<=event_ctxnew[first_pending*8 +: 8];
                    selected_addr<=event_addr[first_pending*ADDR_W +: ADDR_W];
                    state<=ALLOC;
                end
            end
            ALLOC: if(alloc_ready[selected+1]) state<=WAIT_CHILD;
            WAIT_CHILD: if(alloc_done[selected+1]) state<=WRITE_PARENT;
            WRITE_PARENT: begin
                exception_done[selected]<=1;
                split_count<=split_count+32'd1;
                state<=IDLE;
            end
            default: state<=IDLE;
            endcase
        end
    end
endmodule
