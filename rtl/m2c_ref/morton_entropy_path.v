// Ordered occupancy commands -> dynamic OBUF -> bounded probabilities ->
// fast Schro bytes. The command FIFO preserves bypass/single/context order
// while context lookups run ahead through the pipelined OBUF.
`timescale 1ns/1ps
module morton_entropy_path (
    input  wire        clk,
    input  wire        rst,
    input  wire        frame_start,
    output wire        frame_ready,
    input  wire        cmd_valid,
    output wire        cmd_ready,
    input  wire [1:0]  cmd_kind, // 0 single, 1 bypass, 2 context, 3 flush
    input  wire        cmd_bit,
    input  wire [3:0]  cmd_map,
    input  wire [12:0] cmd_ctx_i,
    input  wire [12:0] cmd_ctx_j,
    output wire        byte_valid,
    input  wire        byte_ready,
    output wire [7:0]  byte_data,
    output wire        flush_done,
    output wire        error,
    output reg  [31:0] input_count,
    output reg  [31:0] coded_count,
    output reg  [31:0] context_count
);
    reg local_error;
    wire obuf_error,obuf_frame_ready,obuf_cmd_ready;
    wire obuf_out_valid,obuf_out_bit;
    wire [3:0] obuf_out_map;
    wire [7:0] obuf_out_byte;
    wire [31:0] obuf_splits,obuf_leaves,obuf_reuses;
    reg [6:0] command_fifo [0:255];
    reg [7:0] command_wr,command_rd;
    reg [8:0] command_used;
    reg [6:0] command_head;
    reg command_head_valid;
    reg [12:0] result_fifo [0:31];
    reg [4:0] result_wr,result_rd;
    reg [5:0] result_used;
    wire valid_context_j=cmd_ctx_j[12:7]==0;
    wire input_space=command_used<9'd256;
    wire context_input=cmd_kind==2'd2;
    assign frame_ready=obuf_frame_ready && !error;
    assign cmd_ready=frame_ready && input_space &&
                     (!context_input || (valid_context_j && obuf_cmd_ready));
    wire input_fire=cmd_valid && cmd_ready;
    wire obuf_cmd_valid=cmd_valid && context_input && input_space &&
                        obuf_frame_ready && !error && valid_context_j;
    wire obuf_out_ready=result_used<6'd32;
    wire result_push=obuf_out_valid && obuf_out_ready;
    assign error=local_error || obuf_error;
    obuf_evolve_sparse obuf (
        .clk(clk),.rst(rst),.frame_start(frame_start),
        .frame_ready(obuf_frame_ready),
        .cmd_valid(obuf_cmd_valid),.cmd_ready(obuf_cmd_ready),
        .cmd_map(cmd_map),.cmd_bit(cmd_bit),.cmd_i(cmd_ctx_i),
        .cmd_j(cmd_ctx_j[6:0]),.out_valid(obuf_out_valid),
        .out_ready(obuf_out_ready),.out_obuf(obuf_out_byte),
        .out_map(obuf_out_map),.out_bit(obuf_out_bit),
        .error(obuf_error),.split_count(obuf_splits),
        .leaf_count(obuf_leaves),.reuse_count(obuf_reuses)
    );

    wire [1:0] head_kind=command_head[6:5];
    wire head_bit=command_head[4];
    wire [3:0] head_map=command_head[3:0];
    wire [12:0] result_head=result_fifo[result_rd];
    wire [7:0] obuf_value=result_head[12:5];
    wire [3:0] result_map=result_head[4:1];
    wire result_bit=result_head[0];
    wire [4:0] offset=obuf_value[7:3];
    reg [15:0] probs [0:31];
    reg [15:0] bound [0:32];
    reg [15:0] single_prob;
    reg [11:0] lut [0:255];
    initial begin
`include "schro_lut.vh"
    end
    wire [15:0] p_old=probs[offset];
    wire [15:0] p_hi=bound[offset];
    wire [15:0] p_lo=bound[{1'b0,offset}+6'd1];
    wire p_over=p_old>p_hi;
    wire p_under=!p_over && p_old<p_lo;
    wire [15:0] p_clamped=p_over ? p_hi : p_under ? p_lo : p_old;
    wire [15:0] single_updated=head_bit ?
        single_prob-lut[single_prob[15:8]] :
        single_prob+lut[8'hFF-single_prob[15:8]];
    reg prepared_valid;
    reg [4:0] prepared_offset;
    reg [15:0] prepared_prob;
    reg [15:0] prepared_hi,prepared_lo,prepared_prev,prepared_next;
    reg prepared_over,prepared_under;
    wire [15:0] hi_step=prepared_hi+
        (lut[8'hFF-prepared_hi[15:8]]>>2);
    wire [15:0] lo_step=prepared_lo-
        (lut[prepared_lo[15:8]]>>2);
    wire [15:0] hi_next=(prepared_offset>0 && hi_step>prepared_prev) ?
                         prepared_prev : hi_step;
    wire [15:0] lo_next=(prepared_offset<31 && lo_step<prepared_next) ?
                         prepared_next : lo_step;
    wire [15:0] prepared_updated=head_bit ?
        prepared_prob-lut[prepared_prob[15:8]] :
        prepared_prob+lut[8'hFF-prepared_prob[15:8]];
    wire prepare_context=command_head_valid && head_kind==2'd2 &&
                         result_used!=0 && !prepared_valid && !error;
    wire context_available=head_kind!=2'd2 || prepared_valid;
    wire sch_valid=command_head_valid && context_available && !error;
    wire sch_ready,sch_rsp_valid;
    wire [15:0] sch_rsp_prob;
    wire [3:0] sch_state;
    wire [1:0] sch_cmd=head_kind==2'd1 ? 2'd1 :
                       head_kind==2'd3 ? 2'd2 : 2'd0;
    wire [15:0] sch_prob=head_kind==2'd0 ? single_prob :
                          head_kind==2'd2 ? prepared_prob : 16'd0;
    wire command_pop=sch_valid && sch_ready;
    wire result_pop=command_pop && head_kind==2'd2;
    schro_enc_fast schro (
        .clk(clk),.rst(rst),.frame_start(frame_start),
        .cmd_valid(sch_valid),.cmd_ready(sch_ready),
        .cmd(sch_cmd),.cmd_bit(head_bit),.cmd_prob(sch_prob),
        .rsp_prob(sch_rsp_prob),.rsp_valid(sch_rsp_valid),
        .flush_done(flush_done),.byte_valid(byte_valid),
        .byte_ready(byte_ready),.byte_data(byte_data),
        .debug_state(sch_state)
    );
    reg expected_rsp_valid;
    reg [15:0] expected_rsp;
    always @(posedge clk) begin
        if(rst || frame_start) begin
            command_wr<=0;command_rd<=0;command_used<=0;
            command_head<=0;command_head_valid<=0;
            result_wr<=0;result_rd<=0;result_used<=0;
            single_prob<=16'h8000;
`include "obuf_init.vh"
            local_error<=0;
            prepared_valid<=0;prepared_offset<=0;
            prepared_prob<=0;
            prepared_hi<=0;prepared_lo<=0;
            prepared_prev<=0;prepared_next<=0;
            prepared_over<=0;prepared_under<=0;
            expected_rsp_valid<=0;expected_rsp<=0;
            input_count<=0;coded_count<=0;context_count<=0;
        end else begin
            if(cmd_valid && context_input && !valid_context_j)
                local_error<=1;
            if(expected_rsp_valid &&
               (!sch_rsp_valid || sch_rsp_prob!==expected_rsp))
                local_error<=1;
            if(!expected_rsp_valid && sch_rsp_valid)
                local_error<=1;
            expected_rsp_valid<=0;
            if(prepare_context) begin
                prepared_valid<=1;
                prepared_offset<=offset;
                prepared_prob<=p_clamped;
                prepared_hi<=p_hi;
                prepared_lo<=p_lo;
                prepared_prev<=bound[offset-5'd1];
                prepared_next<=bound[{1'b0,offset}+6'd2];
                prepared_over<=p_over;
                prepared_under<=p_under;
            end
            if(input_fire) begin
                command_fifo[command_wr]<={cmd_kind,cmd_bit,cmd_map};
                command_wr<=command_wr+8'd1;
                input_count<=input_count+32'd1;
            end
            if(command_pop) begin
                if(command_used>1) begin
                    command_head<=command_fifo[command_rd+8'd1];
                    command_head_valid<=1;
                end else if(input_fire) begin
                    command_head<={cmd_kind,cmd_bit,cmd_map};
                    command_head_valid<=1;
                end else command_head_valid<=0;
            end else if(input_fire && command_used==0) begin
                command_head<={cmd_kind,cmd_bit,cmd_map};
                command_head_valid<=1;
            end
            if(command_pop) begin
                command_rd<=command_rd+8'd1;
                coded_count<=coded_count+32'd1;
                case(head_kind)
                2'd0: begin
                    single_prob<=single_updated;
                    expected_rsp<=single_updated;
                    expected_rsp_valid<=1;
                end
                2'd2: begin
                    prepared_valid<=0;
                    if(result_map!=head_map || result_bit!=head_bit)
                        local_error<=1;
                    if(prepared_over) bound[prepared_offset]<=hi_next;
                    else if(prepared_under)
                        bound[{1'b0,prepared_offset}+6'd1]<=lo_next;
                    probs[prepared_offset]<=prepared_updated;
                    expected_rsp<=prepared_updated;
                    expected_rsp_valid<=1;
                    context_count<=context_count+32'd1;
                end
                default: begin end
                endcase
            end
            case({input_fire,command_pop})
            2'b10:command_used<=command_used+9'd1;
            2'b01:command_used<=command_used-9'd1;
            default:begin end
            endcase
            if(result_push) begin
                result_fifo[result_wr]<={obuf_out_byte,obuf_out_map,obuf_out_bit};
                result_wr<=result_wr+5'd1;
            end
            if(result_pop) result_rd<=result_rd+5'd1;
            case({result_push,result_pop})
            2'b10:result_used<=result_used+6'd1;
            2'b01:result_used<=result_used-6'd1;
            default:begin end
            endcase
        end
    end
endmodule
