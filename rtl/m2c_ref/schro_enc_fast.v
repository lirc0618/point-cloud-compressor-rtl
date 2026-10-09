// Schro arithmetic coder with standard valid/ready command acceptance.
// The range split/probability update happens on acceptance; normalization
// and byte/carry emission block only when required by arithmetic state.
`timescale 1ns/1ps
module schro_enc_fast (
    input  wire        clk,
    input  wire        rst,
    input  wire        frame_start,
    input  wire        cmd_valid,
    output wire        cmd_ready,
    input  wire [1:0]  cmd,
    input  wire        cmd_bit,
    input  wire [15:0] cmd_prob,
    output reg  [15:0] rsp_prob,
    output reg         rsp_valid,
    output reg         flush_done,
    output reg         byte_valid,
    input  wire        byte_ready,
    output reg  [7:0]  byte_data,
    output wire [3:0]  debug_state
);
    localparam [3:0] RUN=0, BYTE_EVENT=1, EMIT_CARRY=2,
        EMIT_FINAL=3, END_EVENT=4, FLUSH_FIND=5, FLUSH_FILL=6,
        FLUSH_TAIL=7, FLUSH_DONE=8;
    reg [3:0] state;
    assign debug_state=state;
    reg [31:0] low;
    // Normalization keeps the arithmetic range in [0x4001, 0x8000].
    // Keeping it at 16 bits lets one DSP implement the 16x16 split.
    reg [15:0] rng;
    reg [3:0] cntr;
    reg [15:0] carry;
    reg [7:0] outb;
    reg first,flushing;
    reg [7:0] firstval,fill;
    reg [15:0] nleft;
    reg first_emit;
    reg [1:0] tail_step;
    reg tail_extra;
    reg [11:0] lut [0:255];
    initial begin
`include "schro_lut.vh"
    end
    wire [31:0] product=rng*cmd_prob;
    wire [15:0] rxp=product[31:16];
    assign cmd_ready=state==RUN && rng>32'h4000 &&
                     (!byte_valid || byte_ready);
    reg [4:0] find_i;
    integer i;
    always @* begin
        find_i=16;
        for(i=0;i<16;i=i+1)
            if(find_i==16 &&
               ((low | ((32'd1<<(i+1))-1)) > (rng-1)))
                find_i=i[4:0];
    end
    always @(posedge clk) begin
        if(rst || frame_start) begin
            state<=RUN;
            low<=0;
            rng<=32'hFFFF;
            cntr<=0;
            carry<=0;
            outb<=0;
            first<=1;
            flushing<=0;
            rsp_prob<=0;
            rsp_valid<=0;
            flush_done<=0;
            byte_valid<=0;
            byte_data<=0;
            firstval<=0;
            fill<=0;
            nleft<=0;
            first_emit<=0;
            tail_step<=0;
            tail_extra<=0;
        end else begin
            rsp_valid<=0;
            flush_done<=0;
            if(byte_valid && byte_ready) byte_valid<=0;
            case(state)
                RUN: begin
                    if(rng<=32'h4000) begin
                        low<=low<<1;
                        rng<=rng<<1;
                        if(cntr==7) begin
                            cntr<=8;
                            state<=BYTE_EVENT;
                        end else cntr<=cntr+4'd1;
                    end else if(cmd_valid && cmd_ready) begin
                        flushing<=0;
                        case(cmd)
                            2'd0: begin
                                if(cmd_bit) begin
                                    low<=low+rxp;
                                    rng<=rng-rxp;
                                    rsp_prob<=cmd_prob-lut[cmd_prob[15:8]];
                                end else begin
                                    rng<=rxp;
                                    rsp_prob<=cmd_prob+lut[8'hFF-cmd_prob[15:8]];
                                end
                                rsp_valid<=1;
                            end
                            2'd1: begin
                                low<=(low<<1)+(cmd_bit ? rng : 32'd0);
                                if(cntr==7) begin
                                    cntr<=8;
                                    state<=BYTE_EVENT;
                                end else cntr<=cntr+4'd1;
                            end
                            2'd2: begin
                                flushing<=1;
                                state<=FLUSH_FIND;
                            end
                            default: begin
                                flushing<=1;
                                state<=FLUSH_FIND;
                            end
                        endcase
                    end
                end
                BYTE_EVENT: begin
                    if(low<32'h1000000 && low+rng>=32'h1000000) begin
                        carry<=carry+16'd1;
                        low<=low&32'hFFFF;
                        cntr<=0;
                        state<=RUN;
                    end else begin
                        if(low>=32'h1000000) begin
                            firstval<=outb+8'd1;
                            fill<=8'h00;
                        end else begin
                            firstval<=outb;
                            fill<=8'hFF;
                        end
                        nleft<=carry;
                        carry<=0;
                        first_emit<=1;
                        state<=carry==0 ? EMIT_FINAL : EMIT_CARRY;
                    end
                end
                EMIT_CARRY: begin
                    if(!byte_valid || byte_ready) begin
                        byte_data<=first_emit ? firstval : fill;
                        byte_valid<=1;
                        first_emit<=0;
                        if(nleft==1) begin
                            nleft<=0;
                            state<=EMIT_FINAL;
                        end else nleft<=nleft-16'd1;
                    end
                end
                EMIT_FINAL: begin
                    if(first) begin
                        if(!flushing) first<=0;
                        state<=flushing ? FLUSH_TAIL : END_EVENT;
                        tail_step<=0;
                    end else if(!byte_valid || byte_ready) begin
                        byte_data<=first_emit ? firstval : fill;
                        byte_valid<=1;
                        state<=flushing ? FLUSH_TAIL : END_EVENT;
                        tail_step<=0;
                    end
                end
                END_EVENT: begin
                    outb<=low[23:16];
                    low<=low&32'hFFFF;
                    cntr<=0;
                    state<=RUN;
                end
                FLUSH_FIND: begin
                    tail_extra<=cntr!=0;
                    low<=low|((32'd1<<find_i)-1);
                    state<=FLUSH_FILL;
                end
                FLUSH_FILL: begin
                    if(cntr<8) begin
                        low<=(low<<1)|1;
                        cntr<=cntr+4'd1;
                    end else begin
                        if(low>=32'h1000000) begin
                            firstval<=outb+8'd1;
                            fill<=8'h00;
                        end else begin
                            firstval<=outb;
                            fill<=8'hFF;
                        end
                        nleft<=carry;
                        carry<=0;
                        first_emit<=1;
                        state<=carry==0 ? EMIT_FINAL : EMIT_CARRY;
                    end
                end
                FLUSH_TAIL: begin
                    if(!byte_valid || byte_ready) begin
                        case(tail_step)
                            2'd0: begin
                                byte_data<=low[23:16];
                                byte_valid<=1;
                                tail_step<=1;
                            end
                            2'd1: begin
                                byte_data<=low[15:8];
                                byte_valid<=1;
                                tail_step<=2;
                            end
                            2'd2: begin
                                if(tail_extra) begin
                                    byte_data<=low[7:0];
                                    byte_valid<=1;
                                    state<=FLUSH_DONE;
                                end else begin
                                    flush_done<=1;
                                    state<=RUN;
                                end
                            end
                        endcase
                    end
                end
                FLUSH_DONE: if(byte_valid && byte_ready) begin
                    flush_done<=1;
                    state<=RUN;
                end
                default: state<=RUN;
            endcase
        end
    end
endmodule
