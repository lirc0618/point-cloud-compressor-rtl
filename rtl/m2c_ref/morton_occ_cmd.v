// Convert BFS occupancy records to the exact ordered Schro command kinds.
// Adaptive OBUF probabilities and arithmetic coding are downstream; this
// module only resolves the wrapper, bypass order and inferred-bit mask.
`timescale 1ns/1ps
module morton_occ_cmd (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,
    input  wire        finish,
    input  wire        node_valid,
    output wire        node_ready,
    input  wire [7:0]  node_occ,
    input  wire [5:0]  node_npat,
    output wire        cmd_valid,
    input  wire        cmd_ready,
    output wire [1:0]  cmd_kind, // 0=single, 1=bypass, 2=OBUF context
    output wire        cmd_bit,
    output wire [3:0]  cmd_map,
    output wire [12:0] cmd_ctx_i,
    output wire [12:0] cmd_ctx_j,
    output wire [2:0]  cmd_bitpos,
    output reg         busy,
    output reg         done,
    output reg  [2:0]  err_flags
);
    localparam IDLE=0, PREP=1, SINGLE=2, BYPASS=3, BIT=4;
    reg [2:0] state;
    reg [7:0] occ_q;
    reg [5:0] npat_q;
    reg single_q;
    reg [7:0] mask_q;
    reg [1:0] bypass_q;
    reg finish_pending;
    reg [7:0] mask_calc;
    reg [3:0] zero_count [0:5];
    reg inferred;
    reg [3:0] max_all;
    reg [2:0] selected_bit;
    reg selected_valid;
    integer j;
    always @* begin
        for (integer z=0;z<6;z=z+1) zero_count[z]=0;
        mask_calc=0;
        max_all=npat_q==0 ? 4'd6 : 4'd7;
        inferred=0;
        for (integer k=0;k<8;k=k+1) begin
            inferred=(zero_count[0]+zero_count[1]>=max_all) ||
                     (zero_count[2]+zero_count[3]>=max_all) ||
                     (zero_count[4]+zero_count[5]>=max_all);
            if (!inferred) begin
                mask_calc[k]=1;
                if (!occ_q[k]) begin
                    zero_count[(8'hF0>>k)&1]=zero_count[(8'hF0>>k)&1]+4'd1;
                    zero_count[2+((8'hCC>>k)&1)]=
                        zero_count[2+((8'hCC>>k)&1)]+4'd1;
                    zero_count[4+((8'hAA>>k)&1)]=
                        zero_count[4+((8'hAA>>k)&1)]+4'd1;
                end
            end
        end
        selected_bit=0;
        selected_valid=0;
        for (integer k=7;k>=0;k=k-1)
            if (mask_q[k]) begin
                selected_bit=k[2:0];
                selected_valid=1;
            end
    end
    wire sparse, single_ctx;
    wire [6:0] c1;
    wire [12:0] c2;
    wire [3:0] mid;
    ctxbit u_ctxbit (
        .bitpos(selected_bit), .occ(occ_q), .npat(npat_q),
        .sparse(sparse), .c1(c1), .c2(c2), .single(single_ctx),
        .mid(mid)
    );
    wire terminal = (state==SINGLE && !single_q && mask_q==0) ||
                    (state==BYPASS && bypass_q==0) ||
                    (state==BIT && mask_q==(8'b1<<selected_bit));
    assign cmd_valid = busy && (state==SINGLE || state==BYPASS ||
                               (state==BIT && selected_valid)) && err_flags==0;
    assign node_ready = busy && !finish && !finish_pending && err_flags==0 &&
        (state==IDLE || (cmd_valid && cmd_ready && terminal));
    assign cmd_kind = state==SINGLE ? 2'd0 : state==BYPASS ? 2'd1 : 2'd2;
    assign cmd_bit = state==SINGLE ? single_q :
        state==BYPASS ? (bypass_q==2 ? (|(occ_q&8'hAA)) :
                         bypass_q==1 ? (|(occ_q&8'hCC)) :
                                       (|(occ_q&8'hF0))) : occ_q[selected_bit];
    assign cmd_map = state==BIT ? mid : 4'd0;
    assign cmd_ctx_i = state==BIT ? c2 : 13'd0;
    assign cmd_ctx_j = state==BIT ? {6'd0,c1} : 13'd0;
    assign cmd_bitpos = state==BIT ? selected_bit : 3'd0;

    wire cmd_fire=cmd_valid && cmd_ready;
    wire node_fire=node_valid && node_ready;
    function popcnt_one;
        input [7:0] value;
        begin
            popcnt_one=(value & (value-8'd1))==0;
        end
    endfunction
    always @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            occ_q <= 0;
            npat_q <= 0;
            single_q <= 0;
            mask_q <= 0;
            bypass_q <= 0;
            finish_pending <= 0;
            busy <= 0;
            done <= 0;
            err_flags <= 0;
        end else if (start) begin
            done <= 0;
            if (busy) begin
                err_flags[2] <= 1;
                busy <= 0;
                state <= IDLE;
            end else if (err_flags==0) begin
                state <= IDLE;
                occ_q <= 0;
                npat_q <= 0;
                single_q <= 0;
                mask_q <= 0;
                bypass_q <= 0;
                finish_pending <= 0;
                busy <= 1;
            end
        end else begin
            done <= 0;
            if ((finish && (node_valid || finish_pending)) ||
                (finish_pending && node_valid)) begin
                err_flags[2] <= 1;
                busy <= 0;
                state <= IDLE;
            end else if (busy && err_flags==0) begin
                if (finish) finish_pending <= 1;
                if ((finish || finish_pending) && state==IDLE) begin
                    busy <= 0;
                    done <= 1;
                    finish_pending <= 0;
                end else if (node_fire) begin
                    if (node_occ==0) begin
                        err_flags[0] <= 1;
                        busy <= 0;
                        state <= IDLE;
                    end else begin
                        occ_q <= node_occ;
                        npat_q <= node_npat;
                        single_q <= popcnt_one(node_occ);
                        state <= PREP;
                    end
                end else if (state==PREP) begin
                    mask_q <= mask_calc;
                    if (npat_q==0) state <= SINGLE;
                    else if (mask_calc!=0) state <= BIT;
                    else begin
                        err_flags[1] <= 1;
                        busy <= 0;
                        state <= IDLE;
                    end
                end else if (cmd_fire) begin
                    case (state)
                        SINGLE: begin
                            if (single_q) begin
                                bypass_q <= 2;
                                state <= BYPASS;
                            end else if (mask_q!=0) state <= BIT;
                            else state <= IDLE;
                        end
                        BYPASS: begin
                            if (bypass_q==0) state <= IDLE;
                            else bypass_q <= bypass_q-2'd1;
                        end
                        BIT: begin
                            mask_q[selected_bit] <= 0;
                            if (terminal) state <= IDLE;
                        end
                        default: err_flags[1] <= 1;
                    endcase
                end
            end
        end
    end
endmodule
