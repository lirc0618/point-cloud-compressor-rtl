// ctxbit: G-PCC Dynamic-OBUF 8上下文函数（忠实RTL，纯组合）
// 对标：tmc3/OctreeNeighMap.cpp 8x makeGeometryAdvancedNeighPattern{i}
//       （经 golden/gpcc_model.py ctx_bit 直译，并与 golden/trace.txt
//        518291行逐行比对验证：SINGLE/BYP/NODE/BIT/INFER全对）
// 输入：bitpos[i位序0..7] + occ[7:0]整字节 + npat[5:0]邻居模式
// 输出：sparse（选稀疏/稠密OBUF表）+ c1（列/S2）+ c2（行/S1）
//       + single（popcnt(occ)<=1，供npat==0单胎捷径）+ mid（OBUF表号）
// 注意：npat==0门控与INFER/maxAll计数属于节点引擎（R4），不在本模块。
module ctxbit (
    input  wire [2:0] bitpos,
    input  wire [7:0] occ,
    input  wire [5:0] npat,
    output reg        sparse,
    output reg  [6:0] c1,
    output reg [12:0] c2,
    output wire       single,
    output wire [3:0] mid
);
    // 单胎：popcnt<=1（对标 !popcntGt1）
    function [3:0] popcnt8;
        input [7:0] x;
        integer k;
        begin
            popcnt8 = 0;
            for (k = 0; k < 8; k = k + 1)
                popcnt8 = popcnt8 + x[k];
        end
    endfunction
    assign single = (popcnt8(occ) <= 1);
    assign mid = {~sparse, bitpos}; // (0 if sparse else 8)+i

    wire [2:0] N3 = {npat[5], npat[3], npat[0]};
    // LFB[1:0]=(np>>1)&3, LFB[2]=np[4]（对标((np&6)>>1)|((np&16)>>2)）
    wire [2:0] LFB = {npat[4], npat[2], npat[1]};
    wire [3:0] oL = occ[3:0];

    reg [18:0] info;
    reg [3:0] NN;
    reg [2:0] occup3;
    integer k;

    always @* begin
        info = 0; sparse = 1; c1 = 0; c2 = 0;
        case (bitpos)
        3'd0: begin
            // NN=0必sparse（occL/F/B全0）
            info = (19'(LFB) << 11);
            if (|LFB)
                info = info | 19'h20;
            else
                info = info | 19'h70;
            sparse = 1'b1;
            c1 = info >> 12; c2 = info & 19'hFFF;
        end
        3'd1: begin
            // occF==0分支
            info = (19'(occ[0]) << 18)
                 | 19'h20000
                 | (19'((N3 & 3'd4) == 0) << 16)
                 | 19'hE000
                 | (19'(N3 & 3'd1) << 12)
                 | 19'h48;
            sparse = 1'b1;
            c1 = info >> 12; c2 = info & 19'hFFF;
        end
        3'd2: begin
            // occB==0分支
            info = (19'(occ[0]) << 18)
                 | 19'h20000
                 | (19'((N3 & 3'd2) == 0) << 16)
                 | (19'((occ & 8'h02) == 0) << 15)
                 | 19'h6000
                 | 19'h1000
                 | 19'h18;
            sparse = 1'b1;
            c1 = info >> 12; c2 = info & 19'hFFF;
        end
        3'd3: begin
            NN = popcnt8({5'd0, occ[2:0]}); // occL==0计3bit（定宽防1bit截断）
            if (NN > 1) begin
                info = (19'((occ & 8'h04) == 0) << 16)
                     | (19'((occ & 8'h02) == 0) << 15)
                     | 19'h4000
                     | (19'(N3) << 11)
                     | (19'((occ & 8'h01) == 0) << 10)
                     | 19'h300;
                sparse = 1'b0;
                c1 = info >> 11; c2 = info & 19'h7FF;
            end else begin
                occup3 = occ[2:0];
                info = (19'(occup3 == 0) << 17);
                if (|occup3)
                    // 注意：此处不是popcount，而是(occup!=0)+((occup>>1)!=0)+((occup>>2)!=0)
                    //（逐字对标C++，occup=2时得2）。各项先扩到2bit再加防截断。
                    info = info | (19'({1'b0, (occup3 != 3'd0)} + {1'b0, (occup3[2:1] != 2'd0)} + {1'b0, occup3[2]}) << 15);
                info = info | (19'((N3 >> 1) & 3'd3) << 13)
                     | 19'h38;
                sparse = 1'b1;
                c1 = info >> 12; c2 = info & 19'hFFF;
            end
        end
        3'd4: begin
            NN = popcnt8({4'd0, oL});
            if (NN > 1) begin
                // NLFB==1走occupancyLeft分支
                info = (19'(oL & 4'h1) << 14)
                     | (19'((N3 & 3'd1) == 0) << 13)
                     | (19'(oL & 4'h6) << 10)
                     | (19'((oL & 4'h8) == 0) << 10)
                     | (19'((N3 >> 1) & 3'd3) << 6);
                sparse = 1'b0;
                c1 = info >> 13; c2 = info & 19'h1FFF;
            end else if (|oL) begin
                info = 19'h4000
                     | (19'((oL & 4'h1) == 0) << 13)
                     | (19'((LFB & 3'd4) == 0) << 12)
                     | (19'((LFB & 3'd2) == 0) << 11);
                if (|LFB)
                    info = info | 19'h20;
                else
                    info = info | 19'h70;
                sparse = 1'b1;
                c1 = info >> 12; c2 = info & 19'hFFF;
            end else begin
                info = (19'(LFB) << 11);
                if (|LFB)
                    info = info | 19'h20;
                else
                    info = info | 19'h70;
                sparse = 1'b1;
                c1 = info >> 12; c2 = info & 19'hFFF;
            end
        end
        3'd5: begin
            // occF==0分支
            info = (19'(((occ >> 4) & 8'h01) == 0) << 18)
                 | (19'((oL & 4'h2) == 0) << 17)
                 | (19'((N3 & 3'd4) == 0) << 16)
                 | (19'((N3 & 3'd1) == 0) << 15)
                 | (19'((oL & 4'h1) == 0) << 14)
                 | (19'((oL & 4'h8) == 0) << 13)
                 | 19'h1000
                 | 19'h48;
            sparse = 1'b1;
            c1 = info >> 12; c2 = info & 19'hFFF;
        end
        3'd6: begin
            // occB==0分支
            info = (19'(((occ >> 4) & 8'h01) == 0) << 18)
                 | (19'((oL & 4'h4) == 0) << 17)
                 | (19'((N3 & 3'd1) == 0) << 16)
                 | (19'(((occ >> 4) & 8'h02) == 0) << 15)
                 | (19'((oL & 4'h8) == 0) << 14)
                 | (19'((oL & 4'h1) == 0) << 13)
                 | (19'((oL & 4'h2) == 0) << 12)
                 | 19'h18;
            sparse = 1'b1;
            c1 = info >> 12; c2 = info & 19'hFFF;
        end
        default: begin // 3'd7
            NN = popcnt8({1'b0, occ[6:4], oL});
            if (NN > 1) begin
                info = (19'(((occ >> 4) & 8'h04) == 0) << 16)
                     | (19'(((occ >> 4) & 8'h02) == 0) << 15)
                     | (19'((oL & 4'h8) == 0) << 14)
                     | (19'(N3) << 11)
                     | (19'(((occ >> 4) & 8'h01) == 0) << 10)
                     | (19'((oL & 4'h4) == 0) << 8)
                     | (19'((oL & 4'h2) == 0) << 6)
                     | (19'(oL & 4'h1) << 4);
                sparse = 1'b0;
                c1 = info >> 11; c2 = info & 19'h7FF;
            end else begin
                occup3 = (occ >> 4) & 8'h07;
                info = (19'(occup3 == 0) << 17);
                if (|occup3)
                    // 同i=3：怪异计数(occup!=0)+((occup>>1)!=0)+((occup>>2)!=0)
                    info = info
                         | (19'({1'b0, (occup3 != 3'd0)} + {1'b0, (occup3[2:1] != 2'd0)} + {1'b0, occup3[2]}) << 15)
                         | (19'((N3 & 3'd2) == 0) << 14);
                else
                    // (oL>>1/oL>>2/oL>>3非零计数)，oL=1时得0（非popcount）
                    info = info
                         | (19'({1'b0, (oL[3:1] != 3'd0)} + {1'b0, (oL[3:2] != 2'd0)} + {1'b0, oL[3]}) << 15)
                         | (19'((N3 & 3'd1) == 0) << 14);
                info = info | (19'((N3 & 3'd4) == 0) << 13)
                     | 19'h18;
                sparse = 1'b1;
                c1 = info >> 12; c2 = info & 19'hFFF;
            end
        end
        endcase
    end
endmodule
