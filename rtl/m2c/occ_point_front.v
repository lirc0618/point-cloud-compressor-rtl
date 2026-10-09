// occ_point_front: 引擎32bit点口 ↔ HP0 burst用户口（O4-1，64-bit存储版）。
// 设计决定（修前版奇地址RMW与邻child别名的问题）：点缓冲区每点占1个64-bit字
//   （低32位={2'b0,x10,y10,z10}，高32位保留0），天然8字节对齐 →
//   写路径无RMW、无奇残字、无跨child别名，burst直接写。
// 读：4×16字行缓冲（16字=1个16-beat burst），key={sel,addr[15:4]}，命中1拍；
//   越界按空闲buffer角色选victim（不驱逐在飞）；chunk尾预取下一chunk。
// 写：8 child FIFO（64bit×64，2的幂掩码，免除法器），满32即burst；pwr_flush刷全部；lvlflush刷全部+等空。
// point_idle = FIFO全空 && 无在飞读 && 排空FSM空闲 && B清零 && 无RMW。
`timescale 1ns/1ps
module occ_point_front (
    input  wire        clk,
    input  wire        rst,
    input  wire        frame_start,
    input  wire [31:0] pbuf_base_a,
    input  wire [31:0] pbuf_base_b,
    // ---- 引擎prd口（字地址=点序号） ----
    input  wire [15:0] prd_addr,
    input  wire        prd_re,
    output wire        prd_ready,
    output wire [31:0] prd_data,
    input  wire        prd_sel,
    output wire        prd_wait,
    // ---- 引擎pwr口 ----
    input  wire [15:0] pwr_addr,
    input  wire [31:0] pwr_data,
    input  wire        pwr_we,
    output wire        pwr_ready,
    input  wire        pwr_sel,
    output wire        pwr_wait,
    input  wire [2:0]  pwr_child,
    input  wire        pwr_flush,
    input  wire        pwr_lvlflush,
    output wire        point_idle,
    // ---- burst读用户口（mux B：id2..5） ----
    output reg         rd_req_valid,
    input  wire        rd_req_ready,
    output reg  [31:0] rd_req_addr,
    output reg  [3:0]  rd_req_len,
    output reg  [2:0]  rd_req_id,
    input  wire        rd_data_valid,
    output wire        rd_data_ready,
    input  wire [63:0] rd_data,
    input  wire        rd_data_last,
    input  wire [2:0]  rd_data_id,
    // ---- burst写用户口（mux B：id6） ----
    output reg         wr_req_valid,
    input  wire        wr_req_ready,
    output reg  [31:0] wr_req_addr,
    output reg  [3:0]  wr_req_len,
    output reg  [2:0]  wr_req_id,
    output reg         wr_data_valid,
    input  wire        wr_data_ready,
    output reg  [63:0] wr_data,
    output reg         wr_data_last,
    input  wire        wr_resp_valid,
    output wire        wr_resp_ready,
    input  wire [2:0]  wr_resp_id,
    input  wire        wr_resp_ok
);
    assign rd_data_ready = 1'b1;
    assign wr_resp_ready = 1'b1;
    integer i, m;

    // ================= 读：4×16字行缓冲（64bit/点） =================
    reg [63:0] rdat [0:3][0:15];
    reg [12:0] rkey [0:3];      // {sel, chunk=addr[15:4]}
    reg [1:0]  rstt [0:3];      // 0 invalid, 1 filling, 2 valid
    reg [3:0]  rgot [0:3];
    reg [1:0]  rvictim;
    wire [11:0] need_chunk = prd_addr[15:4];
    wire [12:0] need_key = {prd_sel, need_chunk};
    wire [3:0]  need_off = prd_addr[3:0];
    wire h0 = (rstt[0] == 2'd2) && (rkey[0] == need_key);
    wire h1 = (rstt[1] == 2'd2) && (rkey[1] == need_key);
    wire h2 = (rstt[2] == 2'd2) && (rkey[2] == need_key);
    wire h3 = (rstt[3] == 2'd2) && (rkey[3] == need_key);
    wire hit = h0 || h1 || h2 || h3;
    assign prd_ready = hit;
    assign prd_wait = !hit;
    wire [63:0] prd_data64 = h0 ? rdat[0][need_off] : h1 ? rdat[1][need_off] :
                              h2 ? rdat[2][need_off] : rdat[3][need_off];
    assign prd_data = prd_data64[31:0];
    wire [2:0] fills = (rstt[0] == 2'd1) + (rstt[1] == 2'd1) +
                       (rstt[2] == 2'd1) + (rstt[3] == 2'd1);
    reg fr_pend;
    wire fr_fire = fr_pend && rd_req_valid && rd_req_ready;

    // ================= 写：8×64bit FIFO =================
    reg [63:0] wmem [0:7][0:63];
    reg [5:0]  whead [0:7];
    reg [5:0]  wcnt [0:7];
    reg [15:0] wbase [0:7];
    reg        wsel [0:7];
    reg        flush_pend;
    wire [15:0] exp_next = wbase[pwr_child] + wcnt[pwr_child];
    wire push_ok = (wcnt[pwr_child] < 6'd63);
    wire addr_ok = (wcnt[pwr_child] == 6'd0) || (pwr_addr == exp_next);

    // 排空FSM：burst（64位，全字，无需RMW）
    localparam D_IDLE = 0, D_REQ = 1, D_DATA = 2, D_POST = 3;
    reg [1:0]  dst;
    reg [2:0]  d_c;
    // 正在排空(dst!=IDLE)的child拒收push：避免同child同拍push+pop双NBA冲突
    wire drain_sel = (dst != D_IDLE) && (d_c == pwr_child);
    assign pwr_ready = push_ok && addr_ok && !flush_pend && !drain_sel;
    assign pwr_wait = !pwr_ready;
    reg [15:0] d_base;
    reg        d_sel;
    reg [4:0]  d_beats;   // 本burst拍数-1
    reg [5:0]  d_words;   // 本burst字数
    reg [4:0]  d_sent;
    reg [2:0]  d_rr;
    reg        wr_osd;
    wire wr_fire = wr_req_valid && wr_req_ready;
    wire wr_last_fire = wr_data_valid && wr_data_ready && wr_data_last;

    wire fifos_empty = (wcnt[0] == 0) && (wcnt[1] == 0) && (wcnt[2] == 0) && (wcnt[3] == 0) &&
                       (wcnt[4] == 0) && (wcnt[5] == 0) && (wcnt[6] == 0) && (wcnt[7] == 0);
    assign point_idle = fifos_empty && (fills == 0) && (dst == D_IDLE) &&
                        !wr_osd && !fr_pend;

    // 选择：lvlflush任意>0；flush_pend任意>0；否则≥32
    reg [2:0] pick;
    reg pick_ok;
    always @(*) begin
        pick_ok = 1'b0; pick = d_rr;
        for (i = 0; i < 8; i = i + 1)
            if (!pick_ok) begin
                if ((wcnt[(d_rr + i[2:0]) & 3'd7] >= 32) ||
                    ((pwr_lvlflush || flush_pend) && (wcnt[(d_rr + i[2:0]) & 3'd7] > 0))) begin
                    pick = (d_rr + i[2:0]) & 3'd7; pick_ok = 1'b1;
                end
            end
    end

    always @(posedge clk) begin
        if (rst || frame_start) begin
            for (m = 0; m < 4; m = m + 1) begin
                rstt[m] <= 2'd0; rkey[m] <= 13'd0; rgot[m] <= 4'd0;
            end
            rvictim <= 2'd0; fr_pend <= 1'b0;
            rd_req_valid <= 1'b0; rd_req_addr <= 32'd0; rd_req_len <= 4'd0; rd_req_id <= 3'd0;
            for (m = 0; m < 8; m = m + 1) begin
                whead[m] <= 6'd0; wcnt[m] <= 6'd0; wbase[m] <= 16'd0; wsel[m] <= 1'b0;
            end
            flush_pend <= 1'b0;
            dst <= D_IDLE; d_c <= 3'd0; d_base <= 16'd0; d_sel <= 1'b0;
            d_beats <= 5'd0; d_words <= 6'd0; d_sent <= 5'd0; d_rr <= 3'd0;
            wr_req_valid <= 1'b0; wr_req_addr <= 32'd0; wr_req_len <= 4'd0; wr_req_id <= 3'd6;
            wr_data_valid <= 1'b0; wr_data <= 64'd0; wr_data_last <= 1'b0;
            wr_osd <= 1'b0;
        end else begin
            // ---------- 读拍收集（id2..5，buf=id-2） ----------
            if (rd_data_valid && (rd_data_id >= 3'd2) && (rd_data_id <= 3'd5) &&
                (rstt[rd_data_id - 3'd2] == 2'd1)) begin
                rdat[rd_data_id - 3'd2][rgot[rd_data_id - 3'd2]] <= rd_data;
                if (rgot[rd_data_id - 3'd2] == 4'd15)
                    rstt[rd_data_id - 3'd2] <= 2'd2;
                else
                    rgot[rd_data_id - 3'd2] <= rgot[rd_data_id - 3'd2] + 4'd1;
            end
            // ---------- fill请求保持 ----------
            if (fr_pend && !rd_req_valid)
                rd_req_valid <= 1'b1;
            if (fr_fire) begin
                fr_pend <= 1'b0;
                rd_req_valid <= 1'b0;
            end
            // ---------- miss/预取（同key在飞则等；victim只用INVALID/VALID，不驱逐FILLING） --
            if (prd_re && !hit && !fr_pend &&
                !((rstt[0] == 2'd1 && rkey[0] == need_key) ||
                  (rstt[1] == 2'd1 && rkey[1] == need_key) ||
                  (rstt[2] == 2'd1 && rkey[2] == need_key) ||
                  (rstt[3] == 2'd1 && rkey[3] == need_key))) begin
                begin : issue_fill
                    reg [1:0] v; reg found;
                    v = 2'd0; found = 1'b0;
                    for (i = 0; i < 4; i = i + 1)
                        if (!found && (rstt[(rvictim + i[1:0]) & 2'd3] == 2'd0)) begin
                            v = (rvictim + i[1:0]) & 2'd3; found = 1'b1;
                        end
                    if (!found) begin
                        for (i = 0; i < 4; i = i + 1)
                            if (!found && (rstt[(rvictim + i[1:0]) & 2'd3] == 2'd2)) begin
                                v = (rvictim + i[1:0]) & 2'd3; found = 1'b1;
                            end
                        if (found) rvictim <= v + 2'd1;
                    end
                    if (found) begin
                        rkey[v] <= {prd_sel, prd_addr[15:4]};
                        rgot[v] <= 4'd0;
                        rstt[v] <= 2'd1;
                        rd_req_addr <= (prd_sel ? pbuf_base_b : pbuf_base_a) +
                                       ({prd_addr[15:4], 4'd0} << 3);
                        rd_req_len <= 4'd15;
                        rd_req_id <= 3'd2 + v;
                        fr_pend <= 1'b1;
                        rd_req_valid <= 1'b1;
                    end
                end
            end else if (prd_re && hit && (need_off == 4'd15) && !fr_pend &&
                         !(({1'b0, rkey[0]} == ({1'b0, need_key} + 13'd1)) ||
                           ({1'b0, rkey[1]} == ({1'b0, need_key} + 13'd1)) ||
                           ({1'b0, rkey[2]} == ({1'b0, need_key} + 13'd1)) ||
                           ({1'b0, rkey[3]} == ({1'b0, need_key} + 13'd1)))) begin
                begin : issue_pref
                    reg [1:0] v; reg found;
                    v = 2'd0; found = 1'b0;
                    for (i = 0; i < 4; i = i + 1)
                        if (!found && (rstt[(rvictim + i[1:0]) & 2'd3] == 2'd0)) begin
                            v = (rvictim + i[1:0]) & 2'd3; found = 1'b1;
                        end
                    if (!found) begin
                        for (i = 0; i < 4; i = i + 1)
                            if (!found && (rstt[(rvictim + i[1:0]) & 2'd3] == 2'd2)) begin
                                v = (rvictim + i[1:0]) & 2'd3; found = 1'b1;
                            end
                        if (found) rvictim <= v + 2'd1;
                    end
                    if (found) begin
                        rkey[v] <= {prd_sel, need_chunk + 12'd1};
                        rgot[v] <= 4'd0;
                        rstt[v] <= 2'd1;
                        rd_req_addr <= (prd_sel ? pbuf_base_b : pbuf_base_a) +
                                       ({need_chunk + 12'd1, 4'd0} << 3);
                        rd_req_len <= 4'd15;
                        rd_req_id <= 3'd2 + v;
                        fr_pend <= 1'b1;
                        rd_req_valid <= 1'b1;
                    end
                end
            end
            // ---------- 写push ----------
            if (pwr_flush)
                flush_pend <= 1'b1;
            if (pwr_we && pwr_ready) begin
                if (wcnt[pwr_child] == 6'd0) begin
                    wbase[pwr_child] <= pwr_addr;
                    wsel[pwr_child] <= pwr_sel;
                end
                wmem[pwr_child][((whead[pwr_child] + wcnt[pwr_child]) & 6'd63)] <= {32'd0, pwr_data};
                wcnt[pwr_child] <= wcnt[pwr_child] + 6'd1;
            end
            if (flush_pend && !pick_ok && !wr_osd && (dst == D_IDLE))
                flush_pend <= 1'b0;
            // ---------- 排空 ----------
            case (dst)
            D_IDLE: begin
                wr_data_valid <= 1'b0;
                if (pick_ok && !wr_osd && !fr_pend) begin
                    d_c <= pick;
                    d_base <= wbase[pick];
                    d_sel <= wsel[pick];
                    d_words <= (wcnt[pick] > 6'd16) ? 6'd16 : wcnt[pick];
                    d_beats <= ((wcnt[pick] > 6'd16) ? 6'd16 : wcnt[pick]) - 6'd1;
                    d_sent <= 5'd0;
                    d_rr <= pick + 3'd1;
                    dst <= D_REQ;
                end
            end
            D_REQ: begin
                wr_req_valid <= 1'b1;
                wr_req_addr <= (d_sel ? pbuf_base_b : pbuf_base_a) + (d_base << 3);
                wr_req_len <= d_beats;
                wr_req_id <= 3'd6;
                if (wr_fire) begin
                    wr_req_valid <= 1'b0;
                    dst <= D_DATA;
                end
            end
            D_DATA: begin
                if (!wr_data_valid && (d_sent <= {1'b0, d_beats})) begin
                    wr_data <= wmem[d_c][whead[d_c]];
                    wr_data_last <= (d_sent == {1'b0, d_beats});
                    wr_data_valid <= 1'b1;
                end else if (wr_data_valid && wr_data_ready) begin
                    // 每拍统一扣1（末拍同样只扣1，曾误按整段扣导致wcnt回绕）
                    wr_data_valid <= 1'b0;
                    d_sent <= d_sent + 5'd1;
                    whead[d_c] <= ((whead[d_c] + 6'd1) & 6'd63);
                    wcnt[d_c] <= wcnt[d_c] - 6'd1;
                    wbase[d_c] <= wbase[d_c] + 16'd1;
                    if (wr_data_last)
                        dst <= D_POST;
                end
            end
            D_POST: dst <= D_IDLE;
            default: dst <= D_IDLE;
            endcase
            if (wr_resp_valid && (wr_resp_id == 3'd6))
                wr_osd <= 1'b0;
            if (wr_fire)
                wr_osd <= 1'b1;
        end
    end
endmodule

