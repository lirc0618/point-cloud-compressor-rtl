// occ_node_queue.v — O4-1 fork自基线node_queue.v（该文件不动）。
// 三处系统集成修正（基线P04只过单元门，下列在系统级必死锁/错数）：
// 1. 读refill去frame_flush门控：unread>0且pref有room即刷（含<8小burst；
//    基线要求unread≥8，根节点单描述符时pop永不到→引擎卡死S_POP_ISS）。
// 2. 写drain去frame_flush门控：wr_cnt>0即刷（基线要求≥8，根push发不出→同上死锁）。
//    小流量下burst效率损失可忽略（101k desc vs OBUF量级）。
// 3. ring末端burst拆分：req跨cap末端时截断（基线单burst可越界读到OUT区）。
// frame_flush语义保留（帧尾加速+flush_done门），仅不再是小块进度的必要条件。
`timescale 1ns/1ps
module occ_node_queue #(
    parameter PREF_DEPTH = 64,   // BRAM FIFO深（须≥8且为8的倍数）
    parameter WR_DEPTH = 64,
    parameter NODEQ_CAP = 65536 // DDR ring容量（descriptor数，须为2的幂；
                                // 相对基线把NODEQ_CAP输入改为参数，消32-bit除法器
                                // （prod%cap综合成279级CARRY链，WNS-82ns主因））
) (
    input  wire         clk,
    input  wire         rst,
    input  wire         frame_start,   // 新帧：计数/错误清零（1拍脉冲）
    // ---- 配置 ----
    input  wire [31:0]  nodeq_base,    // DDR ring基址（16B对齐）
    // ---- 遍历侧 ----
    input  wire         push_valid,
    output wire         push_ready,
    input  wire [127:0] push_data,
    output wire         pop_valid,
    input  wire         pop_ready,
    output wire [127:0] pop_data,
    input  wire         frame_flush,   // 帧尾：把写FIFO残余刷到DDR（电平保持到flush_done）
    output wire         flush_done,    // 写排空且DDR未读清零（即可全部pop）
    // ---- 状态 ----
    output reg          err_overflow,  // sticky
    output reg          err_underflow, // sticky
    output wire [31:0]  dbg_ddr_unread,// DDR中未预取数
    output wire [6:0]   dbg_pref_lvl,  // 读FIFO占用
    output wire [6:0]   dbg_wr_lvl,    // 写FIFO占用
    output wire [31:0]  dbg_prod,      // O4-debug：已写入DDR总数
    output wire [31:0]  dbg_cons,      // O4-debug：已从DDR预取总数
    output wire         dbg_wd_act,    // O4-debug：写drain进行中
    // ---- HP读通道（接burst engine用户侧读口） ----
    output reg          rd_req_valid,
    input  wire         rd_req_ready,
    output reg  [31:0]  rd_req_addr,
    output reg  [3:0]   rd_req_len,    // beats-1
    output reg  [2:0]   rd_req_id,
    input  wire         rd_data_valid,
    output wire         rd_data_ready,
    input  wire [63:0]  rd_data,
    input  wire         rd_data_last,
    input  wire [2:0]   rd_data_id,
    // ---- HP写通道 ----
    output reg          wr_req_valid,
    input  wire         wr_req_ready,
    output reg  [31:0]  wr_req_addr,
    output reg  [3:0]   wr_req_len,
    output reg  [2:0]   wr_req_id,
    output reg          wr_data_valid,
    input  wire         wr_data_ready,
    output reg  [63:0]  wr_data,
    output reg          wr_data_last,
    input  wire         wr_resp_valid,
    output wire         wr_resp_ready,
    input  wire [2:0]   wr_resp_id,
    input  wire         wr_resp_ok
);
    // ---------- BRAM FIFO（读预取 / 写缓冲） ----------
    reg [127:0] pref_mem [0:PREF_DEPTH-1];
    reg [127:0] wr_mem [0:WR_DEPTH-1];
    reg [5:0] pref_head, pref_tail; reg [6:0] pref_cnt;
    reg [5:0] wr_head, wr_tail; reg [6:0] wr_cnt;
    reg f_wr_pu, f_wr_po, f_pref_pu, f_pref_po;
    assign pop_valid = (pref_cnt > 0);
    assign pop_data = pref_mem[pref_head];
    assign push_ready = (wr_cnt < WR_DEPTH) && !err_overflow;
    assign dbg_pref_lvl = {1'b0, pref_cnt};
    assign dbg_wr_lvl = {1'b0, wr_cnt};
    assign wr_resp_ready = 1'b1; // 写完成只计B到达，不阻塞
    // flush_done=写排空且DDR未读清零（partial refill把尾巴搬进prefetch后才算完；
    // frame_flush必须保持到flush_done，否则尾巴永不到prefetch）

    // ---------- DDR ring单调计数 ----------
    reg [31:0] prod;   // 已写入DDR总数
    reg [31:0] cons;   // 已从DDR预取总数
    // push/pop总量（underflow invariant：pop总数永不超过push总数；
    // 空等（pop_ready&&!pop_valid）是合法行为，不置错）
    reg [31:0] push_total;
    reg [31:0] pop_total;
    wire [31:0] ddr_unread = prod - cons;
    wire [31:0] ddr_room = (NODEQ_CAP > ddr_unread) ? (NODEQ_CAP - ddr_unread) : 32'd0;
    assign dbg_ddr_unread = ddr_unread;
    assign dbg_prod = prod;
    assign dbg_cons = cons;

    // ---------- 读refill：发burst ----------
    // 满8刷16拍；残余(<8)随时刷小burst（O4修正1：不限frame_flush）；
    // ring末端截断（O4修正3）。单context串行。
    wire [31:0] rd_avail = NODEQ_CAP - (cons % NODEQ_CAP); // ≥1
    wire [31:0] rd_want = (ddr_unread >= 8) ? 32'd8 :
                          (ddr_unread > 0 ? ddr_unread : 32'd0);
    wire [31:0] rd_take = (rd_want < rd_avail) ? rd_want : rd_avail;
    reg        rf_act;
    reg [3:0]  rf_beats;     // 已收拍数
    reg [3:0]  rf_nburst;    // 本burst descriptor数（8或残余，末端截断）
    reg [63:0] rf_hold;      // 拼16B的奇拍锁存
    reg        rf_half;      // 已收半个desc
    reg [31:0] rf_base_desc; // 本burst首desc序号（观测用）
    assign rd_data_ready = rf_act;

    // ---------- 写drain：发burst ----------
    // wr FIFO≥8刷16拍；残余随时刷小burst（O4修正2：不限frame_flush）；
    // ring末端截断（O4修正3）。单context串行。
    wire [31:0] wr_avail = NODEQ_CAP - (prod % NODEQ_CAP); // ≥1
    wire [31:0] wr_want = (wr_cnt >= 8) ? 32'd8 : wr_cnt;
    wire [31:0] wr_take = (wr_want < wr_avail) ? wr_want : wr_avail;
    reg        wd_act;
    reg [3:0]  wd_blen;      // 本burst beats-1
    reg [4:0]  wd_sent;      // 本burst已从FIFO取拍数（5bit防16拍回绕；供wlast）
    reg [31:0] wd_base_desc;
    assign dbg_wd_act = wd_act;
    assign flush_done = (wr_cnt == 0) && !wd_act && !wr_req_valid && (ddr_unread == 32'd0);

    integer i;

    always @(posedge clk) begin
        if (rst || frame_start) begin
            pref_head <= 0; pref_tail <= 0; pref_cnt <= 0;
            wr_head <= 0; wr_tail <= 0; wr_cnt <= 0;
            prod <= 0; cons <= 0;
            push_total <= 0; pop_total <= 0;
            err_overflow <= 1'b0;
            err_underflow <= 1'b0;
            rf_act <= 1'b0; rf_beats <= 0; rf_nburst <= 0; rf_half <= 1'b0; rf_hold <= 0; rf_base_desc <= 0;
            wd_act <= 1'b0; wd_blen <= 0; wd_sent <= 0; wd_base_desc <= 0;
            rd_req_valid <= 1'b0; rd_req_addr <= 0; rd_req_len <= 0; rd_req_id <= 0;
            wr_req_valid <= 1'b0; wr_req_addr <= 0; wr_req_len <= 0; wr_req_id <= 0;
            wr_data_valid <= 1'b0; wr_data <= 0; wr_data_last <= 0;
            for (i = 0; i < PREF_DEPTH; i = i + 1) pref_mem[i] <= 0;
            for (i = 0; i < WR_DEPTH; i = i + 1) wr_mem[i] <= 0;
        end else begin
            f_wr_pu = 0; f_wr_po = 0; f_pref_pu = 0; f_pref_po = 0;
            // ---------- 遍历push → 写FIFO ----------
            if (push_valid && push_ready) begin
                wr_mem[wr_tail] <= push_data;
                wr_tail <= (wr_tail == WR_DEPTH - 1) ? 0 : wr_tail + 1;
                f_wr_pu = 1;
                push_total <= push_total + 1;
            end
            // DDR满且写FIFO满时的push → overflow（push_ready已提前拉低，此为双保险）
            if (push_valid && (wr_cnt >= WR_DEPTH) && (ddr_room == 32'd0)) begin
                err_overflow <= 1'b1;
            end
            // ---------- 遍历pop ← 读FIFO ----------
            if (pop_valid && pop_ready) begin
                pref_head <= (pref_head == PREF_DEPTH - 1) ? 0 : pref_head + 1;
                f_pref_po = 1;
                pop_total <= pop_total + 1;
                if (pop_total + 1 > push_total) begin
                    err_underflow <= 1'b1; // pop总数超过push总数：遍历侧多取，结构性不应发生
                end
            end
            // ---------- 读refill：发burst ----------
            // 满8刷16拍；flush后残余(<8)刷小burst（遍历侧pop配合frame_flush语义）。
            // 单context串行（同向不重叠；node流量相对OBUF可忽略，见设计说明）。
            if (!rd_req_valid && !rf_act) begin
                if (!err_overflow && (rd_take > 0) &&
                    ((PREF_DEPTH - pref_cnt) >= rd_take[6:0])) begin
                    rd_req_addr <= nodeq_base + ((cons % NODEQ_CAP) * 16);
                    rd_req_len <= rd_take[3:0] * 2 - 1;
                    rd_req_id <= 3'd0;
                    rd_req_valid <= 1'b1;
                    rf_base_desc <= cons;
                    rf_beats <= 0;
                    rf_half <= 1'b0;
                    rf_nburst <= rd_take[3:0];
                    rf_act <= 1'b1;
                end
            end else if (rd_req_valid && rd_req_ready) begin
                rd_req_valid <= 1'b0;
            end
            // ---------- 读refill：收拍拼desc ----------
            if (rf_act && rd_data_valid && rd_data_ready) begin
                if (!rf_half) begin
                    rf_hold <= rd_data;
                    rf_half <= 1'b1;
                end else begin
                    pref_mem[pref_tail] <= {rd_data, rf_hold};
                    pref_tail <= (pref_tail == PREF_DEPTH - 1) ? 0 : pref_tail + 1;
                    f_pref_pu = 1;
                    rf_half <= 1'b0;
                end
                if ({1'b0, rf_beats} + 5'd1 == {1'b0, rf_nburst} << 1) begin
                    rf_act <= 1'b0;
                    cons <= cons + rf_nburst;
                end else begin
                    rf_beats <= rf_beats + 1;
                end
            end
            // ---------- 写drain：发burst（单context串行，同上） ----------
            if (!wr_req_valid && !wd_act) begin
                if (!err_overflow && (wr_take > 0) && (ddr_room >= wr_take)) begin
                    wr_req_addr <= nodeq_base + ((prod % NODEQ_CAP) * 16);
                    wr_req_len <= wr_take[3:0] * 2 - 1;
                    wr_req_id <= 3'd1;
                    wr_req_valid <= 1'b1;
                    wd_base_desc <= prod;
                    wd_blen <= wr_take[3:0] * 2 - 1;
                    wd_sent <= 0;
                    wd_act <= 1'b1;
                end
            end else if (wr_req_valid && wr_req_ready) begin
                wr_req_valid <= 1'b0;
            end
            // ---------- 写drain：供数（wd_sent门：已取拍数≤blen才取） ----------
            if (wd_act && !wr_data_valid) begin
                if ((wr_cnt > 0) && (wd_sent <= {1'b0, wd_blen})) begin
                    // 取FIFO头desc的对应半字：偶拍低64，奇拍高64
                    if (wd_sent[0] == 1'b0) begin
                        wr_data <= wr_mem[wr_head][63:0];
                    end else begin
                        wr_data <= wr_mem[wr_head][127:64];
                    end
                    wr_data_last <= (wd_sent == {1'b0, wd_blen});
                    wr_data_valid <= 1'b1;
                end
            end else if (wr_data_valid && wr_data_ready) begin
                wr_data_valid <= 1'b0;
                // 无条件递增（供完尾拍后wd_sent=blen+1， presentation门自然关闭；
                // 若停在blen，门恒开导致尾拍无限重发→对端user-last失配hang）
                wd_sent <= wd_sent + 5'd1;
                if (wd_sent[0] == 1'b1) begin
                    // 奇拍发完：该desc出FIFO
                    wr_head <= (wr_head == WR_DEPTH - 1) ? 0 : wr_head + 1;
                    f_wr_po = 1;
                end
            end
            // ---------- 写完成：prod推进 ----------
            if (wr_resp_valid && wr_resp_ready) begin
                if (!wr_resp_ok) begin
                    err_overflow <= 1'b1; // 借用overflow sticky上报HP错误，顶层复核
                end
                prod <= prod + ((wd_blen + 4'd1) >> 1);
                wd_act <= 1'b0;
            end
            // 计数器统一结算：同拍push+pop净零（防双重NBA错误）
            if (f_wr_pu && !f_wr_po) wr_cnt <= wr_cnt + 1;
            else if (!f_wr_pu && f_wr_po) wr_cnt <= wr_cnt - 1;
            if (f_pref_pu && !f_pref_po) pref_cnt <= pref_cnt + 1;
            else if (!f_pref_pu && f_pref_po) pref_cnt <= pref_cnt - 1;
        end
    end

endmodule
