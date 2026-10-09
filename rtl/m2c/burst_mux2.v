// burst_mux2: 2客户端 → 1 burst engine用户口仲裁（O4-1新建）。
// rd/wr独立通道；请求级round-robin；数据/响应按id硬分发（A=node:rd0/wr1，B=point:rd2..5/wr6..7）。
// id由各客户端在req上自带透传，本模块不改写。调用方须保证id不重叠。
// 写数据：req握手后锁定该客户端直到wr_data_last握手（引擎按SUB边界拉数，要求
//   同一请求数据连续来自同一客户端）。
module burst_mux2 (
    input  wire        clk,
    input  wire        rst,
    // ---- 客户端A读 ----
    input  wire        a_rd_req_valid,
    output wire        a_rd_req_ready,
    input  wire [31:0] a_rd_req_addr,
    input  wire [3:0]  a_rd_req_len,
    input  wire [2:0]  a_rd_req_id,
    output wire        a_rd_data_valid,
    input  wire        a_rd_data_ready,
    output wire [63:0] a_rd_data,
    output wire        a_rd_data_last,
    output wire [2:0]  a_rd_data_id,
    // ---- 客户端A写 ----
    input  wire        a_wr_req_valid,
    output wire        a_wr_req_ready,
    input  wire [31:0] a_wr_req_addr,
    input  wire [3:0]  a_wr_req_len,
    input  wire [2:0]  a_wr_req_id,
    input  wire        a_wr_data_valid,
    output wire        a_wr_data_ready,
    input  wire [63:0] a_wr_data,
    input  wire        a_wr_data_last,
    output wire        a_wr_resp_valid,
    input  wire        a_wr_resp_ready,
    output wire [2:0]  a_wr_resp_id,
    output wire        a_wr_resp_ok,
    // ---- 客户端B读 ----
    input  wire        b_rd_req_valid,
    output wire        b_rd_req_ready,
    input  wire [31:0] b_rd_req_addr,
    input  wire [3:0]  b_rd_req_len,
    input  wire [2:0]  b_rd_req_id,
    output wire        b_rd_data_valid,
    input  wire        b_rd_data_ready,
    output wire [63:0] b_rd_data,
    output wire        b_rd_data_last,
    output wire [2:0]  b_rd_data_id,
    // ---- 客户端B写 ----
    input  wire        b_wr_req_valid,
    output wire        b_wr_req_ready,
    input  wire [31:0] b_wr_req_addr,
    input  wire [3:0]  b_wr_req_len,
    input  wire [2:0]  b_wr_req_id,
    input  wire        b_wr_data_valid,
    output wire        b_wr_data_ready,
    input  wire [63:0] b_wr_data,
    input  wire        b_wr_data_last,
    output wire        b_wr_resp_valid,
    input  wire        b_wr_resp_ready,
    output wire [2:0]  b_wr_resp_id,
    output wire        b_wr_resp_ok,
    // ---- 引擎侧读 ----
    output wire        e_rd_req_valid,
    input  wire        e_rd_req_ready,
    output wire [31:0] e_rd_req_addr,
    output wire [3:0]  e_rd_req_len,
    output wire [2:0]  e_rd_req_id,
    input  wire        e_rd_data_valid,
    output wire        e_rd_data_ready,
    input  wire [63:0] e_rd_data,
    input  wire        e_rd_data_last,
    input  wire [2:0]  e_rd_data_id,
    // ---- 引擎侧写 ----
    output wire        e_wr_req_valid,
    input  wire        e_wr_req_ready,
    output wire [31:0] e_wr_req_addr,
    output wire [3:0]  e_wr_req_len,
    output wire [2:0]  e_wr_req_id,
    output wire        e_wr_data_valid,
    input  wire        e_wr_data_ready,
    output wire [63:0] e_wr_data,
    output wire        e_wr_data_last,
    input  wire        e_wr_resp_valid,
    output wire        e_wr_resp_ready,
    input  wire [2:0]  e_wr_resp_id,
    input  wire        e_wr_resp_ok,
    output wire        dbg_wr_held,   // O4-debug：写数据锁定中
    output wire        dbg_wr_hold_b  // O4-debug：锁定对象（1=B）
);
    // ---------- 读请求round-robin ----------
    reg rr_rd;
    wire a_rd_fire = a_rd_req_valid && a_rd_req_ready;
    wire b_rd_fire = b_rd_req_valid && b_rd_req_ready;
    wire sel_a_rd = a_rd_req_valid && (!b_rd_req_valid || !rr_rd);
    assign a_rd_req_ready = e_rd_req_ready && sel_a_rd;
    assign b_rd_req_ready = e_rd_req_ready && !sel_a_rd && b_rd_req_valid;
    assign e_rd_req_valid = a_rd_req_valid || b_rd_req_valid;
    assign e_rd_req_addr = sel_a_rd ? a_rd_req_addr : b_rd_req_addr;
    assign e_rd_req_len = sel_a_rd ? a_rd_req_len : b_rd_req_len;
    assign e_rd_req_id = sel_a_rd ? a_rd_req_id : b_rd_req_id;
    always @(posedge clk) begin
        if (rst)
            rr_rd <= 1'b0;
        else if (a_rd_fire && b_rd_req_valid)
            rr_rd <= 1'b1;   // A刚走且B也在等，下次让B
        else if (b_rd_fire && a_rd_req_valid)
            rr_rd <= 1'b0;
    end
    // ---------- 读数据按id分发（A=node rd id0，其余归B） ----------
    wire rd_is_a = (e_rd_data_id == 3'd0);
    assign a_rd_data_valid = e_rd_data_valid && rd_is_a;
    assign b_rd_data_valid = e_rd_data_valid && !rd_is_a;
    assign a_rd_data = e_rd_data;
    assign b_rd_data = e_rd_data;
    assign a_rd_data_last = e_rd_data_last;
    assign b_rd_data_last = e_rd_data_last;
    assign a_rd_data_id = e_rd_data_id;
    assign b_rd_data_id = e_rd_data_id;
    assign e_rd_data_ready = rd_is_a ? a_rd_data_ready : b_rd_data_ready;
    // ---------- 写请求round-robin + 数据锁定 ----------
    reg rr_wr;
    reg wr_held;   // 数据阶段锁定中
    reg wr_hold_b; // 1=锁定B，0=锁定A
    assign dbg_wr_held = wr_held;
    assign dbg_wr_hold_b = wr_hold_b;
    wire a_wr_fire = a_wr_req_valid && a_wr_req_ready;
    wire b_wr_fire = b_wr_req_valid && b_wr_req_ready;
    wire sel_a_wr = !wr_held && a_wr_req_valid && (!b_wr_req_valid || !rr_wr);
    assign a_wr_req_ready = e_wr_req_ready && sel_a_wr;
    assign b_wr_req_ready = e_wr_req_ready && !wr_held && !sel_a_wr && b_wr_req_valid;
    assign e_wr_req_valid = wr_held ? 1'b0 : (a_wr_req_valid || b_wr_req_valid);
    assign e_wr_req_addr = (wr_held ? wr_hold_b : !sel_a_wr) ? b_wr_req_addr : a_wr_req_addr;
    assign e_wr_req_len = (wr_held ? wr_hold_b : !sel_a_wr) ? b_wr_req_len : a_wr_req_len;
    assign e_wr_req_id = (wr_held ? wr_hold_b : !sel_a_wr) ? b_wr_req_id : a_wr_req_id;
    // 写数据走锁定方
    assign a_wr_data_ready = e_wr_data_ready && wr_held && !wr_hold_b;
    assign b_wr_data_ready = e_wr_data_ready && wr_held && wr_hold_b;
    assign e_wr_data_valid = wr_held ? (wr_hold_b ? b_wr_data_valid : a_wr_data_valid) : 1'b0;
    assign e_wr_data = wr_hold_b ? b_wr_data : a_wr_data;
    assign e_wr_data_last = wr_hold_b ? b_wr_data_last : a_wr_data_last;
    wire wr_last_fire = e_wr_data_valid && e_wr_data_ready && e_wr_data_last;
    always @(posedge clk) begin
        if (rst) begin
            rr_wr <= 1'b0; wr_held <= 1'b0; wr_hold_b <= 1'b0;
        end else if (!wr_held) begin
            if (a_wr_fire || b_wr_fire) begin
                wr_held <= 1'b1;
                // a_wr_fire蕴含A被授予（双方有效时rr=1则A不开）；否则必是B被授予
                wr_hold_b <= !a_wr_fire;
                if (a_wr_fire && b_wr_req_valid)
                    rr_wr <= 1'b1;
                else if (b_wr_fire && a_wr_req_valid)
                    rr_wr <= 1'b0;
            end
        end else if (wr_last_fire) begin
            wr_held <= 1'b0;
        end
    end
    // ---------- 写响应按id分发（A=node wr id1，其余归B） ----------
    wire wr_is_a = (e_wr_resp_id == 3'd1);
    assign a_wr_resp_valid = e_wr_resp_valid && wr_is_a;
    assign b_wr_resp_valid = e_wr_resp_valid && !wr_is_a;
    assign a_wr_resp_id = e_wr_resp_id;
    assign b_wr_resp_id = e_wr_resp_id;
    assign a_wr_resp_ok = e_wr_resp_ok;
    assign b_wr_resp_ok = e_wr_resp_ok;
    assign e_wr_resp_ready = wr_is_a ? a_wr_resp_ready : b_wr_resp_ready;
endmodule
