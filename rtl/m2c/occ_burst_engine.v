// occ_burst_engine.v — O4-1 fork自基线axi_burst_engine.v（该文件不动）。
// 唯一改动：前移err_halt与LEN_FIFO声明（基线先用后声明，xvlog --sv拒绝；
// 行为零改动）。基线P02单测语义继承，O4-2以tb_occ_perf全链门复核。
`timescale 1ns/1ps
module occ_burst_engine #(
    parameter [5:0] AXI_ID = 0,
    parameter REQ_DEPTH = 8,
    parameter MAX_OSD = 8,
    parameter WDATA_DEPTH = 64
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        rd_req_valid,
    output wire        rd_req_ready,
    input  wire [31:0] rd_req_addr,
    input  wire [3:0]  rd_req_len,
    input  wire [2:0]  rd_req_id,
    output wire        rd_data_valid,
    input  wire        rd_data_ready,
    output wire [63:0] rd_data,
    output wire        rd_data_last,
    output wire [2:0]  rd_data_id,
    input  wire        wr_req_valid,
    output wire        wr_req_ready,
    input  wire [31:0] wr_req_addr,
    input  wire [3:0]  wr_req_len,
    input  wire [2:0]  wr_req_id,
    input  wire        wr_data_valid,
    output wire        wr_data_ready,
    input  wire [63:0] wr_data,
    input  wire        wr_data_last,
    output wire        wr_resp_valid,
    input  wire        wr_resp_ready,
    output wire [2:0]  wr_resp_id,
    output wire        wr_resp_ok,
    output reg  [7:0]  err_flags, // [0]resp [1]ID [2]rlast [3]未对齐 [4]user-last [5]内部失配
    output wire [3:0]  dbg_osd_r,
    output wire [3:0]  dbg_osd_w,
    output wire        dbg_wq_ne,   // O4-debug：写请求队列非空
    output wire        dbg_rq_ne,   // O4-debug：读请求队列非空
    output wire        dbg_aw_fire, // O4-debug sticky：AW接受过
    output wire [5:0]  dbg_wbeats,  // O4-debug sticky：W握手拍数（饱和63）
    output wire        dbg_b_seen,  // O4-debug sticky：见过B握手
    output wire        dbg_usr_w_fire, // O4-debug sticky：用户W拍进入FIFO
    output wire        dbg_wf_load,    // O4-debug sticky：FIFO拍装入AXI输出级
    output wire        dbg_wf_valid,   // O4-debug current：AXI输出级有数据
    output wire        dbg_wf_ne,      // O4-debug current：WDATA FIFO非空
    output wire        dbg_ws_ne,      // O4-debug current：已有AW对应sub-burst
    output wire        dbg_wl_ne,      // O4-debug current：用户请求长度待消费
    output wire        dbg_wi_vld,     // O4-debug current：AW展开上下文有效
    output wire [5:0]  m_awid,
    output reg  [31:0] m_awaddr,
    output reg  [7:0]  m_awlen,
    output wire [2:0]  m_awsize,
    output wire [1:0]  m_awburst,
    output reg         m_awvalid,
    input  wire        m_awready,
    output reg  [63:0] m_wdata,
    output reg  [7:0]  m_wstrb,
    output reg         m_wlast,
    output reg         m_wvalid,
    input  wire        m_wready,
    input  wire [5:0]  m_bid,
    input  wire [1:0]  m_bresp,
    input  wire        m_bvalid,
    output reg         m_bready,
    output wire [5:0]  m_arid,
    output reg  [31:0] m_araddr,
    output reg  [7:0]  m_arlen,
    output wire [2:0]  m_arsize,
    output wire [1:0]  m_arburst,
    output reg         m_arvalid,
    input  wire        m_arready,
    input  wire [5:0]  m_rid,
    input  wire [63:0] m_rdata,
    input  wire [1:0]  m_rresp,
    input  wire        m_rlast,
    input  wire        m_rvalid,
    output wire        m_rready
);
    assign m_awid = AXI_ID;
    assign m_arid = AXI_ID;
    assign m_awsize = 3'd3;
    assign m_awburst = 2'b01;
    assign m_arsize = 3'd3;
    assign m_arburst = 2'b01;

    // sub-burst切分（addr 8B对齐；rem为剩余拍数≥1；返回beats-1）
    function [3:0] split_len;
        input [31:0] addr;
        input [4:0] rem;
        reg [12:0] to4k;
        reg [9:0] by4k;
        reg [4:0] n;
        begin
            to4k = 13'h1000 - {1'b0, addr[11:0]};
            by4k = to4k[12:3];
            n = rem;
            if (by4k < rem)
                n = by4k[4:0];
            split_len = n - 5'd1;
        end
    endfunction

    // ================= 公共：请求FIFO =================
    // （前移：err_halt/LEN_FIFO在ready组合逻辑前声明，消xvlog先用后声明错）
    reg err_halt;
    reg [3:0] wl_len [0:REQ_DEPTH-1];
    integer wl_head, wl_tail, wl_cnt;
    reg [31:0] rq_addr [0:REQ_DEPTH-1];
    reg [3:0]  rq_len [0:REQ_DEPTH-1];
    reg [2:0]  rq_id [0:REQ_DEPTH-1];
    integer rq_head, rq_tail, rq_cnt;
    reg [31:0] wq_addr [0:REQ_DEPTH-1];
    reg [3:0]  wq_len [0:REQ_DEPTH-1];
    reg [2:0]  wq_id [0:REQ_DEPTH-1];
    integer wq_head, wq_tail, wq_cnt;
    assign dbg_rq_ne = (rq_cnt > 0);
    assign dbg_wq_ne = (wq_cnt > 0);
    // O4-debug sticky历史（电平快照会漏单拍脉冲；sticky记录“发生过”）
    reg aw_fire_q, b_seen_q, usr_w_fire_q, wf_load_q;
    reg [5:0] wbeats_q;
    assign dbg_aw_fire = aw_fire_q;
    assign dbg_wbeats = wbeats_q;
    assign dbg_b_seen = b_seen_q;
    assign dbg_usr_w_fire = usr_w_fire_q;
    assign dbg_wf_load = wf_load_q;
    assign rd_req_ready = (rq_cnt < REQ_DEPTH) && !err_halt;
    assign wr_req_ready = (wq_cnt < REQ_DEPTH) && !err_halt && (wl_cnt < REQ_DEPTH);

    // ================= 读路 =================
    // SUB_FIFO：在飞读sub-burst（AR握手压入，完成弹出）
    reg [3:0] rs_blen [0:MAX_OSD-1];
    reg       rs_last [0:MAX_OSD-1];
    integer rs_head, rs_tail, rs_cnt;
    // REQ_TRACK：请求级跟踪（accept压入，完成退役）
    reg [2:0] rt_id [0:REQ_DEPTH-1];
    reg [4:0] rt_rem [0:REQ_DEPTH-1];
    integer rt_head, rt_tail, rt_cnt;
    // CUR_ISSUE：正在展开的请求
    reg [31:0] ri_addr;
    reg [4:0]  ri_rem;
    reg [2:0]  ri_id;
    reg        ri_vld;
    reg [3:0]  r_beat;      // 头sub-burst已完成拍数
    reg [3:0]  osd_r;
    assign dbg_osd_r = osd_r;
    reg [2:0] wc_id [0:REQ_DEPTH-1];
    reg       wc_ok [0:REQ_DEPTH-1];
    integer wc_head, wc_tail, wc_cnt;
    assign wr_resp_valid = (wc_cnt > 0);
    assign wr_resp_id = wc_id[wc_head];
    assign wr_resp_ok = wc_ok[wc_head];

    // ================= 写路 =================
    reg [3:0] ws_blen [0:MAX_OSD-1];
    reg       ws_last [0:MAX_OSD-1];
    integer ws_head, ws_tail, ws_cnt;
    reg [2:0] wt_id [0:REQ_DEPTH-1];
    reg [4:0] wt_rem [0:REQ_DEPTH-1];
    reg       wt_ok [0:REQ_DEPTH-1];
    integer wt_head, wt_tail, wt_cnt;
    reg [31:0] wi_addr;
    reg [4:0]  wi_rem;
    reg [2:0]  wi_id;
    reg        wi_vld;
    reg [4:0]  w_sent;      // 头sub-burst已呈现拍数（5bit防16拍回绕；B退役清零）
    reg [3:0]  osd_w;
    assign dbg_osd_w = osd_w;
    // （err_halt已前移，见请求FIFO节）
    reg drain_r;
    integer i;
    // push/pop脉冲（blocking临时量，每拍先清零；解决同拍push+pop双重NBA计数错误）
    reg f_rq_pu, f_rq_po, f_wq_pu, f_wq_po, f_wc_pu, f_wc_po;
    reg f_rt_pu, f_rt_po, f_wt_pu, f_wt_po, f_wl_pu, f_wl_po;
    reg f_rs_pu, f_rs_po, f_ws_pu, f_ws_po, f_wf_pu, f_wf_po;
    reg f_ord_pu, f_ord_po, f_owd_pu, f_owd_po;

    // WDATA_FIFO（FWFT）：用户拍+last解耦
    reg [63:0] wf_dat [0:WDATA_DEPTH-1];
    reg        wf_lst [0:WDATA_DEPTH-1];
    integer wf_head, wf_tail, wf_cnt;
    reg [63:0] wf_dout;
    reg        wf_lout;
    reg        wf_valid;
    assign dbg_wf_valid = wf_valid;
    assign dbg_wf_ne = (wf_cnt > 0);
    assign dbg_ws_ne = (ws_cnt > 0);
    assign dbg_wl_ne = (wl_cnt > 0);
    assign dbg_wi_vld = wi_vld;
    assign wr_data_ready = (wf_cnt < WDATA_DEPTH) && !err_halt;
    // LEN_FIFO：用户请求帧长（push侧last核对；声明已前移，见请求FIFO节）
    reg [4:0] wl_acc;      // 本请求已push拍数
    reg       wl_vld;      // 有正在push的请求

    // 读数据直通
    assign rd_data_valid = m_rvalid && (rs_cnt > 0) && !drain_r;
    assign rd_data = m_rdata;
    assign rd_data_last = (r_beat == rs_blen[rs_head]) &&
                          (rt_rem[rt_head] == ({1'b0, rs_blen[rs_head]} + 5'd1));
    assign rd_data_id = rt_id[rt_head];

    // m_rready组合跟随用户ready（无寄存器滞后：用户以(rd_v&&rd_r)判定握手，
    // 若m_rready打一拍，用户会在首拍误判已握手而重复消费）。
    assign m_rready = drain_r ? 1'b1 : rd_data_ready;

    always @(posedge clk) begin
        if (rst) begin
            rq_head <= 0; rq_tail <= 0; rq_cnt <= 0;
            wq_head <= 0; wq_tail <= 0; wq_cnt <= 0;
            wc_head <= 0; wc_tail <= 0; wc_cnt <= 0;
            rs_head <= 0; rs_tail <= 0; rs_cnt <= 0;
            rt_head <= 0; rt_tail <= 0; rt_cnt <= 0;
            ri_vld <= 1'b0; ri_rem <= 0; ri_id <= 0; ri_addr <= 0;
            r_beat <= 0;
            osd_r <= 0;
            ws_head <= 0; ws_tail <= 0; ws_cnt <= 0;
            wt_head <= 0; wt_tail <= 0; wt_cnt <= 0;
            wi_vld <= 1'b0; wi_rem <= 0; wi_id <= 0; wi_addr <= 0;
            w_sent <= 4'd0;
            osd_w <= 0;
            wf_head <= 0; wf_tail <= 0; wf_cnt <= 0;
            wf_dout <= 0; wf_lout <= 0; wf_valid <= 1'b0;
            wl_head <= 0; wl_tail <= 0; wl_cnt <= 0;
            wl_acc <= 0; wl_vld <= 1'b0;
            err_flags <= 8'd0; err_halt <= 1'b0;
            drain_r <= 1'b0;
            aw_fire_q <= 1'b0; b_seen_q <= 1'b0; wbeats_q <= 6'd0;
            usr_w_fire_q <= 1'b0; wf_load_q <= 1'b0;
            m_awvalid <= 1'b0; m_wvalid <= 1'b0; m_bready <= 1'b0;
            m_arvalid <= 1'b0;
            m_awaddr <= 0; m_awlen <= 0; m_wdata <= 0; m_wstrb <= 8'hFF; m_wlast <= 0;
            m_araddr <= 0; m_arlen <= 0;
            for (i = 0; i < REQ_DEPTH; i = i + 1) begin
                rq_addr[i] <= 0; rq_len[i] <= 0; rq_id[i] <= 0;
                wq_addr[i] <= 0; wq_len[i] <= 0; wq_id[i] <= 0;
                wc_id[i] <= 0; wc_ok[i] <= 0;
                rt_id[i] <= 0; rt_rem[i] <= 0;
                wt_id[i] <= 0; wt_rem[i] <= 0; wt_ok[i] <= 0;
                wl_len[i] <= 0;
            end
            for (i = 0; i < MAX_OSD; i = i + 1) begin
                rs_blen[i] <= 0; rs_last[i] <= 0;
                ws_blen[i] <= 0; ws_last[i] <= 0;
            end
            for (i = 0; i < WDATA_DEPTH; i = i + 1) begin
                wf_dat[i] <= 0; wf_lst[i] <= 0;
            end
        end else begin
            // push/pop脉冲清零（blocking临时量，本拍内先后置位，末尾统一结算）
            f_rq_pu = 0; f_rq_po = 0; f_wq_pu = 0; f_wq_po = 0;
            f_wc_pu = 0; f_wc_po = 0; f_rt_pu = 0; f_rt_po = 0;
            f_wt_pu = 0; f_wt_po = 0; f_wl_pu = 0; f_wl_po = 0;
            f_rs_pu = 0; f_rs_po = 0; f_ws_pu = 0; f_ws_po = 0;
            f_wf_pu = 0; f_wf_po = 0;
            f_ord_pu = 0; f_ord_po = 0; f_owd_pu = 0; f_owd_po = 0;
            // ================= 请求接收 =================
            if (rd_req_valid && rd_req_ready) begin
`ifdef OCC_TRACE
                $display("%0t ENG_RQACC addr=%h len=%0d id=%0d",
                         $time, rd_req_addr, rd_req_len, rd_req_id);
`endif
                if (rd_req_addr[2:0] != 3'd0) begin
                    err_flags[3] <= 1'b1;
                    err_halt <= 1'b1;
                end else begin
                    rq_addr[rq_tail] <= rd_req_addr;
                    rq_len[rq_tail] <= rd_req_len;
                    rq_id[rq_tail] <= rd_req_id;
                    rq_tail <= (rq_tail == REQ_DEPTH - 1) ? 0 : rq_tail + 1;
                    f_rq_pu = 1;
                    rt_id[rt_tail] <= rd_req_id;
                    rt_rem[rt_tail] <= {1'b0, rd_req_len} + 5'd1;
                    rt_tail <= (rt_tail == REQ_DEPTH - 1) ? 0 : rt_tail + 1;
                    f_rt_pu = 1;
                end
            end
            if (wr_req_valid && wr_req_ready) begin
                if (wr_req_addr[2:0] != 3'd0) begin
                    err_flags[3] <= 1'b1;
                    err_halt <= 1'b1;
                end else begin
                    wq_addr[wq_tail] <= wr_req_addr;
                    wq_len[wq_tail] <= wr_req_len;
                    wq_id[wq_tail] <= wr_req_id;
                    wq_tail <= (wq_tail == REQ_DEPTH - 1) ? 0 : wq_tail + 1;
                    f_wq_pu = 1;
                    wt_id[wt_tail] <= wr_req_id;
                    wt_rem[wt_tail] <= {1'b0, wr_req_len} + 5'd1;
                    wt_ok[wt_tail] <= 1'b1;
                    wt_tail <= (wt_tail == REQ_DEPTH - 1) ? 0 : wt_tail + 1;
                    f_wt_pu = 1;
                    wl_len[wl_tail] <= wr_req_len;
                    wl_tail <= (wl_tail == REQ_DEPTH - 1) ? 0 : wl_tail + 1;
                    f_wl_pu = 1;
                end
            end
            // 写完成退役（保持到用户接受）
            if (wr_resp_valid && wr_resp_ready) begin
                wc_head <= (wc_head == REQ_DEPTH - 1) ? 0 : wc_head + 1;
                f_wc_po = 1;
            end
            // WDATA push + LEN核对
            if (wr_data_valid && wr_data_ready) begin
                usr_w_fire_q <= 1'b1;
                if (!wl_vld) begin
                    // 新请求首拍：LEN_FIFO头即本请求帧长
                    wl_vld <= 1'b1;
                    wl_acc <= 5'd1;
                    if (wr_data_last && (({1'b0, wl_len[wl_head]} + 5'd1) != 5'd1)) begin
                        err_flags[4] <= 1'b1;
                        err_halt <= 1'b1;
                    end
                    if (wr_data_last) begin
                        wl_head <= (wl_head == REQ_DEPTH - 1) ? 0 : wl_head + 1;
                        f_wl_po = 1;
                        wl_vld <= 1'b0;
                        wl_acc <= 5'd0;
                    end
                end else begin
                    wl_acc <= wl_acc + 5'd1;
                    if (wr_data_last) begin
                        if (wl_acc + 5'd1 != ({1'b0, wl_len[wl_head]} + 5'd1)) begin
                            err_flags[4] <= 1'b1;
                            err_halt <= 1'b1;
                        end
                        wl_head <= (wl_head == REQ_DEPTH - 1) ? 0 : wl_head + 1;
                        f_wl_po = 1;
                        wl_vld <= 1'b0;
                        wl_acc <= 5'd0;
                    end else if (wl_acc + 5'd1 == ({1'b0, wl_len[wl_head]} + 5'd1)) begin
                        err_flags[4] <= 1'b1;
                        err_halt <= 1'b1;
                    end
                end
                wf_dat[wf_tail] <= wr_data;
                wf_lst[wf_tail] <= wr_data_last;
                wf_tail <= (wf_tail == WDATA_DEPTH - 1) ? 0 : wf_tail + 1;
                f_wf_pu = 1;
            end
            // WDATA FWFT输出维护
            if (!wf_valid && (wf_cnt > 0)) begin
                wf_load_q <= 1'b1;
                wf_dout <= wf_dat[wf_head];
                wf_lout <= wf_lst[wf_head];
                wf_head <= (wf_head == WDATA_DEPTH - 1) ? 0 : wf_head + 1;
                f_wf_po = 1;
                wf_valid <= 1'b1;
            end

            // ================= 读AR展开 =================
            if (!m_arvalid) begin
                if (!err_halt && (osd_r < MAX_OSD)) begin
                    if (!ri_vld) begin
                        if (rq_cnt > 0) begin
                            ri_addr <= rq_addr[rq_head];
                            ri_rem <= {1'b0, rq_len[rq_head]} + 5'd1;
                            ri_id <= rq_id[rq_head];
                            ri_vld <= 1'b1;
                            rq_head <= (rq_head == REQ_DEPTH - 1) ? 0 : rq_head + 1;
                            f_rq_po = 1;
                        end
                    end
                    if (ri_vld) begin
                        m_araddr <= ri_addr;
                        m_arlen <= split_len(ri_addr, ri_rem);
                        m_arvalid <= 1'b1;
                    end
                end
            end else if (m_arvalid && m_arready) begin
                m_arvalid <= 1'b0;
`ifdef OCC_TRACE
                $display("%0t ENG_AR addr=%h len=%0d", $time, ri_addr,
                         split_len(ri_addr, ri_rem));
`endif
                // AR握手：SUB压入，CUR推进
                rs_blen[rs_tail] <= split_len(ri_addr, ri_rem);
                rs_last[rs_tail] <= (ri_rem <= ({1'b0, split_len(ri_addr, ri_rem)} + 5'd1));
                rs_tail <= (rs_tail == MAX_OSD - 1) ? 0 : rs_tail + 1;
                f_rs_pu = 1;
                f_ord_pu = 1;
                ri_addr <= ri_addr + (({1'b0, split_len(ri_addr, ri_rem)} + 5'd1) << 3);
                ri_rem <= ri_rem - (({1'b0, split_len(ri_addr, ri_rem)} + 5'd1));
                if (ri_rem <= (({1'b0, split_len(ri_addr, ri_rem)} + 5'd1)))
                    ri_vld <= 1'b0;
            end
            // ================= 读R消费（头sub-burst推进） =================
            if (m_rvalid && m_rready && (rs_cnt > 0)) begin
                if (m_rresp != 2'b00) begin
                    err_flags[0] <= 1'b1;
                    err_halt <= 1'b1;
                end
                if (m_rid != AXI_ID) begin
                    err_flags[1] <= 1'b1;
                    err_halt <= 1'b1;
                end
                if (m_rlast != (r_beat == rs_blen[rs_head])) begin
                    err_flags[2] <= 1'b1;
                    err_halt <= 1'b1;
                end
                if (r_beat == rs_blen[rs_head]) begin
`ifdef OCC_TRACE
                    $display("%0t ENG_SUBRET blen=%0d rlast=%b",
                             $time, rs_blen[rs_head], rs_last[rs_head]);
`endif
                    f_ord_po = 1;
                    rs_head <= (rs_head == MAX_OSD - 1) ? 0 : rs_head + 1;
                    f_rs_po = 1;
                    r_beat <= 4'd0;
                    // 请求级剩余扣减
                    rt_rem[rt_head] <= rt_rem[rt_head] - ({1'b0, rs_blen[rs_head]} + 5'd1);
                    if (rs_last[rs_head]) begin
                        if (rt_rem[rt_head] != ({1'b0, rs_blen[rs_head]} + 5'd1)) begin
                            err_flags[5] <= 1'b1;
                            err_halt <= 1'b1;
                        end
                        rt_head <= (rt_head == REQ_DEPTH - 1) ? 0 : rt_head + 1;
                        f_rt_po = 1;
                    end
                    // 非drain下：用户同拍取数（rd_data_valid组合输出已保证可见）
                end else begin
                    r_beat <= r_beat + 4'd1;
                end
            end
            if (err_halt && !drain_r)
                drain_r <= 1'b1;

            // ================= 写AW展开 =================
            if (!m_awvalid) begin
                if (!err_halt && (osd_w < MAX_OSD)) begin
                    if (!wi_vld) begin
                        if (wq_cnt > 0) begin
                            wi_addr <= wq_addr[wq_head];
                            wi_rem <= {1'b0, wq_len[wq_head]} + 5'd1;
                            wi_id <= wq_id[wq_head];
                            wi_vld <= 1'b1;
                            wq_head <= (wq_head == REQ_DEPTH - 1) ? 0 : wq_head + 1;
                            f_wq_po = 1;
                        end
                    end
                    if (wi_vld) begin
                        m_awaddr <= wi_addr;
                        m_awlen <= split_len(wi_addr, wi_rem);
                        m_awvalid <= 1'b1;
                    end
                end
            end else if (m_awvalid && m_awready) begin
                m_awvalid <= 1'b0;
                aw_fire_q <= 1'b1; // sticky：AW接受过
                ws_blen[ws_tail] <= split_len(wi_addr, wi_rem);
                ws_last[ws_tail] <= (wi_rem <= ({1'b0, split_len(wi_addr, wi_rem)} + 5'd1));
                ws_tail <= (ws_tail == MAX_OSD - 1) ? 0 : ws_tail + 1;
                f_ws_pu = 1;
                f_owd_pu = 1;
                wi_addr <= wi_addr + (({1'b0, split_len(wi_addr, wi_rem)} + 5'd1) << 3);
                wi_rem <= wi_rem - (({1'b0, split_len(wi_addr, wi_rem)} + 5'd1));
                if (wi_rem <= (({1'b0, split_len(wi_addr, wi_rem)} + 5'd1)))
                    wi_vld <= 1'b0;
            end
            // ================= 写W发送（从WDATA_FIFO拉取，属头sub-burst） =================
            // w_sent门：已呈现拍数≤blen才呈现；B退役清零。杜绝尾拍后重发。
            if (!m_wvalid) begin
                if (wf_valid && (ws_cnt > 0) && !err_halt && (w_sent <= {1'b0, ws_blen[ws_head]})) begin
                    m_wdata <= wf_dout;
                    m_wstrb <= 8'hFF;
                    m_wlast <= (w_sent == {1'b0, ws_blen[ws_head]});
                    m_wvalid <= 1'b1;
                end
            end else if (m_wvalid && m_wready) begin
                m_wvalid <= 1'b0;
                wf_valid <= 1'b0;
                w_sent <= w_sent + 5'd1;
                if (wbeats_q != 6'd63) wbeats_q <= wbeats_q + 6'd1; // sticky计数
            end
            m_bready <= 1'b1;
            if (m_bvalid && m_bready && (ws_cnt > 0)) begin
                m_bready <= 1'b0;
                b_seen_q <= 1'b1; // sticky：见过B握手
                f_owd_po = 1;
                if ((m_bid != AXI_ID) || (m_bresp != 2'b00)) begin
                    wt_ok[wt_head] <= 1'b0;
                    err_flags[m_bresp != 2'b00 ? 0 : 1] <= 1'b1;
                    err_halt <= 1'b1;
                end
                ws_head <= (ws_head == MAX_OSD - 1) ? 0 : ws_head + 1;
                f_ws_po = 1;
            w_sent <= 5'd0;
                wt_rem[wt_head] <= wt_rem[wt_head] - ({1'b0, ws_blen[ws_head]} + 5'd1);
                if (ws_last[ws_head]) begin
                    if (wt_rem[wt_head] != ({1'b0, ws_blen[ws_head]} + 5'd1)) begin
                        err_flags[5] <= 1'b1;
                        err_halt <= 1'b1;
                    end
                    wc_id[wc_tail] <= wt_id[wt_head];
                    wc_ok[wc_tail] <= wt_ok[wt_head];
                    wc_tail <= (wc_tail == REQ_DEPTH - 1) ? 0 : wc_tail + 1;
                    f_wc_pu = 1;
                    wt_head <= (wt_head == REQ_DEPTH - 1) ? 0 : wt_head + 1;
                    f_wt_po = 1;
                end
            end
            // 计数器统一结算：同拍push+pop净零（防双重NBA错误）
            if (f_rq_pu && !f_rq_po) rq_cnt <= rq_cnt + 1;
            else if (!f_rq_pu && f_rq_po) rq_cnt <= rq_cnt - 1;
            if (f_wq_pu && !f_wq_po) wq_cnt <= wq_cnt + 1;
            else if (!f_wq_pu && f_wq_po) wq_cnt <= wq_cnt - 1;
            if (f_wc_pu && !f_wc_po) wc_cnt <= wc_cnt + 1;
            else if (!f_wc_pu && f_wc_po) wc_cnt <= wc_cnt - 1;
            if (f_rt_pu && !f_rt_po) rt_cnt <= rt_cnt + 1;
            else if (!f_rt_pu && f_rt_po) rt_cnt <= rt_cnt - 1;
            if (f_wt_pu && !f_wt_po) wt_cnt <= wt_cnt + 1;
            else if (!f_wt_pu && f_wt_po) wt_cnt <= wt_cnt - 1;
            if (f_wl_pu && !f_wl_po) wl_cnt <= wl_cnt + 1;
            else if (!f_wl_pu && f_wl_po) wl_cnt <= wl_cnt - 1;
            if (f_rs_pu && !f_rs_po) rs_cnt <= rs_cnt + 1;
            else if (!f_rs_pu && f_rs_po) rs_cnt <= rs_cnt - 1;
            if (f_ws_pu && !f_ws_po) ws_cnt <= ws_cnt + 1;
            else if (!f_ws_pu && f_ws_po) ws_cnt <= ws_cnt - 1;
            if (f_wf_pu && !f_wf_po) wf_cnt <= wf_cnt + 1;
            else if (!f_wf_pu && f_wf_po) wf_cnt <= wf_cnt - 1;
            if (f_ord_pu && !f_ord_po) osd_r <= osd_r + 4'd1;
            else if (!f_ord_pu && f_ord_po) osd_r <= osd_r - 4'd1;
            if (f_owd_pu && !f_owd_po) osd_w <= osd_w + 4'd1;
            else if (!f_owd_pu && f_owd_po) osd_w <= osd_w - 4'd1;
        end
    end

endmodule
