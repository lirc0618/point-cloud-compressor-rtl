// occ_perf_top: occ-only burst版系统顶层（O4-1新建，occ_top.v不动）。
// HP0 64-bit: point行缓冲 + node_queue(16B ring)经burst_mux2共享1 burst engine；
// HP2 64-bit: OUT occ经occ_out_hp2单客户端burst写。
// 引擎=occ_perf_engine（O2控制+6处barrier协同）；Lite/packer与O3同实例复用。
// DDR布局（与bench约定；点缓冲每点8B，故PBUF各512KB）：
//   PBUF_A 0x10000000 / PBUF_B 0x10080000（各512KB=65536点）；
//   NODEQ ring 1MB @0x10100000（65536×16B，在飞峰值32066×2余量；TAB/LEAF回收）；
//   OUT 256KB @0x10900000；STREAM_ARENA/mailbox不变。
module occ_perf_top #(
    parameter integer CLOCK_HZ = 80000000
) (
    input  wire        clk,           // FCLK_CLK0 80MHz
    input  wire        rst,           // 高有效同步复位
    // AXI-Lite从（0x43C00000/64K，与O3同址）
    input  wire [31:0] S_AXI_awaddr,
    input  wire [2:0]  S_AXI_awprot,
    input  wire        S_AXI_awvalid,
    output wire        S_AXI_awready,
    input  wire [31:0] S_AXI_wdata,
    input  wire [3:0]  S_AXI_wstrb,
    input  wire        S_AXI_wvalid,
    output wire        S_AXI_wready,
    output wire [1:0]  S_AXI_bresp,
    output wire        S_AXI_bvalid,
    input  wire        S_AXI_bready,
    input  wire [31:0] S_AXI_araddr,
    input  wire [2:0]  S_AXI_arprot,
    input  wire        S_AXI_arvalid,
    output wire        S_AXI_arready,
    output wire [31:0] S_AXI_rdata,
    output wire [1:0]  S_AXI_rresp,
    output wire        S_AXI_rvalid,
    input  wire        S_AXI_rready,
    // M00: HP0 64-bit burst（point+node）
    // 旁带必须显式驱动（M2b血案：悬空致互联/HP挂死；值沿用M2b proven：CACHE=0011/PROT=000）
    output wire [5:0]  M00_AXI_awid,
    output wire [31:0] M00_AXI_awaddr, output wire [7:0] M00_AXI_awlen, output wire [2:0] M00_AXI_awsize,
    output wire [1:0] M00_AXI_awburst, output wire M00_AXI_awlock, output wire [3:0] M00_AXI_awcache,
    output wire [2:0] M00_AXI_awprot, output wire [3:0] M00_AXI_awqos,
    output wire M00_AXI_awvalid, input wire M00_AXI_awready,
    output wire [63:0] M00_AXI_wdata, output wire [7:0] M00_AXI_wstrb, output wire M00_AXI_wlast,
    output wire M00_AXI_wvalid, input wire M00_AXI_wready,
    input wire [5:0] M00_AXI_bid, input wire [1:0] M00_AXI_bresp, input wire M00_AXI_bvalid, output wire M00_AXI_bready,
    output wire [5:0]  M00_AXI_arid,
    output wire [31:0] M00_AXI_araddr, output wire [7:0] M00_AXI_arlen, output wire [2:0] M00_AXI_arsize,
    output wire [1:0] M00_AXI_arburst, output wire M00_AXI_arlock, output wire [3:0] M00_AXI_arcache,
    output wire [2:0] M00_AXI_arprot, output wire [3:0] M00_AXI_arqos,
    output wire M00_AXI_arvalid, input wire M00_AXI_arready,
    input wire [5:0] M00_AXI_rid, input wire [63:0] M00_AXI_rdata, input wire [1:0] M00_AXI_rresp,
    input wire M00_AXI_rlast, input wire M00_AXI_rvalid, output wire M00_AXI_rready,
    // M01: HP2 64-bit burst（OUT）
    output wire [5:0]  M01_AXI_awid,
    output wire [31:0] M01_AXI_awaddr, output wire [7:0] M01_AXI_awlen, output wire [2:0] M01_AXI_awsize,
    output wire [1:0] M01_AXI_awburst, output wire M01_AXI_awlock, output wire [3:0] M01_AXI_awcache,
    output wire [2:0] M01_AXI_awprot, output wire [3:0] M01_AXI_awqos,
    output wire M01_AXI_awvalid, input wire M01_AXI_awready,
    output wire [63:0] M01_AXI_wdata, output wire [7:0] M01_AXI_wstrb, output wire M01_AXI_wlast,
    output wire M01_AXI_wvalid, input wire M01_AXI_wready,
    input wire [5:0] M01_AXI_bid, input wire [1:0] M01_AXI_bresp, input wire M01_AXI_bvalid, output wire M01_AXI_bready,
    output wire [5:0]  M01_AXI_arid,
    output wire [31:0] M01_AXI_araddr, output wire [7:0] M01_AXI_arlen, output wire [2:0] M01_AXI_arsize,
    output wire [1:0] M01_AXI_arburst, output wire M01_AXI_arlock, output wire [3:0] M01_AXI_arcache,
    output wire [2:0] M01_AXI_arprot, output wire [3:0] M01_AXI_arqos,
    output wire M01_AXI_arvalid, input wire M01_AXI_arready,
    input wire [5:0] M01_AXI_rid, input wire [63:0] M01_AXI_rdata, input wire [1:0] M01_AXI_rresp,
    input wire M01_AXI_rlast, input wire M01_AXI_rvalid, output wire M01_AXI_rready,
    output wire frame_marker
);
    // 双1-SI互联：SI/MI/PS HP均为6-bit ID，两个主口物理隔离，OUT固定走HP2。
    // Lite寄存器（与O3同；TAB/LEAF悬空；fifo_b复用为NODEQ基址）
    // AXI旁带tie-off（M2b proven值；悬空会挂死互联/HP）
    assign M00_AXI_awlock = 1'b0; assign M00_AXI_awcache = 4'b0011;
    assign M00_AXI_awprot = 3'b000; assign M00_AXI_awqos = 4'b0000;
    assign M00_AXI_arlock = 1'b0; assign M00_AXI_arcache = 4'b0011;
    assign M00_AXI_arprot = 3'b000; assign M00_AXI_arqos = 4'b0000;
    assign M01_AXI_awlock = 1'b0; assign M01_AXI_awcache = 4'b0011;
    assign M01_AXI_awprot = 3'b000; assign M01_AXI_awqos = 4'b0000;
    assign M01_AXI_arlock = 1'b0; assign M01_AXI_arcache = 4'b0011;
    assign M01_AXI_arprot = 3'b000; assign M01_AXI_arqos = 4'b0000;
    wire [31:0] r_pbuf_a, r_pbuf_b, r_fifo_b, r_tab_b, r_leaf_b, r_out_b;
    wire [15:0] r_n;
    wire r_start, st_done, st_pack_idle;
    wire [31:0] st_bytecnt;
    wire [5:0] eng_st;
    wire [31:0] dbg_nodes;
    wire [7:0] hp0_err, hp2_err;
    wire pack_idle, pack_valid, pack_wait;
    wire out_idle;
    wire eng_done;
    // O4-debug: 板上hang定位（无ILA，用Lite debug寄存器导出内部状态）
    wire [31:0] nq_prod, nq_cons, nq_unread;
    wire [6:0] nq_prelvl, nq_wrlvl;
    wire nq_ovf, nq_unf, nq_wd;
    wire mux_held, mux_holdb, hp0_wq_ne;
    wire hp0_awfire, hp0_bseen;
    wire [5:0] hp0_wbeats;
    wire hp0_usr_wfire, hp0_wf_load, hp0_wf_valid, hp0_wf_ne;
    wire hp0_ws_ne, hp0_wl_ne, hp0_wivld;
    wire [3:0] hp0_osd_w;
    wire mem_idle, node_done, frame_flush; // 前移：u_lite debug4引用（strict声明顺序）
    reg flush_q; // 前移：同上
    // O4注：u_lite实例后移至文件末（全部wire声明之后），例化顺序不影响综合。
    // （strict xvlog要求先声明后引用，debug口引用了后声明的内部线）

    // 引擎
    wire [15:0] prd_addr, pwr_addr;
    wire [31:0] prd_data, pwr_data;
    wire prd_sel, pwr_sel, prd_re, prd_rdy, prd_wait, pwr_we, pwr_rdy, pwr_wait;
    wire [14:0] nf_raddr, nf_waddr;
    wire [71:0] nf_rdata, nf_wdata;
    wire nf_re, nf_rdy, nf_rwait, nf_we, nfw_rdy, nf_wwait;
    wire occ_vld, occ_rdy;
    wire [7:0] occ_dat;
    wire [7:0] occ_parent;
    wire [2:0] occ_pip;
    wire entropy_valid, entropy_ready, entropy_idle;
    wire entropy_error;
    reg entropy_drained;
    wire [7:0] entropy_data;
    wire [2:0] pwr_child;
    wire pwr_flush, pwr_lvlflush;
    occ_perf_engine u_eng (
        .clk(clk), .rst(rst), .frame_start(r_start), .point_count(r_n),
        .done(eng_done), .dbg_nodes(dbg_nodes),
        .prd_addr(prd_addr), .prd_data(prd_data), .prd_sel(prd_sel),
        .prd_re(prd_re), .prd_ready(prd_rdy), .prd_wait(prd_wait),
        .pwr_addr(pwr_addr), .pwr_data(pwr_data), .pwr_we(pwr_we), .pwr_sel(pwr_sel),
        .pwr_ready(pwr_rdy), .pwr_wait(pwr_wait),
        .nf_raddr(nf_raddr), .nf_rdata(nf_rdata),
        .nf_re(nf_re), .nf_rready(nf_rdy), .nf_rwait(nf_rwait),
        .nf_waddr(nf_waddr), .nf_wdata(nf_wdata), .nf_we(nf_we),
        .nf_wready(nfw_rdy), .nf_wwait(nf_wwait),
        .occ_valid(occ_vld), .occ_ready(occ_rdy), .occ_data(occ_dat),
        .occ_parent(occ_parent), .occ_pip(occ_pip),
        .mem_idle(mem_idle), .node_done(node_done), .frame_flush(frame_flush),
        .pwr_child(pwr_child), .pwr_flush(pwr_flush), .pwr_lvlflush(pwr_lvlflush),
        .debug_state(eng_st)
    );
    assign st_done = eng_done;

    // flush：eng_done置位 → packer+HP2排空 → packer空且HP2空闲清零
    always @(posedge clk) begin
        if (rst || r_start)
            flush_q <= 1'b0;
        else if (eng_done)
            flush_q <= 1'b1;
        else if (entropy_drained && entropy_idle && pack_idle && !pack_valid && out_idle)
            flush_q <= 1'b0;
    end
    // Do not flush the byte packer on the same edge that accepts the last
    // entropy byte: its idle flag still reflects the preceding cycle.
    always @(posedge clk) begin
        if (rst || r_start || !flush_q || !entropy_idle)
            entropy_drained <= 1'b0;
        else
            entropy_drained <= 1'b1;
    end
    assign st_pack_idle = !entropy_error && (!flush_q || entropy_drained) && entropy_idle &&
                          pack_idle && !pack_valid && out_idle;

    occ_gpcc_entropy u_entropy (
        .clk(clk), .rst(rst), .frame_start(r_start),
        .frame_finished(eng_done),
        .in_valid(occ_vld), .in_ready(occ_rdy),
        .in_occ(occ_dat), .in_parent(occ_parent), .in_pip(occ_pip),
        .byte_valid(entropy_valid), .byte_ready(entropy_ready),
        .byte_data(entropy_data), .idle(entropy_idle), .error(entropy_error)
    );

    // 打包器（occ字节→32bit字，复用byte_pack）
    wire [31:0] pack_addr, pack_data, pack_bytecnt;
    wire pack_flush = flush_q && entropy_drained;
    wire out_flush = flush_q && entropy_drained && pack_idle && !pack_valid;
    byte_pack u_pack (
        .clk(clk), .rst(rst), .frame_start(r_start),
        .in_valid(entropy_valid), .in_ready(entropy_ready), .in_data(entropy_data),
        .flush(pack_flush),
        .pack_valid(pack_valid), .pack_wait(pack_wait),
        .pack_addr(pack_addr), .pack_data(pack_data),
        .bytecnt(pack_bytecnt), .idle_empty(pack_idle)
    );
    assign st_bytecnt = pack_bytecnt;

    // ---- HP0: point前端 + node_queue经mux共享burst engine ----
    // point前端 burst口（mux B：rd 2..5/7, wr 6）
    wire        pt_rd_req_valid, pt_rd_req_ready;
    wire [31:0] pt_rd_req_addr;
    wire [3:0]  pt_rd_req_len;
    wire [2:0]  pt_rd_req_id;
    wire        pt_rd_data_valid, pt_rd_data_ready;
    wire [63:0] pt_rd_data;
    wire        pt_rd_data_last;
    wire [2:0]  pt_rd_data_id;
    wire        pt_wr_req_valid, pt_wr_req_ready;
    wire [31:0] pt_wr_req_addr;
    wire [3:0]  pt_wr_req_len;
    wire [2:0]  pt_wr_req_id;
    wire        pt_wr_data_valid, pt_wr_data_ready;
    wire [63:0] pt_wr_data;
    wire        pt_wr_data_last;
    wire        pt_wr_resp_valid, pt_wr_resp_ready;
    wire [2:0]  pt_wr_resp_id;
    wire        pt_wr_resp_ok;
    occ_point_front u_ptfront (
        .clk(clk), .rst(rst), .frame_start(r_start),
        .pbuf_base_a(r_pbuf_a), .pbuf_base_b(r_pbuf_b),
        .prd_addr(prd_addr), .prd_re(prd_re), .prd_ready(prd_rdy), .prd_data(prd_data),
        .prd_sel(prd_sel), .prd_wait(prd_wait),
        .pwr_addr(pwr_addr), .pwr_data(pwr_data), .pwr_we(pwr_we), .pwr_ready(pwr_rdy),
        .pwr_sel(pwr_sel), .pwr_wait(pwr_wait),
        .pwr_child(pwr_child), .pwr_flush(pwr_flush), .pwr_lvlflush(pwr_lvlflush),
        .point_idle(mem_idle),
        .rd_req_valid(pt_rd_req_valid), .rd_req_ready(pt_rd_req_ready),
        .rd_req_addr(pt_rd_req_addr), .rd_req_len(pt_rd_req_len), .rd_req_id(pt_rd_req_id),
        .rd_data_valid(pt_rd_data_valid), .rd_data_ready(pt_rd_data_ready),
        .rd_data(pt_rd_data), .rd_data_last(pt_rd_data_last), .rd_data_id(pt_rd_data_id),
        .wr_req_valid(pt_wr_req_valid), .wr_req_ready(pt_wr_req_ready),
        .wr_req_addr(pt_wr_req_addr), .wr_req_len(pt_wr_req_len), .wr_req_id(pt_wr_req_id),
        .wr_data_valid(pt_wr_data_valid), .wr_data_ready(pt_wr_data_ready),
        .wr_data(pt_wr_data), .wr_data_last(pt_wr_data_last),
        .wr_resp_valid(pt_wr_resp_valid), .wr_resp_ready(pt_wr_resp_ready),
        .wr_resp_id(pt_wr_resp_id), .wr_resp_ok(pt_wr_resp_ok)
    );
    // node_queue（mux A：rd 0/wr 1；ring 1MB=65536 desc @r_fifo_b）
    wire        nq_push_valid, nq_push_ready;
    wire [127:0] nq_push_data;
    wire        nq_pop_valid, nq_pop_ready;
    wire [127:0] nq_pop_data;
    wire        nq_rd_req_valid, nq_rd_req_ready;
    wire [31:0] nq_rd_req_addr;
    wire [3:0]  nq_rd_req_len;
    wire [2:0]  nq_rd_req_id;
    wire        nq_rd_data_valid, nq_rd_data_ready;
    wire [63:0] nq_rd_data;
    wire        nq_rd_data_last;
    wire [2:0]  nq_rd_data_id;
    wire        nq_wr_req_valid, nq_wr_req_ready;
    wire [31:0] nq_wr_req_addr;
    wire [3:0]  nq_wr_req_len;
    wire [2:0]  nq_wr_req_id;
    wire        nq_wr_data_valid, nq_wr_data_ready;
    wire [63:0] nq_wr_data;
    wire        nq_wr_data_last;
    wire        nq_wr_resp_valid, nq_wr_resp_ready;
    wire [2:0]  nq_wr_resp_id;
    wire        nq_wr_resp_ok;
    occ_node_queue u_nodeq (
        .clk(clk), .rst(rst), .frame_start(r_start),
        .nodeq_base(r_fifo_b),
        .push_valid(nq_push_valid), .push_ready(nq_push_ready), .push_data(nq_push_data),
        .pop_valid(nq_pop_valid), .pop_ready(nq_pop_ready), .pop_data(nq_pop_data),
        .frame_flush(frame_flush), .flush_done(node_done),
        .err_overflow(nq_ovf), .err_underflow(nq_unf),
        .dbg_ddr_unread(nq_unread), .dbg_pref_lvl(nq_prelvl), .dbg_wr_lvl(nq_wrlvl),
        .dbg_prod(nq_prod), .dbg_cons(nq_cons), .dbg_wd_act(nq_wd),
        .rd_req_valid(nq_rd_req_valid), .rd_req_ready(nq_rd_req_ready),
        .rd_req_addr(nq_rd_req_addr), .rd_req_len(nq_rd_req_len), .rd_req_id(nq_rd_req_id),
        .rd_data_valid(nq_rd_data_valid), .rd_data_ready(nq_rd_data_ready),
        .rd_data(nq_rd_data), .rd_data_last(nq_rd_data_last), .rd_data_id(nq_rd_data_id),
        .wr_req_valid(nq_wr_req_valid), .wr_req_ready(nq_wr_req_ready),
        .wr_req_addr(nq_wr_req_addr), .wr_req_len(nq_wr_req_len), .wr_req_id(nq_wr_req_id),
        .wr_data_valid(nq_wr_data_valid), .wr_data_ready(nq_wr_data_ready),
        .wr_data(nq_wr_data), .wr_data_last(nq_wr_data_last),
        .wr_resp_valid(nq_wr_resp_valid), .wr_resp_ready(nq_wr_resp_ready),
        .wr_resp_id(nq_wr_resp_id), .wr_resp_ok(nq_wr_resp_ok)
    );
    occ_nf_adapter u_nfadapt (
        .nf_raddr(nf_raddr), .nf_rdata(nf_rdata), .nf_re(nf_re),
        .nf_rready(nf_rdy), .nf_rwait(nf_rwait),
        .nf_waddr(nf_waddr), .nf_wdata(nf_wdata), .nf_we(nf_we),
        .nf_wready(nfw_rdy), .nf_wwait(nf_wwait),
        .push_valid(nq_push_valid), .push_ready(nq_push_ready), .push_data(nq_push_data),
        .pop_valid(nq_pop_valid), .pop_ready(nq_pop_ready), .pop_data(nq_pop_data)
    );
    // mux + HP0 burst engine
    wire        e0_rd_req_valid, e0_rd_req_ready;
    wire [31:0] e0_rd_req_addr;
    wire [3:0]  e0_rd_req_len;
    wire [2:0]  e0_rd_req_id;
    wire        e0_rd_data_valid, e0_rd_data_ready;
    wire [63:0] e0_rd_data;
    wire        e0_rd_data_last;
    wire [2:0]  e0_rd_data_id;
    wire        e0_wr_req_valid, e0_wr_req_ready;
    wire [31:0] e0_wr_req_addr;
    wire [3:0]  e0_wr_req_len;
    wire [2:0]  e0_wr_req_id;
    wire        e0_wr_data_valid, e0_wr_data_ready;
    wire [63:0] e0_wr_data;
    wire        e0_wr_data_last;
    wire        e0_wr_resp_valid, e0_wr_resp_ready;
    wire [2:0]  e0_wr_resp_id;
    wire        e0_wr_resp_ok;
    burst_mux2 u_mux (
        .clk(clk), .rst(rst),
        .a_rd_req_valid(nq_rd_req_valid), .a_rd_req_ready(nq_rd_req_ready),
        .a_rd_req_addr(nq_rd_req_addr), .a_rd_req_len(nq_rd_req_len), .a_rd_req_id(nq_rd_req_id),
        .a_rd_data_valid(nq_rd_data_valid), .a_rd_data_ready(nq_rd_data_ready),
        .a_rd_data(nq_rd_data), .a_rd_data_last(nq_rd_data_last), .a_rd_data_id(nq_rd_data_id),
        .a_wr_req_valid(nq_wr_req_valid), .a_wr_req_ready(nq_wr_req_ready),
        .a_wr_req_addr(nq_wr_req_addr), .a_wr_req_len(nq_wr_req_len), .a_wr_req_id(nq_wr_req_id),
        .a_wr_data_valid(nq_wr_data_valid), .a_wr_data_ready(nq_wr_data_ready),
        .a_wr_data(nq_wr_data), .a_wr_data_last(nq_wr_data_last),
        .a_wr_resp_valid(nq_wr_resp_valid), .a_wr_resp_ready(nq_wr_resp_ready),
        .a_wr_resp_id(nq_wr_resp_id), .a_wr_resp_ok(nq_wr_resp_ok),
        .b_rd_req_valid(pt_rd_req_valid), .b_rd_req_ready(pt_rd_req_ready),
        .b_rd_req_addr(pt_rd_req_addr), .b_rd_req_len(pt_rd_req_len), .b_rd_req_id(pt_rd_req_id),
        .b_rd_data_valid(pt_rd_data_valid), .b_rd_data_ready(pt_rd_data_ready),
        .b_rd_data(pt_rd_data), .b_rd_data_last(pt_rd_data_last), .b_rd_data_id(pt_rd_data_id),
        .b_wr_req_valid(pt_wr_req_valid), .b_wr_req_ready(pt_wr_req_ready),
        .b_wr_req_addr(pt_wr_req_addr), .b_wr_req_len(pt_wr_req_len), .b_wr_req_id(pt_wr_req_id),
        .b_wr_data_valid(pt_wr_data_valid), .b_wr_data_ready(pt_wr_data_ready),
        .b_wr_data(pt_wr_data), .b_wr_data_last(pt_wr_data_last),
        .b_wr_resp_valid(pt_wr_resp_valid), .b_wr_resp_ready(pt_wr_resp_ready),
        .b_wr_resp_id(pt_wr_resp_id), .b_wr_resp_ok(pt_wr_resp_ok),
        .e_rd_req_valid(e0_rd_req_valid), .e_rd_req_ready(e0_rd_req_ready),
        .e_rd_req_addr(e0_rd_req_addr), .e_rd_req_len(e0_rd_req_len), .e_rd_req_id(e0_rd_req_id),
        .e_rd_data_valid(e0_rd_data_valid), .e_rd_data_ready(e0_rd_data_ready),
        .e_rd_data(e0_rd_data), .e_rd_data_last(e0_rd_data_last), .e_rd_data_id(e0_rd_data_id),
        .e_wr_req_valid(e0_wr_req_valid), .e_wr_req_ready(e0_wr_req_ready),
        .e_wr_req_addr(e0_wr_req_addr), .e_wr_req_len(e0_wr_req_len), .e_wr_req_id(e0_wr_req_id),
        .e_wr_data_valid(e0_wr_data_valid), .e_wr_data_ready(e0_wr_data_ready),
        .e_wr_data(e0_wr_data), .e_wr_data_last(e0_wr_data_last),
        .e_wr_resp_valid(e0_wr_resp_valid), .e_wr_resp_ready(e0_wr_resp_ready),
        .e_wr_resp_id(e0_wr_resp_id), .e_wr_resp_ok(e0_wr_resp_ok),
        .dbg_wr_held(mux_held), .dbg_wr_hold_b(mux_holdb)
    );
    occ_burst_engine #(.AXI_ID(0)) u_hp0 (
        .clk(clk), .rst(rst),
        .rd_req_valid(e0_rd_req_valid), .rd_req_ready(e0_rd_req_ready),
        .rd_req_addr(e0_rd_req_addr), .rd_req_len(e0_rd_req_len), .rd_req_id(e0_rd_req_id),
        .rd_data_valid(e0_rd_data_valid), .rd_data_ready(e0_rd_data_ready),
        .rd_data(e0_rd_data), .rd_data_last(e0_rd_data_last), .rd_data_id(e0_rd_data_id),
        .wr_req_valid(e0_wr_req_valid), .wr_req_ready(e0_wr_req_ready),
        .wr_req_addr(e0_wr_req_addr), .wr_req_len(e0_wr_req_len), .wr_req_id(e0_wr_req_id),
        .wr_data_valid(e0_wr_data_valid), .wr_data_ready(e0_wr_data_ready),
        .wr_data(e0_wr_data), .wr_data_last(e0_wr_data_last),
        .wr_resp_valid(e0_wr_resp_valid), .wr_resp_ready(e0_wr_resp_ready),
        .wr_resp_id(e0_wr_resp_id), .wr_resp_ok(e0_wr_resp_ok),
        .err_flags(hp0_err),
        .dbg_osd_r(), .dbg_osd_w(hp0_osd_w), .dbg_wq_ne(hp0_wq_ne), .dbg_rq_ne(),
        .dbg_aw_fire(hp0_awfire), .dbg_wbeats(hp0_wbeats), .dbg_b_seen(hp0_bseen),
        .dbg_usr_w_fire(hp0_usr_wfire), .dbg_wf_load(hp0_wf_load),
        .dbg_wf_valid(hp0_wf_valid), .dbg_wf_ne(hp0_wf_ne),
        .dbg_ws_ne(hp0_ws_ne), .dbg_wl_ne(hp0_wl_ne), .dbg_wi_vld(hp0_wivld),
        .m_awid(M00_AXI_awid),
        .m_awaddr(M00_AXI_awaddr), .m_awlen(M00_AXI_awlen), .m_awsize(M00_AXI_awsize),
        .m_awburst(M00_AXI_awburst),
        .m_awvalid(M00_AXI_awvalid), .m_awready(M00_AXI_awready),
        .m_wdata(M00_AXI_wdata), .m_wstrb(M00_AXI_wstrb), .m_wlast(M00_AXI_wlast),
        .m_wvalid(M00_AXI_wvalid), .m_wready(M00_AXI_wready),
        .m_bid(M00_AXI_bid), .m_bresp(M00_AXI_bresp), .m_bvalid(M00_AXI_bvalid),
        .m_bready(M00_AXI_bready),
        .m_arid(M00_AXI_arid),
        .m_araddr(M00_AXI_araddr), .m_arlen(M00_AXI_arlen), .m_arsize(M00_AXI_arsize),
        .m_arburst(M00_AXI_arburst),
        .m_arvalid(M00_AXI_arvalid), .m_arready(M00_AXI_arready),
        .m_rid(M00_AXI_rid), .m_rdata(M00_AXI_rdata), .m_rresp(M00_AXI_rresp),
        .m_rlast(M00_AXI_rlast), .m_rvalid(M00_AXI_rvalid), .m_rready(M00_AXI_rready)
    );
    // ---- HP2: OUT burst写 ----
    wire        o2_wr_req_valid, o2_wr_req_ready;
    wire [31:0] o2_wr_req_addr;
    wire [3:0]  o2_wr_req_len;
    wire        o2_wr_data_valid, o2_wr_data_ready;
    wire [63:0] o2_wr_data;
    wire        o2_wr_data_last;
    wire        o2_wr_resp_valid, o2_wr_resp_ready;
    wire [2:0]  o2_wr_resp_id;
    wire        o2_wr_resp_ok;
    occ_out_hp2 u_outhp2 (
        .clk(clk), .rst(rst), .frame_start(r_start), .out_base(r_out_b),
        .pack_valid(pack_valid), .pack_wait(pack_wait), .pack_data(pack_data),
        .flush(out_flush), .out_idle(out_idle),
        .wr_req_valid(o2_wr_req_valid), .wr_req_ready(o2_wr_req_ready),
        .wr_req_addr(o2_wr_req_addr), .wr_req_len(o2_wr_req_len),
        .wr_data_valid(o2_wr_data_valid), .wr_data_ready(o2_wr_data_ready),
        .wr_data(o2_wr_data), .wr_data_last(o2_wr_data_last),
        .wr_resp_valid(o2_wr_resp_valid), .wr_resp_ready(o2_wr_resp_ready),
        .wr_resp_id(o2_wr_resp_id), .wr_resp_ok(o2_wr_resp_ok)
    );
    occ_burst_engine #(.AXI_ID(0)) u_hp2 (
        .clk(clk), .rst(rst),
        .rd_req_valid(1'b0), .rd_req_ready(),
        .rd_req_addr(32'd0), .rd_req_len(4'd0), .rd_req_id(3'd0),
        .rd_data_valid(), .rd_data_ready(1'b1),
        .rd_data(), .rd_data_last(), .rd_data_id(),
        .wr_req_valid(o2_wr_req_valid), .wr_req_ready(o2_wr_req_ready),
        .wr_req_addr(o2_wr_req_addr), .wr_req_len(o2_wr_req_len), .wr_req_id(3'd1),
        .wr_data_valid(o2_wr_data_valid), .wr_data_ready(o2_wr_data_ready),
        .wr_data(o2_wr_data), .wr_data_last(o2_wr_data_last),
        .wr_resp_valid(o2_wr_resp_valid), .wr_resp_ready(o2_wr_resp_ready),
        .wr_resp_id(o2_wr_resp_id), .wr_resp_ok(o2_wr_resp_ok),
        .err_flags(hp2_err),
        .dbg_osd_r(), .dbg_osd_w(),
        .m_awid(M01_AXI_awid),
        .m_awaddr(M01_AXI_awaddr), .m_awlen(M01_AXI_awlen), .m_awsize(M01_AXI_awsize),
        .m_awburst(M01_AXI_awburst),
        .m_awvalid(M01_AXI_awvalid), .m_awready(M01_AXI_awready),
        .m_wdata(M01_AXI_wdata), .m_wstrb(M01_AXI_wstrb), .m_wlast(M01_AXI_wlast),
        .m_wvalid(M01_AXI_wvalid), .m_wready(M01_AXI_wready),
        .m_bid(M01_AXI_bid), .m_bresp(M01_AXI_bresp), .m_bvalid(M01_AXI_bvalid),
        .m_bready(M01_AXI_bready),
        .m_arid(M01_AXI_arid),
        .m_araddr(M01_AXI_araddr), .m_arlen(M01_AXI_arlen), .m_arsize(M01_AXI_arsize),
        .m_arburst(M01_AXI_arburst),
        .m_arvalid(M01_AXI_arvalid), .m_arready(M01_AXI_arready),
        .m_rid(M01_AXI_rid), .m_rdata(M01_AXI_rdata), .m_rresp(M01_AXI_rresp),
        .m_rlast(M01_AXI_rlast), .m_rvalid(M01_AXI_rvalid), .m_rready(M01_AXI_rready)
    );
    axi_lite_regs #(.CLOCK_HZ(CLOCK_HZ)) u_lite (
        .clk(clk), .rst(rst),
        .s_awaddr(S_AXI_awaddr), .s_awvalid(S_AXI_awvalid), .s_awready(S_AXI_awready),
        .s_wdata(S_AXI_wdata), .s_wstrb(S_AXI_wstrb), .s_wvalid(S_AXI_wvalid), .s_wready(S_AXI_wready),
        .s_bresp(S_AXI_bresp), .s_bvalid(S_AXI_bvalid), .s_bready(S_AXI_bready),
        .s_araddr(S_AXI_araddr), .s_arvalid(S_AXI_arvalid), .s_arready(S_AXI_arready),
        .s_rdata(S_AXI_rdata), .s_rresp(S_AXI_rresp), .s_rvalid(S_AXI_rvalid), .s_rready(S_AXI_rready),
        .r_pbuf_a(r_pbuf_a), .r_pbuf_b(r_pbuf_b), .r_fifo_b(r_fifo_b),
        .r_tab_b(r_tab_b), .r_leaf_b(r_leaf_b), .r_out_b(r_out_b),
        .r_n(r_n), .r_start(r_start), .frame_marker(frame_marker),
        .st_done(st_done), .st_pack_idle(st_pack_idle), .st_bytecnt(st_bytecnt),
        .debug0(dbg_nodes), .debug1({26'd0, eng_st}),
        .debug2({nq_prod[15:0], nq_cons[15:0]}),
        // O4-debug握手链v4：wr_req/drain/eng收/mux锁/HP0-AW/W/B电平/AW历史/W拍数/B历史/错误
        // （最终三分法：aw_fire=0→engine没发AW；发而wbeats=0→W没走；有拍无B→HP吞B）
        .debug3({12'd0, nq_wr_req_valid, nq_wd, hp0_wq_ne, mux_held,
                 M00_AXI_awvalid, M00_AXI_awready, M00_AXI_wvalid,
                 M00_AXI_wready, M00_AXI_bvalid, hp0_awfire, hp0_bseen,
                 (nq_ovf | nq_unf), hp0_wbeats, nq_wrlvl[1:0]}),
        // debug4首写全链快照：19:12=HP0内部，11:7=用户/仲裁当前电平，6:0原状态。
        .debug4({12'd0, hp0_wivld, hp0_wl_ne, (|hp0_osd_w), hp0_ws_ne,
                 hp0_wf_ne, hp0_wf_valid, hp0_wf_load, hp0_usr_wfire,
                 e0_wr_data_ready, e0_wr_data_valid,
                 nq_wr_data_ready, nq_wr_data_valid, mux_holdb,
                 node_done, mem_idle, flush_q, pack_valid, pack_idle, eng_done, r_start}),
        // debug5[16] = context/Schro path error; low 16 bits retain HP flags.
        .debug5({15'd0, entropy_error, hp0_err, hp2_err})
    );
endmodule


