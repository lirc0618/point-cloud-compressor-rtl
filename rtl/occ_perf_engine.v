// occ_perf_engine: O4 burst版（O2 octree_only_engine.v的fork，老文件不动）。
// O5 pipelines count/scatter; O6 enumerates occupied children in ascending order.
// O7 overlaps occupancy-byte output with scatter and waits only on real backpressure.
// O8 retires a node and initializes count directly on the node-read handshake.
// Occupancy bytes and BFS order are preserved; cycle timing differs from O2.
// 对标：tmc3/geometry_octree_encoder.cpp encodeGeometryOctree主循环（FIFO BFS），
//   counting-sort分区语义与老引擎逐拍一致；熵编码（OBUF/ctxbit/Schro）全部不含。
// 法定子集：planar=0,idcm=0,angular=0,qtbt=0,boundary=0,bitwise=1,unique=1。
// 数据流：外部点缓冲ping-pong（TB-SRAM/DDR）+ 外部节点FIFO。
//   点字={2'b0,x[9:0],y[9:0],z[9:0]}（Q10P预量化坐标，
//   SD/DDR每点64位，高34位必须为0；PL只做八叉树划分，不再量化）；
//   子序号按TMC13 countingSort语义取位：child={x[k],y[k],z[k]}，k=9-depth。
//   exact-dedup由loader保证（对标mergeDuplicatedPoints=1；unique_flag下无叶计数）。
// 输出：每访问一节点按BFS顺序输出1B occ（{bit7..bit0}=child7..0非空），
//   与 golden/occ30/*.occ.bin 逐字节一致（见 docs/occ_spec.md）。
// 握手：occ_valid&&occ_ready标准语义（valid保持到握手，不用"等ready拉低"）。
// 注意：本版单帧单复位（frame_start脉冲；跨帧需重配）。
module occ_perf_engine #(
    parameter ROOT_LOG2 = 10,          // 根边长log2（1024），共10层depth=0..9
    parameter FIFO_DEPTH = 32768       // 节点FIFO深（f00最宽32066）
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        frame_start,     // 脉冲：开始一帧
    input  wire [15:0] point_count,     // 本帧点数N（去重后）
    output reg         done,            // 完成脉冲
    output reg [31:0]  dbg_nodes,       // 已编码节点数（调测）
    // 点缓冲读口（TB侧2块SRAM，组合读；prd_sel选择）
    output wire [15:0] prd_addr,
    input  wire [31:0] prd_data,
    output wire        prd_sel,         // 0=bufA 1=bufB（读）
    output reg         prd_re,          // 读有效（保持到prd_ready）
    input  wire        prd_ready,
    input  wire        prd_wait,
    // 点缓冲写口
    output reg  [15:0] pwr_addr,
    output reg  [31:0] pwr_data,
    output reg         pwr_we,          // 写有效（保持到pwr_ready）
    output reg         pwr_sel,         // 写目标buf
    input  wire        pwr_ready,
    input  wire        pwr_wait,
    // 节点FIFO口（描述符{2'b0,px,py,pz,start,end,sib}72b，与老引擎同格式）
    output reg  [14:0] nf_raddr,
    input  wire [71:0] nf_rdata,
    output reg         nf_re,           // 读有效（保持到nf_rready）
    input  wire        nf_rready,
    input  wire        nf_rwait,
    output reg  [14:0] nf_waddr,
    output reg  [71:0] nf_wdata,
    output reg         nf_we,           // 写有效（保持到nf_wready）
    input  wire        nf_wready,
    input  wire        nf_wwait,
    // occ字节流（标准valid&&ready）
    output reg         occ_valid,
    input  wire        occ_ready,
    output reg  [7:0]  occ_data,
    output reg  [7:0]  occ_parent,
    output reg  [2:0]  occ_pip,     // 本节点在父节点的子序号，供 sibling context 使用
    // ---- O4 burst协同（零等待下恒定，行为与O2全同） ----
    input  wire        mem_idle,      // point前端排空（写FIFO空/无在飞/RMW毕）
    input  wire        node_done,     // node_queue flush_done（帧尾DDR排空）
    output reg         frame_flush,   // 电平：S_FLUSH/S_DONE期间保持到node_done
    output reg  [2:0]  pwr_child,     // O5输出流水项child（写合并路由）
    output reg         pwr_flush,     // 单拍脉冲：节点散布尾（前端排偶留奇）
    output reg         pwr_lvlflush,  // 电平：S_POP层切换等待mem_idle期间
    output wire [5:0]  debug_state
);
    // ---------- 状态 ----------
    localparam [5:0]
        S_IDLE    = 0,
        S_POP     = 1,
        S_POP_ISS = 2,
        S_POP_W   = 27,
        S_CNT_ISS = 3,
        S_CNT_USE = 28,
        S_PREFIX  = 4,
        S_SCT_RISS = 5,
        S_SCT_RW   = 29,
        S_SCT_WISS = 30,
        S_SCT_WC   = 31,
        S_CODE    = 6,
        S_EMIT    = 7,   // occ呈现：保持到occ_valid&&occ_ready
        S_PUSH_ISS = 22,
        S_PUSH_C   = 32,
        S_ROOT_W   = 34,
        S_FLUSH   = 23,  // 无Schro可刷：直接收尾
        S_DONE    = 26;
    // 注：直连SRAM口统一valid/ready+wait：re/we保持到ready锁存，撤销后等!wait。
    reg [5:0] st;
    assign debug_state = st;

    // 节点锁存
    reg [9:0] n_px, n_py, n_pz;
    reg [15:0] n_start, n_end;
    reg [7:0] n_sib;
    // FIFO管理
    reg [14:0] f_rd, f_wr;
    reg [15:0] f_cnt;
    // 层管理
    reg [15:0] lvl_remain, lvl_next;
    reg [3:0] depth;
    reg read_buf;
    reg [15:0] lvl_wbase;
    // 分区
    reg [15:0] scan_idx;
    reg [15:0] buckets [0:7];
    reg [15:0] base [0:7];
    reg [15:0] cursor [0:7];
    reg [7:0] occ;
    wire [7:0] bucket_occ = {|buckets[7], |buckets[6], |buckets[5], |buckets[4],
                             |buckets[3], |buckets[2], |buckets[1], |buckets[0]};
    reg [7:0] push_mask; // children not yet loaded into the registered output slot
    wire [2:0] push_i = push_mask[0] ? 3'd0 : push_mask[1] ? 3'd1 :
                        push_mask[2] ? 3'd2 : push_mask[3] ? 3'd3 :
                        push_mask[4] ? 3'd4 : push_mask[5] ? 3'd5 :
                        push_mask[6] ? 3'd6 : 3'd7;
    // O5时序：count改为显式8路寄存器使能。旧版用动态下标读改写并拆成
    // ISS/USE两拍；显式case没有数组读MUX，保持每个bucket为独立+1反馈，
    // cache-hit时可每拍接收一点；关键路径须由每版布局布线结果确认。
    reg [15:0] N;
    reg        sct_last; // O5：当前pwr_*流水项是否为节点最后一点
    integer m;
    // 子序号={x[k],y[k],z[k]}，k=9-depth（对标countingSort lambda按轴掩码取位）
    wire [3:0] bit_k = 4'd9 - depth;
    wire [9:0] q10_x = prd_data[29:20];
    wire [9:0] q10_y = prd_data[19:10];
    wire [9:0] q10_z = prd_data[9:0];
    wire [2:0] scan_child = {q10_x[bit_k], q10_y[bit_k], q10_z[bit_k]};
    wire [31:0] q10_canonical = {2'b00, q10_x, q10_y, q10_z};

    // O4：读地址/选择组合驱动（寄存器滞后一拍会错读邻点/旧buf；O2靠两态掩盖）
    assign prd_addr = ((st == S_CNT_ISS) || (st == S_SCT_RISS)) ? scan_idx : 16'd0;
    assign prd_sel = read_buf;

    always @(posedge clk) begin
        if (rst) begin
            st <= S_IDLE; done <= 1'b0; dbg_nodes <= 32'd0;
            occ_valid <= 1'b0; occ_data <= 8'd0; occ_parent <= 8'd0; occ_pip <= 3'd0;
            prd_re <= 1'b0;
            pwr_addr <= 16'd0; pwr_data <= 32'd0; pwr_we <= 1'b0; pwr_sel <= 1'b1;
            nf_raddr <= 15'd0; nf_re <= 1'b0;
            nf_waddr <= 15'd0; nf_wdata <= 72'd0; nf_we <= 1'b0;
            f_rd <= 15'd0; f_wr <= 15'd0; f_cnt <= 16'd0;
            lvl_remain <= 16'd0; lvl_next <= 16'd0; depth <= 4'd0;
            read_buf <= 1'b0; lvl_wbase <= 16'd0; N <= 16'd0;
            n_px <= 10'd0; n_py <= 10'd0; n_pz <= 10'd0;
            n_start <= 16'd0; n_end <= 16'd0; n_sib <= 8'd0;
            occ <= 8'd0; push_mask <= 8'd0; scan_idx <= 16'd0;
            frame_flush <= 1'b0; pwr_child <= 3'd0; pwr_lvlflush <= 1'b0;
            sct_last <= 1'b0;
            for (m = 0; m < 8; m = m + 1) begin
                buckets[m] <= 16'd0; base[m] <= 16'd0; cursor[m] <= 16'd0;
            end
        end else begin
            done <= 1'b0;
            pwr_we <= 1'b0; nf_we <= 1'b0; prd_re <= 1'b0; nf_re <= 1'b0;
            pwr_flush <= 1'b0; // 单拍脉冲默认撤销
            // O7：occupancy字节在scatter期间独立握手。若下游背压，
            // valid/data保持不变，节点尾再进入S_EMIT等待。
            if (occ_valid && occ_ready)
                occ_valid <= 1'b0;
            case (st)
            S_IDLE: begin
                // O4门：上一帧barrier已排空point；node_done保证node DDR静默。
                // 零等待TB下两者恒1，行为与O2全同。
                if (frame_start && mem_idle && node_done) begin
                    // 新帧必须等价于上电复位态（老引擎f01 stale FIFO教训）。
                    N <= point_count;
                    occ_valid <= 1'b0; occ_data <= 8'd0; occ_parent <= 8'd0; occ_pip <= 3'd0;
                    prd_re <= 1'b0;
                    pwr_addr <= 16'd0; pwr_data <= 32'd0; pwr_we <= 1'b0; pwr_sel <= 1'b1;
                    nf_raddr <= 15'd0; nf_re <= 1'b0;
                    nf_waddr <= 15'd0;
                    nf_wdata <= {2'd0, 10'd0, 10'd0, 10'd0, 16'd0, point_count, 8'd0};
                    // O4：we只在S_ROOT_W置位（IDLE置位会导致双push；
                    // SRAM覆盖写无感，node_queue计数则多一幻影节点）。
                    nf_we <= 1'b0;
                    f_rd <= 15'd0; f_wr <= 15'd1; f_cnt <= 16'd1;
                    lvl_remain <= 16'd1; lvl_next <= 16'd0;
                    depth <= 4'd0; read_buf <= 1'b0; lvl_wbase <= 16'd0;
                    n_px <= 10'd0; n_py <= 10'd0; n_pz <= 10'd0;
                    n_start <= 16'd0; n_end <= 16'd0; n_sib <= 8'd0;
            occ <= 8'd0; push_mask <= 8'd0; scan_idx <= 16'd0;
            sct_last <= 1'b0;
                    for (m = 0; m < 8; m = m + 1) begin
                        buckets[m] <= 16'd0; base[m] <= 16'd0; cursor[m] <= 16'd0;
                    end
                    dbg_nodes <= 32'd0;
                    st <= S_ROOT_W;
                end
            end
            S_ROOT_W: begin // Root uses the same valid/ready contract as children.
                nf_we <= 1'b1;
                if (nf_we && nf_wready) begin
                    nf_we <= 1'b0;
                    st <= S_POP;
                end
            end
            S_POP: begin
                if (f_cnt == 16'd0) begin
                    st <= S_FLUSH;
                end else if (lvl_remain == 16'd0) begin
                    // O4层barrier：读buf即将换边，等point写排空再换。
                    // 零等待下mem_idle恒1，单拍行为与O2全同。
                    pwr_lvlflush <= 1'b1;
                    if (mem_idle) begin
                        pwr_lvlflush <= 1'b0;
                        lvl_remain <= lvl_next; lvl_next <= 16'd0;
                        read_buf <= ~read_buf; pwr_sel <= read_buf;
                        depth <= depth + 4'd1;
                        lvl_wbase <= 16'd0;
                    end
                end else begin
                    nf_raddr <= f_rd;
                    nf_re <= 1'b1;
                    st <= S_POP_ISS;
                end
            end
            S_POP_ISS: begin // 节点读：ready同拍锁存；接受拍不重申re（O4：
                // node pop是destructive，W周期re若仍为1会多弹走一个描述符）
                nf_raddr <= f_rd;
                if (nf_rready) begin
                    n_px <= nf_rdata[69:60]; n_py <= nf_rdata[59:50]; n_pz <= nf_rdata[49:40];
                    n_start <= nf_rdata[39:24]; n_end <= nf_rdata[23:8]; n_sib <= nf_rdata[7:0];
                    // O8：直接使用本拍nf_rdata；不能读刚由NBA锁存的n_start。
                    scan_idx <= nf_rdata[39:24];
                    for (m = 0; m < 8; m = m + 1) buckets[m] <= 16'd0;
                    f_rd <= f_rd + 15'd1; f_cnt <= f_cnt - 16'd1;
                    lvl_remain <= lvl_remain - 16'd1;
                    st <= S_CNT_ISS;
                end else begin
                    nf_re <= 1'b1;
                end
            end
            S_POP_W: st <= S_CNT_ISS; // reserved debug encoding; no normal entry in O8
            S_CNT_ISS: begin // O5计数：显式bank使能，cache hit时一拍一点
                prd_re <= 1'b0; // 默认撤销；等待时才置位（下）
                if (prd_ready) begin
                    // 不使用 buckets[scan_child] 动态读改写；综合为8个独立
                    // CE加法器，避免O4中导致时序违例的8选1反馈MUX。
                    case (scan_child)
                        3'd0: buckets[0] <= buckets[0] + 16'd1;
                        3'd1: buckets[1] <= buckets[1] + 16'd1;
                        3'd2: buckets[2] <= buckets[2] + 16'd1;
                        3'd3: buckets[3] <= buckets[3] + 16'd1;
                        3'd4: buckets[4] <= buckets[4] + 16'd1;
                        3'd5: buckets[5] <= buckets[5] + 16'd1;
                        3'd6: buckets[6] <= buckets[6] + 16'd1;
                        default: buckets[7] <= buckets[7] + 16'd1;
                    endcase
                    scan_idx <= scan_idx + 16'd1;
                    if (scan_idx + 16'd1 == n_end)
                        st <= S_PREFIX;
                end else begin
                    prd_re <= 1'b1;
                end
            end
            // 保留状态编号，便于旧ILA/debug_state脚本兼容；O5不再进入此态。
            S_CNT_USE: st <= S_CNT_ISS;
            S_PREFIX: begin
                base[0] <= lvl_wbase;
                base[1] <= lvl_wbase + buckets[0];
                base[2] <= lvl_wbase + buckets[0] + buckets[1];
                base[3] <= lvl_wbase + buckets[0] + buckets[1] + buckets[2];
                base[4] <= lvl_wbase + buckets[0] + buckets[1] + buckets[2] + buckets[3];
                base[5] <= lvl_wbase + buckets[0] + buckets[1] + buckets[2] + buckets[3] + buckets[4];
                base[6] <= lvl_wbase + buckets[0] + buckets[1] + buckets[2] + buckets[3] + buckets[4] + buckets[5];
                base[7] <= lvl_wbase + buckets[0] + buckets[1] + buckets[2] + buckets[3] + buckets[4] + buckets[5] + buckets[6];
                for (m = 0; m < 8; m = m + 1) cursor[m] <= 16'd0;
                occ <= bucket_occ;
                occ_data <= bucket_occ;
                occ_parent <= n_sib;
                occ_pip <= {n_px[0], n_py[0], n_pz[0]};
                push_mask <= (depth == 4'd9) ? 8'd0 : bucket_occ;
                occ_valid <= 1'b1;
                dbg_nodes <= dbg_nodes + 32'd1;
`ifdef OCC_TRACE
                $display("%0t PERF_NODE d=%0d occ=%h start=%0d end=%0d",
                         $time, depth, bucket_occ, n_start, n_end);
`endif
                scan_idx <= n_start;
                sct_last <= 1'b0;
                st <= S_SCT_RISS;
            end
            S_SCT_RISS: begin // O5散布：单项skid，旧写接受与下一点读可同拍
                // pwr_*本身就是输出流水寄存器。写端背压时保持全部字段；
                // 空闲或本拍接受旧项时，才允许读前端提供下一点。
                if (pwr_we && !pwr_ready)
                    pwr_we <= 1'b1;

                if (pwr_we && pwr_ready) begin
`ifdef OCC_TRACE
                    $display("%0t PERF_WR addr=%0d data=%h ch=%0d d=%0d",
                             $time, pwr_addr, pwr_data, pwr_child, depth);
`endif
                    cursor[pwr_child] <= cursor[pwr_child] + 16'd1;
                    if (sct_last) begin
                        pwr_we <= 1'b0;
                        lvl_wbase <= lvl_wbase + (n_end - n_start);
                        pwr_flush <= 1'b1;
                        // occupancy通常已被scatter延迟完全隐藏；只有输出端
                        // 仍在背压时才进入等待态。
                        if (!occ_valid || occ_ready)
                            st <= (push_mask == 8'd0) ? S_POP : S_PUSH_ISS;
                        else
                            st <= S_EMIT;
                    end
                end

                // 最后一项正在提交时禁止越过节点边界预读。否则，输出槽为空
                // 或旧项本拍被接受即可装入新项，实现稳态1 point/cycle。
                if (!(pwr_we && pwr_ready && sct_last) &&
                    (!pwr_we || pwr_ready)) begin
                    if (prd_ready) begin
`ifdef OCC_TRACE
                        $display("%0t PERF_RD addr=%0d data=%h d=%0d", $time, scan_idx, prd_data, depth);
`endif
                        // 清零Q10P保留位，所有散布层保持规范的30-bit点字。
                        pwr_data <= q10_canonical;
                        pwr_child <= scan_child;
                        // 同拍旧写与新点落入同一child时，cursor的NBA尚未
                        // 可见，显式旁路+1，保证地址连续且不覆盖。
                        pwr_addr <= base[scan_child] + cursor[scan_child] +
                                    ((pwr_we && pwr_ready &&
                                      (pwr_child == scan_child)) ? 16'd1 : 16'd0);
                        sct_last <= (scan_idx + 16'd1 == n_end);
                        pwr_we <= 1'b1;
                        scan_idx <= scan_idx + 16'd1;
                    end else begin
                        prd_re <= 1'b1;
                    end
                end
            end
            // 保留旧状态编号供ILA脚本兼容；O5正常路径不再进入。
            S_SCT_WISS: st <= S_SCT_RISS;
            S_SCT_WC:   st <= S_SCT_RISS;
            S_CODE: st <= S_EMIT; // reserved debug encoding; no normal entry in O7
            S_EMIT: begin // O7：仅处理scatter未能隐藏的真实输出背压
                if (!occ_valid || occ_ready) begin
                    occ_valid <= 1'b0;
                    st <= (push_mask == 8'd0) ? S_POP : S_PUSH_ISS;
                end
            end
            S_PUSH_ISS: begin
                // Registered valid/ready slot: retire only on a real handshake.
                // A new descriptor can replace the accepted one on the same edge.
                if (nf_we && !nf_wready)
                    nf_we <= 1'b1;
                if (nf_we && nf_wready) begin
                    f_wr <= f_wr + 15'd1;
                    f_cnt <= f_cnt + 16'd1;
                    lvl_next <= lvl_next + 16'd1;
                end
                if (!nf_we || nf_wready) begin
                  if (push_mask != 8'd0) begin
                    nf_waddr <= f_wr + ((nf_we && nf_wready) ? 15'd1 : 15'd0);
                    nf_wdata <= {2'd0,
                        ((n_px << 1) | {9'd0, push_i[2]}),
                        ((n_py << 1) | {9'd0, push_i[1]}),
                        ((n_pz << 1) | {9'd0, push_i[0]}),
                        base[push_i], base[push_i] + buckets[push_i], occ};
                    nf_we <= 1'b1;
                    push_mask <= push_mask & (push_mask - 8'd1);
                  end else begin
                    nf_we <= 1'b0;
                    st <= S_POP;
                  end
                end
            end
            S_PUSH_C: st <= S_PUSH_ISS; // reserved debug encoding; no normal entry
            S_FLUSH: begin
                // O4：node_queue尾块（<8）需frame_flush刷出；保持到flush_done
                // 再发done，保证node DDR静默后才结束（下一帧ring复用安全）。
                // 零等待TB下node_done恒1（TB须绑node_done=1，见tb_occ_perf）。
                frame_flush <= 1'b1;
                if (node_done)
                    st <= S_DONE;
            end
            S_DONE: begin
                done <= 1'b1;
                frame_flush <= 1'b0;
                st <= S_IDLE;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule

