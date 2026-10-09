// occ_nf_adapter: 引擎72b节点FIFO口 ↔ node_queue 128b ring口（O4-1新建，纯组合）。
// 引擎按FIFO顺序出/入队（f_rd/f_wr单调），地址线忽略；node_queue内部DDR ring保序。
// 描述符低72b与引擎格式一致：{2'b0,px,py,pz,start,end,sib}，高56b恒0。
module occ_nf_adapter (
    // 引擎侧
    input  wire [14:0] nf_raddr,   // 忽略（顺序出队）
    output wire [71:0] nf_rdata,
    input  wire        nf_re,
    output wire        nf_rready,
    output wire        nf_rwait,
    input  wire [14:0] nf_waddr,   // 忽略（顺序入队）
    input  wire [71:0] nf_wdata,
    input  wire        nf_we,
    output wire        nf_wready,
    output wire        nf_wwait,
    // node_queue侧
    output wire        push_valid,
    input  wire        push_ready,
    output wire [127:0] push_data,
    input  wire        pop_valid,
    output wire        pop_ready,
    input  wire [127:0] pop_data
);
    assign pop_ready = nf_re;
    assign nf_rready = pop_valid;
    assign nf_rdata = pop_data[71:0];
    assign nf_rwait = !pop_valid;
    assign push_valid = nf_we;
    assign push_data = {56'd0, nf_wdata};
    assign nf_wready = push_ready;
    assign nf_wwait = !push_ready;
endmodule
