// occ_out_hp2: packer 32b字 → HP2 64-bit burst写（O4-1新建，HP2单客户端）。
// 2:1拼64b + 16拍accumulator；满16即burst；flush时奇字补零凑偶（多写字在
// bytecnt之外，PS按bytecnt取数，零填充与byte_pack尾字语义一致，无害）。
// out_idle = 无hold/acc空/无活动burst/B清零；top据此扩展pack_idle语义。
module occ_out_hp2 (
    input  wire        clk,
    input  wire        rst,
    input  wire        frame_start,
    input  wire [31:0] out_base,
    // packer字口（复用byte_pack协议：valid保持到!wait）
    input  wire        pack_valid,
    output wire        pack_wait,
    input  wire [31:0] pack_data,
    input  wire        flush,       // 电平：排空（top flush_q && pack_idle）
    output wire        out_idle,
    // HP2 burst写用户口（id1；读通道不用）
    output reg         wr_req_valid,
    input  wire        wr_req_ready,
    output reg  [31:0] wr_req_addr,
    output reg  [3:0]  wr_req_len,
    output wire [2:0]  wr_req_id,
    output reg         wr_data_valid,
    input  wire        wr_data_ready,
    output reg  [63:0] wr_data,
    output reg         wr_data_last,
    input  wire        wr_resp_valid,
    output wire        wr_resp_ready,
    input  wire [2:0]  wr_resp_id,
    input  wire        wr_resp_ok
);
    assign wr_req_id = 3'd1;
    assign wr_resp_ready = 1'b1;
    reg [63:0] acc [0:15];
    reg [4:0]  ahead, atail, acnt; // 0..16
    reg [31:0] hold_w;
    reg        hold_v;
    // O4时序：配对打拍（hold_w→acc BRAM是-0.0x违例；pair级隔离）
    reg [63:0] pair_data;
    reg        pair_vld;
    reg [31:0] sent_bytes;
    reg        active;   // burst数据阶段
    reg [3:0]  btotal;  // 本burst拍数-1
    reg [4:0]  bsent;   // 已供拍数
    reg        osd;
    wire wr_fire = wr_req_valid && wr_req_ready;
    wire wr_last_fire = wr_data_valid && wr_data_ready && wr_data_last;
    wire acc_pop = wr_data_valid && wr_data_ready;
    wire acc_push = pair_vld && (acnt < 5'd16);
    wire pair_room = !pair_vld || acc_push;
    wire pack_fire = pack_valid && !pack_wait;
    wire pair_make = (pack_fire && hold_v) ||
                     (flush && hold_v && !pack_valid && pair_room);
    assign pack_wait = (acnt == 5'd16) || (hold_v && !pair_room);
    assign out_idle = (acnt == 5'd0) && !hold_v && !pair_vld && !active && !osd && !wr_req_valid;

    always @(posedge clk) begin
        if (rst || frame_start) begin
            ahead <= 5'd0; atail <= 5'd0; acnt <= 5'd0;
            hold_w <= 32'd0; hold_v <= 1'b0;
            pair_data <= 64'd0; pair_vld <= 1'b0;
            sent_bytes <= 32'd0;
            active <= 1'b0; btotal <= 4'd0; bsent <= 5'd0; osd <= 1'b0;
            wr_req_valid <= 1'b0; wr_req_addr <= 32'd0; wr_req_len <= 4'd0;
            wr_data_valid <= 1'b0; wr_data <= 64'd0; wr_data_last <= 1'b0;
        end else begin
            // ---- 收字配对（进pair级；acc写入下拍，隔离BRAM建模路径） ----
            if (pack_fire) begin
                if (hold_v) begin
                    pair_data <= {pack_data, hold_w};
                    hold_v <= 1'b0;
                end else begin
                    hold_w <= pack_data;
                    hold_v <= 1'b1;
                end
            end
            // ---- flush奇字补零（进pair级） ----
            if (flush && hold_v && !pack_valid && pair_room) begin
                pair_data <= {32'd0, hold_w};
                hold_v <= 1'b0;
            end
            // ---- pair级入acc ----
            if (acc_push) begin
                acc[atail] <= pair_data;
                atail <= (atail == 5'd15) ? 5'd0 : atail + 5'd1;
            end
            // A push and a pop may occur on the same clock. Update count once.
            // The old two nonblocking assignments lost the push in this case.
            case ({acc_push, acc_pop})
                2'b10: acnt <= acnt + 5'd1;
                2'b01: acnt <= acnt - 5'd1;
                default: acnt <= acnt;
            endcase
            pair_vld <= pair_make || (pair_vld && !acc_push);
            // ---- burst发射（待acnt稳定：flush时hold/pair清空后；acnt>16截16拍） ----
            if (!active && !osd) begin
                if ((acnt == 5'd16) || (flush && (acnt > 5'd0) && !hold_v && !pair_vld)) begin
                    wr_req_valid <= 1'b1;
                    wr_req_addr <= out_base + sent_bytes;
                    wr_req_len <= ((acnt > 5'd16) ? 5'd16 : acnt) - 5'd1;
                    if (wr_fire) begin
                        wr_req_valid <= 1'b0;
                        active <= 1'b1;
                        btotal <= ((acnt > 5'd16) ? 5'd16 : acnt) - 5'd1;
                        bsent <= 5'd0;
                        osd <= 1'b1;
                    end
                end
            end else if (active) begin
                if (!wr_data_valid && (bsent <= {1'b0, btotal})) begin
                    wr_data <= acc[ahead];
                    wr_data_last <= (bsent == {1'b0, btotal});
                    wr_data_valid <= 1'b1;
                end else if (wr_last_fire) begin
                    wr_data_valid <= 1'b0;
                    active <= 1'b0;
                    ahead <= (ahead == 5'd15) ? 5'd0 : ahead + 5'd1;
                    sent_bytes <= sent_bytes + (({1'b0, btotal} + 5'd1) << 3);
                end else if (wr_data_valid && wr_data_ready) begin
                    wr_data_valid <= 1'b0;
                    bsent <= bsent + 5'd1;
                    ahead <= (ahead == 5'd15) ? 5'd0 : ahead + 5'd1;
                end
            end
            if (wr_resp_valid)
                osd <= 1'b0;
        end
    end
endmodule
