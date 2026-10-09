// axi_lite_regs: M2b配置/状态寄存器（AXI-Lite从； Phase1 P-01/C-06）
// 写0-6 = shadow bases/N；CTRL=7{0:start脉冲+锁存active+清done,1:clear_error}；
// 读0-6 = shadow；7=CTRL{1:error,0:r_start}；8=STATUS{3:error,2:busy,1:pack_idle,0:done粘滞}；
// 9=BYTECNT；10-15=debug；16/17=ENGINE_CYC_LO/HI（accepted start→eng_done沿锁存，start清零）。
// busy语义：accepted start置位，最终commit清零；busy期间start被拒绝并置error粘滞。
// active config仅在accepted start瞬间从shadow原子复制，busy期间不可变（C-06）。
module axi_lite_regs #(
    parameter integer CLOCK_HZ = 80000000
) (
    input  wire        clk,
    input  wire        rst,
    // AXI-Lite从口（32bit地址，内部取[5:2]；prot忽略）
    input  wire [31:0] s_awaddr,
    input  wire [2:0]  s_awprot,
    input  wire        s_awvalid,
    output reg         s_awready,
    input  wire [31:0] s_wdata,
    input  wire [3:0]  s_wstrb,
    input  wire        s_wvalid,
    output reg         s_wready,
    output reg  [1:0]  s_bresp,
    output reg         s_bvalid,
    input  wire        s_bready,
    input  wire [31:0] s_araddr,
    input  wire [2:0]  s_arprot,
    input  wire        s_arvalid,
    output reg         s_arready,
    output reg  [31:0] s_rdata,
    output reg  [1:0]  s_rresp,
    output reg         s_rvalid,
    input  wire        s_rready,
    // 寄存器输出
    output reg  [31:0] r_pbuf_a,
    output reg  [31:0] r_pbuf_b,
    output reg  [31:0] r_fifo_b,
    output reg  [31:0] r_tab_b,
    output reg  [31:0] r_leaf_b,
    output reg  [31:0] r_out_b,
    output reg  [15:0] r_n,
    output reg         r_start,
    output wire        frame_marker,
    // 状态输入
    input  wire        st_done,
    input  wire        st_pack_idle,
    input  wire [31:0] st_bytecnt,
    input  wire [31:0] debug0, debug1, debug2, debug3, debug4, debug5
);
    reg done_q; // done粘滞：eng_done置位，accepted start清零
    reg busy_q; // 忙：accepted start置位，最终commit清零
    reg err_q;  // 粘滞错误：busy期间start；CTRL bit1清除
    reg run_q;  // cycle计数使能
    reg [63:0] cyc_q; // ENGINE_CYCLES
    reg [63:0] free_cycle_q;
    reg [31:0] period_cycles_q;
    reg paced_mode_q, paced_epoch_valid_q, armed_q, seen_done_q, deadline_reported_q;
    reg busy_start_error_q, deadline_error_q, period_error_q, sync_error_q;
    reg [31:0] frame_seq_q, error_count_q;
    reg [63:0] accepted_start_q, engine_done_q, commit_q, prev_start_q;
    reg [31:0] accepted_hi_snap_q, engine_done_hi_snap_q;
    reg [31:0] commit_hi_snap_q, prev_start_hi_snap_q;
    reg [9:0] marker_count_q;
    reg marker_sync_q;
    // shadow配置（软件写），accepted start时原子锁存到active（r_*）
    reg [31:0] sh_pbuf_a, sh_pbuf_b, sh_fifo_b, sh_tab_b, sh_leaf_b, sh_out_b;
    reg [15:0] sh_n;
    reg aw_pending, w_pending;
    reg [31:0] awaddr_q, wdata_q;
    reg [3:0] wstrb_q;
    wire aw_fire = s_awvalid && s_awready;
    wire w_fire = s_wvalid && s_wready;
    wire write_fire = !s_bvalid && (aw_pending || aw_fire) && (w_pending || w_fire);
    wire [31:0] write_addr = aw_fire ? s_awaddr : awaddr_q;
    wire [31:0] write_data = w_fire ? s_wdata : wdata_q;
    wire [3:0] write_strb = w_fire ? s_wstrb : wstrb_q;
    assign frame_marker = marker_sync_q | (marker_count_q != 10'd0);

    // Observation only: accepted r_start stretches to 800 clocks (10 us at
    // 80 MHz). TELEM_CTRL.bit3 is a software-held synchronization level.
    // Neither signal feeds the scheduler, encoder, packer, or AXI datapaths.
    always @(posedge clk) begin
        if (rst) begin
            marker_count_q <= 10'd0;
            marker_sync_q <= 1'b0;
        end else begin
            if (r_start)
                marker_count_q <= 10'd800;
            else if (marker_count_q != 10'd0)
                marker_count_q <= marker_count_q - 1'b1;
            if (write_fire && write_addr[6:2] == 5'd20 && &write_strb)
                marker_sync_q <= write_data[3];
        end
    end

    // 写通道：AW/W独立锁存，凑齐后提交并返回单个B响应。
    // 索引用[6:2]（0-31有效）；0-6写shadow，7为CTRL，19/20为遥测配置。
    always @(posedge clk) begin
        if (rst) begin
            s_awready <= 1'b1; s_wready <= 1'b1;
            s_bvalid <= 1'b0; s_bresp <= 2'd0;
            aw_pending <= 1'b0; w_pending <= 1'b0;
            awaddr_q <= 32'd0; wdata_q <= 32'd0; wstrb_q <= 4'd0;
            sh_pbuf_a <= 32'd0; sh_pbuf_b <= 32'd0;
            sh_fifo_b <= 32'd0; sh_tab_b <= 32'd0;
            sh_leaf_b <= 32'd0; sh_out_b <= 32'd0;
            sh_n <= 16'd0;
            r_pbuf_a <= 32'd0; r_pbuf_b <= 32'd0;
            r_fifo_b <= 32'd0; r_tab_b <= 32'd0;
            r_leaf_b <= 32'd0; r_out_b <= 32'd0;
            r_n <= 16'd0; r_start <= 1'b0;
            done_q <= 1'b0; busy_q <= 1'b0; err_q <= 1'b0;
            run_q <= 1'b0; cyc_q <= 64'd0;
            free_cycle_q <= 64'd0;
            period_cycles_q <= CLOCK_HZ / 10;
            paced_mode_q <= 1'b0; paced_epoch_valid_q <= 1'b0; armed_q <= 1'b0;
            seen_done_q <= 1'b0; deadline_reported_q <= 1'b0;
            busy_start_error_q <= 1'b0; deadline_error_q <= 1'b0;
            period_error_q <= 1'b0; sync_error_q <= 1'b0;
            frame_seq_q <= 32'd0; error_count_q <= 32'd0;
            accepted_start_q <= 64'd0; engine_done_q <= 64'd0;
            commit_q <= 64'd0; prev_start_q <= 64'd0;
        end else begin
            free_cycle_q <= free_cycle_q + 64'd1;
            r_start <= 1'b0; // 单拍脉冲（accepted start时置起）
            if (run_q) begin
                if (st_done)
                    run_q <= 1'b0;
                else
                    cyc_q <= cyc_q + 64'd1;
            end
            if (st_done && busy_q && !seen_done_q) begin
                seen_done_q <= 1'b1;
                engine_done_q <= free_cycle_q;
                done_q <= 1'b1;
            end
            if (busy_q && (seen_done_q || st_done) && st_pack_idle) begin
                busy_q <= 1'b0;
                commit_q <= free_cycle_q;
            end
            if (busy_q && !deadline_reported_q && period_cycles_q != 0 &&
                (free_cycle_q - accepted_start_q) >= {32'd0, period_cycles_q}) begin
                deadline_reported_q <= 1'b1;
                deadline_error_q <= 1'b1;
                if (error_count_q != 32'hffffffff)
                    error_count_q <= error_count_q + 1'b1;
            end
            // An early request is armed, then becomes an accepted start on the exact boundary.
            if (armed_q && free_cycle_q >= (accepted_start_q + {32'd0, period_cycles_q})) begin
                armed_q <= 1'b0;
                r_start <= 1'b1;
                busy_q <= 1'b1;
                done_q <= 1'b0;
                run_q <= 1'b1;
                cyc_q <= 64'd0;
                seen_done_q <= 1'b0;
                deadline_reported_q <= 1'b0;
                prev_start_q <= accepted_start_q;
                accepted_start_q <= free_cycle_q;
                frame_seq_q <= frame_seq_q + 1'b1;
            end
            if (aw_fire) begin
                awaddr_q <= s_awaddr;
                aw_pending <= 1'b1;
                s_awready <= 1'b0;
            end
            if (w_fire) begin
                wdata_q <= s_wdata;
                wstrb_q <= s_wstrb;
                w_pending <= 1'b1;
                s_wready <= 1'b0;
            end
            if (write_fire) begin
                aw_pending <= 1'b0; w_pending <= 1'b0;
                // PS侧整字访问（单拍）
                if (write_addr[6:2] == 5'd0 && &write_strb) sh_pbuf_a <= write_data;
                if (write_addr[6:2] == 5'd1 && &write_strb) sh_pbuf_b <= write_data;
                if (write_addr[6:2] == 5'd2 && &write_strb) sh_fifo_b <= write_data;
                if (write_addr[6:2] == 5'd3 && &write_strb) sh_tab_b <= write_data;
                if (write_addr[6:2] == 5'd4 && &write_strb) sh_leaf_b <= write_data;
                if (write_addr[6:2] == 5'd5 && &write_strb) sh_out_b <= write_data;
                if (write_addr[6:2] == 5'd6 && &write_strb) sh_n <= write_data[15:0];
                if (write_addr[6:2] == 5'd19 && &write_strb) begin
                    if (!busy_q && !armed_q)
                        period_cycles_q <= write_data;
                    else begin
                        sync_error_q <= 1'b1;
                        if (error_count_q != 32'hffffffff)
                            error_count_q <= error_count_q + 1'b1;
                    end
                end
                if (write_addr[6:2] == 5'd20 && &write_strb) begin
                    if (write_data[0]) begin
                        busy_start_error_q <= 1'b0;
                        deadline_error_q <= 1'b0;
                        period_error_q <= 1'b0;
                        sync_error_q <= 1'b0;
                        error_count_q <= 32'd0;
                        err_q <= 1'b0;
                    end
                    if (write_data[1]) begin
                        paced_mode_q <= 1'b1;
                        if (!paced_mode_q) paced_epoch_valid_q <= 1'b0;
                    end
                    if (write_data[2]) begin
                        paced_mode_q <= 1'b0;
                        paced_epoch_valid_q <= 1'b0;
                    end
                end
                if (write_addr[6:2] == 5'd7 && &write_strb) begin
                    if (write_data[1])
                        err_q <= 1'b0; // CTRL bit1: clear_error
                    if (write_data[0]) begin
                        if (busy_q || armed_q) begin
                            err_q <= 1'b1; // busy期间start：拒绝+粘滞错误
                            busy_start_error_q <= 1'b1;
                            if (error_count_q != 32'hffffffff)
                                error_count_q <= error_count_q + 1'b1;
                        end else if (paced_mode_q && paced_epoch_valid_q && period_cycles_q != 0 &&
                                     free_cycle_q < (accepted_start_q + {32'd0, period_cycles_q})) begin
                            // 提前请求：先锁存配置，等绝对边界再发accepted start。
                            r_pbuf_a <= sh_pbuf_a; r_pbuf_b <= sh_pbuf_b;
                            r_fifo_b <= sh_fifo_b; r_tab_b <= sh_tab_b;
                            r_leaf_b <= sh_leaf_b; r_out_b <= sh_out_b;
                            r_n <= sh_n;
                            armed_q <= 1'b1;
                        end else begin
                            // accepted start：原子锁存active + 脉冲 + 清done + cycle清零启动
                            r_pbuf_a <= sh_pbuf_a; r_pbuf_b <= sh_pbuf_b;
                            r_fifo_b <= sh_fifo_b; r_tab_b <= sh_tab_b;
                            r_leaf_b <= sh_leaf_b; r_out_b <= sh_out_b;
                            r_n <= sh_n;
                            r_start <= 1'b1;
                            busy_q <= 1'b1;
                            done_q <= 1'b0;
                            run_q <= 1'b1;
                            cyc_q <= 64'd0;
                            seen_done_q <= 1'b0;
                            deadline_reported_q <= 1'b0;
                            prev_start_q <= accepted_start_q;
                            accepted_start_q <= free_cycle_q;
                            frame_seq_q <= frame_seq_q + 1'b1;
                            paced_epoch_valid_q <= paced_mode_q;
                            if (paced_mode_q && paced_epoch_valid_q && period_cycles_q != 0 &&
                                free_cycle_q != (accepted_start_q + {32'd0, period_cycles_q})) begin
                                period_error_q <= 1'b1;
                                if (error_count_q != 32'hffffffff)
                                    error_count_q <= error_count_q + 1'b1;
                            end
                        end
                    end
                end
                s_bvalid <= 1'b1;
            end
            if (s_bvalid && s_bready) begin
                s_bvalid <= 1'b0;
                s_awready <= 1'b1; s_wready <= 1'b1;
            end
        end
    end
    // 读通道
    always @(posedge clk) begin
        if (rst) begin
            s_arready <= 1'b1; s_rvalid <= 1'b0;
            s_rdata <= 32'd0; s_rresp <= 2'd0;
            accepted_hi_snap_q <= 32'd0; engine_done_hi_snap_q <= 32'd0;
            commit_hi_snap_q <= 32'd0; prev_start_hi_snap_q <= 32'd0;
        end else begin
            if (s_arvalid && s_arready) begin
                s_arready <= 1'b0;
                case (s_araddr[6:2])
                5'd0: s_rdata <= sh_pbuf_a;
                5'd1: s_rdata <= sh_pbuf_b;
                5'd2: s_rdata <= sh_fifo_b;
                5'd3: s_rdata <= sh_tab_b;
                5'd4: s_rdata <= sh_leaf_b;
                5'd5: s_rdata <= sh_out_b;
                5'd6: s_rdata <= {16'd0, sh_n};
                5'd7: s_rdata <= {30'd0, err_q, r_start};
                5'd8: s_rdata <= {28'd0, err_q, busy_q, st_pack_idle, done_q};
                5'd9: s_rdata <= st_bytecnt;
                5'd10: s_rdata <= debug0;
                5'd11: s_rdata <= debug1;
                5'd12: s_rdata <= debug2;
                5'd13: s_rdata <= debug3;
                5'd14: s_rdata <= debug4;
                5'd15: s_rdata <= debug5;
                5'd16: s_rdata <= cyc_q[31:0];
                5'd17: s_rdata <= cyc_q[63:32];
                5'd18: s_rdata <= CLOCK_HZ;
                5'd19: s_rdata <= period_cycles_q;
                5'd20: s_rdata <= {28'd0, marker_sync_q, 1'b0, paced_mode_q, 1'b0};
                5'd21: s_rdata <= {26'd0, armed_q, sync_error_q, period_error_q,
                                    deadline_error_q, busy_start_error_q, busy_q};
                5'd22: s_rdata <= frame_seq_q;
                5'd23: s_rdata <= error_count_q;
                5'd24: begin
                    s_rdata <= accepted_start_q[31:0];
                    accepted_hi_snap_q <= accepted_start_q[63:32];
                end
                5'd25: s_rdata <= accepted_hi_snap_q;
                5'd26: begin
                    s_rdata <= engine_done_q[31:0];
                    engine_done_hi_snap_q <= engine_done_q[63:32];
                end
                5'd27: s_rdata <= engine_done_hi_snap_q;
                5'd28: begin
                    s_rdata <= commit_q[31:0];
                    commit_hi_snap_q <= commit_q[63:32];
                end
                5'd29: s_rdata <= commit_hi_snap_q;
                5'd30: begin
                    s_rdata <= prev_start_q[31:0];
                    prev_start_hi_snap_q <= prev_start_q[63:32];
                end
                5'd31: s_rdata <= prev_start_hi_snap_q;
                default: s_rdata <= 32'd0;
                endcase
                s_rvalid <= 1'b1;
            end
            if (s_rvalid && s_rready) begin
                s_rvalid <= 1'b0;
                s_arready <= 1'b1;
            end
        end
    end
endmodule
