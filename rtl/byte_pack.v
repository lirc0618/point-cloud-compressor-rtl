// byte_pack: schro字节流 → 32bit字（零填充尾字，PS按BYTECNT取有效字节）
// 输出侧复用axi_word_master命令协议（we=1单拍）：pack_valid保持到!pack_wait。
module byte_pack (
    input  wire        clk,
    input  wire        rst,
    input  wire        frame_start,
    // schro字节输入
    input  wire        in_valid,
    output wire        in_ready,
    input  wire [7:0]  in_data,
    input  wire        flush,       // 帧尾：把残余拼字刷出（零填充）
    // 字输出（→word master写口）
    output reg         pack_valid,
    input  wire        pack_wait,
    output reg  [31:0] pack_addr,   // 字序号
    output reg  [31:0] pack_data,
    output reg  [31:0] bytecnt,     // 已收字节总数
    output reg         idle_empty   // 1=无残余（复位/flush后）
);
    reg [31:0] shreg;
    reg [1:0] n; // 已攒字节数0..3
    reg [31:0] widx;
    assign in_ready = !pack_valid;

    always @(posedge clk) begin
        if (rst) begin
            pack_valid <= 1'b0; pack_addr <= 32'd0; pack_data <= 32'd0;
            bytecnt <= 32'd0; idle_empty <= 1'b1;
            shreg <= 32'd0; n <= 2'd0; widx <= 32'd0;
        end else if (frame_start) begin
            pack_valid <= 1'b0; pack_addr <= 32'd0; pack_data <= 32'd0;
            bytecnt <= 32'd0; idle_empty <= 1'b1;
            shreg <= 32'd0; n <= 2'd0; widx <= 32'd0;
        end else begin
            // 接字节（pack_valid保持期间停收，避免覆盖shreg）
            if (in_valid && in_ready && !pack_valid) begin
                shreg <= {in_data, shreg[31:8]}; // 小端拼：首字节在低
                n <= n + 2'd1;
                bytecnt <= bytecnt + 32'd1;
                idle_empty <= 1'b0;
                if (n == 2'd3) begin
                    pack_data <= {in_data, shreg[31:8]};
                    pack_addr <= widx;
                    pack_valid <= 1'b1;
                end
            end
            // flush残余：残k字节右对齐到低位（与整字小端存储一致）
            if (flush && !pack_valid && (n != 2'd0)) begin
                pack_data <= shreg >> ((3'd4 - {1'b0, n}) * 8);
                pack_addr <= widx;
                pack_valid <= 1'b1;
            end
            // 握手完成
            if (pack_valid && !pack_wait) begin
                pack_valid <= 1'b0;
                widx <= widx + 32'd1;
                n <= 2'd0;
                shreg <= 32'd0;
                idle_empty <= 1'b1;
            end
        end
    end
endmodule
