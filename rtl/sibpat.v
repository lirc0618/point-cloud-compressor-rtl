// sibpat: 兄弟占据→6bit邻居模式（忠实RTL，纯组合）
// 对标：gpcc_model.neigh_pat（TMC13 neighPatternFromOccupancy sibling-fallback分支，
// boundary=0时atlas为空的唯一合法路径）
//   pat |= ((sib >> (pip^4))&1) << (0+x)
//   pat |= ((sib >> (pip^2))&1) << (2+(y^1))
//   pat |= ((sib >> (pip^1))&1) << (4+(z^1))
// 其中pip=本节点在父内的子序号(={x,y,z}位)，sib=父occupancy。
module sibpat (
    input  wire [2:0] pip,
    input  wire [7:0] sib,
    output reg  [5:0] pat
);
    wire x = pip[2], y = pip[1], z = pip[0];
    always @* begin
        pat = 6'd0;
        pat[0 + x]      = (sib >> (pip ^ 3'd4)) & 1'b1;
        pat[2 + (y ^ 1'b1)] = (sib >> (pip ^ 3'd2)) & 1'b1;
        pat[4 + (z ^ 1'b1)] = (sib >> (pip ^ 3'd1)) & 1'b1;
    end
endmodule
