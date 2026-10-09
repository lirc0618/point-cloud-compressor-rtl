# FPGA Point Cloud Geometry Compressor RTL

面向 FPGA 的点云几何压缩器 RTL。数据通路包含八叉树处理、occupancy 生成、自适应上下文建模、算术编码和压缩字节写出。仓库提供可集成的 RTL 源码和编译清单；它不是开箱即用的板级工程。

The repository contains the RTL for an FPGA point-cloud geometry compressor. It covers octree processing, occupancy generation, adaptive context modelling, arithmetic coding, and compressed-byte output. Board integration and software are not included.

## 硬件与接口

- 目标板卡：Digilent ZedBoard，器件 XC7Z020-CLG484-1。
- 顶层：`rtl/occ_perf_top.v`，参数 `CLOCK_HZ` 默认 80 MHz。已有板级配置记录约为 76.923 MHz；集成时应按实际输入时钟设置该参数，并提供同步高有效复位。
- 控制接口：AXI4-Lite 从接口。`M00_AXI` 是 64 位 AXI 主接口，供点缓冲和节点队列使用；`M01_AXI` 是 64 位 AXI 主接口，写出压缩数据。原板级连接分别通向 Zynq PS HP0 和 HP2，共享 DDR。
- 顶层源文件的注释记录了原系统 DDR 缓冲区布局。地址需要与软件配置及板级内存映射保持一致。

## 目录

| 路径 | 作用 |
| --- | --- |
| `rtl/occ_perf_top.v` | 顶层接口与模块集成 |
| `rtl/occ_perf_engine.v` | 八叉树处理与 occupancy 生成 |
| `rtl/m2c/` | 点访问、节点队列、AXI 突发仲裁与输出传输 |
| `rtl/occ_gpcc_entropy.v` | occupancy 与熵编码通路集成 |
| `rtl/m2c_ref/` | 上下文状态、编码命令和算术编码器 |
| `rtl/axi_lite_regs.v` | 控制、状态及调试寄存器 |
| `rtl/byte_pack.v`, `rtl/sibpat.v`, `rtl/ctxbit.v` | 字节打包和上下文辅助逻辑 |
| `rtl/*.vh` | 初始化、阈值及查找表 |
| `files.f`, `add_sources.tcl` | Icarus Verilog 与 Vivado 的源码清单 |

## 编译与集成

在仓库根目录执行 Icarus Verilog 语法和顶层展开检查：

```sh
iverilog -g2012 -t null -s occ_perf_top -c files.f
```

在已有 Vivado 工程的 Tcl 控制台加载 RTL：

```tcl
source /absolute/path/to/add_sources.tcl
```

`add_sources.tcl` 设置 `occ_perf_top` 为顶层，并将下级 `.v` 文件按 SystemVerilog 解析；顶层按 Verilog 解析，以便在 Vivado Block Design 中作为 module reference 使用。集成工程仍需提供 Zynq PS、AXI 互连、时钟/复位和板级约束，并检查 `CLOCK_HZ` 与实际时钟一致。

## 发布范围与验证

本仓库只包含 RTL、辅助头文件和源码清单。固件、测试数据、仿真测试平台、Vivado 工程、厂商生成的 IP、约束文件和 bitstream 不在其中。

压缩包附带的 `CHECKS.txt` 记录了一次 Icarus Verilog 语法和顶层展开检查通过。该记录不能代替功能仿真、综合、时序收敛或板级验证。压缩包说明称 RTL 来自 2026-09-26 的完整流水线源码快照；本次公开整理未修改 RTL。`SHA256SUMS.txt` 记录仓库文件校验值。

## 许可证与来源

项目许可证见 `LICENSE`。`rtl/obuf_init.vh` 和 `rtl/schro_lut.vh` 标注为从 [MPEG TMC13](https://github.com/MPEGGroup/mpeg-pcc-tmc13) 的常量/查找表生成；相关 BSD 许可和来源说明见 `THIRD_PARTY_NOTICES.md`。`rtl/obuf_threshold.vh` 的文件头另标注其生成来源为 `gpcc_model.DELTA`。项目许可证不替代第三方条款。实现 G-PCC 相关功能时，还应自行核查适用的专利及其他权利。
