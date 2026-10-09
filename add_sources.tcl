set rtl_root [file dirname [file normalize [info script]]]
add_files -norecurse "$rtl_root/rtl/occ_perf_engine.v"
add_files -norecurse "$rtl_root/rtl/m2c/occ_point_front.v"
add_files -norecurse "$rtl_root/rtl/m2c/occ_nf_adapter.v"
add_files -norecurse "$rtl_root/rtl/m2c/occ_out_hp2.v"
add_files -norecurse "$rtl_root/rtl/m2c/burst_mux2.v"
add_files -norecurse "$rtl_root/rtl/m2c/occ_node_queue.v"
add_files -norecurse "$rtl_root/rtl/m2c/occ_burst_engine.v"
add_files -norecurse "$rtl_root/rtl/axi_lite_regs.v"
add_files -norecurse "$rtl_root/rtl/byte_pack.v"
add_files -norecurse "$rtl_root/rtl/sibpat.v"
add_files -norecurse "$rtl_root/rtl/ctxbit.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/morton_occ_cmd.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/morton_entropy_path.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/obuf_evolve_sparse.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/obuf_tree_pipeline.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/obuf_split_sequencer.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/obuf_node_stage.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/obuf_node_bank.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/obuf_leaf_sequencer.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/obuf_leaf_bank.v"
add_files -norecurse "$rtl_root/rtl/m2c_ref/schro_enc_fast.v"
add_files -norecurse "$rtl_root/rtl/occ_gpcc_entropy.v"
add_files -norecurse "$rtl_root/rtl/occ_perf_top.v"
add_files -norecurse "$rtl_root/rtl/obuf_init.vh"
add_files -norecurse "$rtl_root/rtl/obuf_threshold.vh"
add_files -norecurse "$rtl_root/rtl/schro_lut.vh"
set_property include_dirs [list "$rtl_root/rtl"] [get_filesets sources_1]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/occ_perf_engine.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c/occ_point_front.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c/occ_nf_adapter.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c/occ_out_hp2.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c/burst_mux2.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c/occ_node_queue.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c/occ_burst_engine.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/axi_lite_regs.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/byte_pack.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/sibpat.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/ctxbit.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/morton_occ_cmd.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/morton_entropy_path.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/obuf_evolve_sparse.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/obuf_tree_pipeline.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/obuf_split_sequencer.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/obuf_node_stage.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/obuf_node_bank.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/obuf_leaf_sequencer.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/obuf_leaf_bank.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/m2c_ref/schro_enc_fast.v"]
set_property file_type SystemVerilog [get_files "$rtl_root/rtl/occ_gpcc_entropy.v"]
set_property file_type Verilog [get_files "$rtl_root/rtl/occ_perf_top.v"]
set_property top occ_perf_top [get_filesets sources_1]
update_compile_order -fileset sources_1
