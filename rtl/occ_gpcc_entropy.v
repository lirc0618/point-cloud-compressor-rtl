// O5 BFS occupancy -> M2c sibling context / Dynamic-OBUF / Schro arithmetic bytes.
// This is the restricted geometry path; it is not a complete G-PCC bitstream.
`timescale 1ns/1ps
module occ_gpcc_entropy (
    input  wire       clk,
    input  wire       rst,
    input  wire       frame_start,
    input  wire       frame_finished,
    input  wire       in_valid,
    output wire       in_ready,
    input  wire [7:0] in_occ,
    input  wire [7:0] in_parent,
    input  wire [2:0] in_pip,
    output wire       byte_valid,
    input  wire       byte_ready,
    output wire [7:0] byte_data,
    output wire       idle,
    output wire       error
);
    wire [5:0] npat;
    wire cmd_valid, cmd_ready, cmd_bit, command_done, command_busy;
    wire [1:0] cmd_kind;
    wire [3:0] cmd_map;
    wire [12:0] cmd_i, cmd_j;
    wire [2:0] cmd_bitpos, command_error;
    wire frame_ready, entropy_cmd_ready, flush_done, entropy_error;
    wire [31:0] unused_input_count, unused_coded_count, unused_context_count;
    reg flush_pending, flush_sent, flush_seen, finished;

    sibpat u_sibpat (.pip(in_pip), .sib(in_parent), .pat(npat));
    morton_occ_cmd u_commands (
        .clk(clk), .rst(rst), .start(frame_start), .finish(frame_finished),
        .node_valid(in_valid), .node_ready(in_ready),
        .node_occ(in_occ), .node_npat(npat),
        .cmd_valid(cmd_valid), .cmd_ready(cmd_ready),
        .cmd_kind(cmd_kind), .cmd_bit(cmd_bit), .cmd_map(cmd_map),
        .cmd_ctx_i(cmd_i), .cmd_ctx_j(cmd_j), .cmd_bitpos(cmd_bitpos),
        .busy(command_busy), .done(command_done), .err_flags(command_error)
    );
    assign cmd_ready = entropy_cmd_ready && !flush_pending && !flush_sent;
    // The command generator's done pulse follows consumption of its final node.
    // Hold the flush request until accepted by the ordered entropy FIFO.
    always @(posedge clk) begin
        if (rst) begin
            flush_pending <= 1'b0;
            flush_sent <= 1'b0;
            flush_seen <= 1'b0;
            finished <= 1'b1;
        end else if (frame_start) begin
            flush_pending <= 1'b0;
            flush_sent <= 1'b0;
            flush_seen <= 1'b0;
            finished <= 1'b0;
        end else begin
            if (command_done) flush_pending <= 1'b1;
            if (flush_pending && entropy_cmd_ready) begin
                flush_pending <= 1'b0;
                flush_sent <= 1'b1;
            end
            if (flush_done) flush_seen <= 1'b1;
            if (flush_seen && !byte_valid) finished <= 1'b1;
        end
    end
    morton_entropy_path u_entropy (
        .clk(clk), .rst(rst), .frame_start(frame_start),
        .frame_ready(frame_ready),
        .cmd_valid(cmd_valid || flush_pending), .cmd_ready(entropy_cmd_ready),
        .cmd_kind(flush_pending ? 2'd3 : cmd_kind),
        .cmd_bit(flush_pending ? 1'b0 : cmd_bit),
        .cmd_map(flush_pending ? 4'd0 : cmd_map),
        .cmd_ctx_i(flush_pending ? 13'd0 : cmd_i),
        .cmd_ctx_j(flush_pending ? 13'd0 : cmd_j),
        .byte_valid(byte_valid), .byte_ready(byte_ready),
        .byte_data(byte_data), .flush_done(flush_done), .error(entropy_error),
        .input_count(unused_input_count), .coded_count(unused_coded_count),
        .context_count(unused_context_count)
    );
    assign idle = finished && !flush_pending && !byte_valid;
    assign error = entropy_error || (|command_error);
endmodule
