// 16-byte lines. Presence bits reset in parallel. Each group of four
// accepted words writes one line. REFRESH re-reads the pending address.
// A companion SRAM holds the first word and tag for cross-line fetch.
module icache #(
    parameter LINES = 256,          // 总行数（容量 = LINES * 16B）
    parameter WAYS  = 1             // 相联度：1 或 2
) (
    input  wire        clk,
    input  wire        reset,
    input  wire [31:0] pc_f,
    input  wire [31:0] pc_id,
    input  wire        front_stall,
    output wire [31:0] instr,
    output wire [31:0] instr2,
    output wire        hit,
    output wire        hit2,
    input  wire        miss,        // 组合输入：ID 指令缺失（仅 IDLE 时有效）
    output wire        busy,
    // AXI 读通道（经顶层仲裁器共享）
    output wire        req,
    input  wire        grant,
    output wire [31:0] ar_addr,
    output wire        ar_valid,
    input  wire        ar_ready,
    input  wire [31:0] rdata,
    input  wire        rvalid,
    output wire        last_r       // 正在消费最后一个响应（供仲裁器释放）
);
    localparam SETS    = LINES / WAYS;
    localparam IBITS   = (SETS <= 1) ? 1 : $clog2(SETS);
    localparam TAGW    = 32 - 4 - IBITS;
    localparam WAY_BITS = (WAYS <= 1) ? 1 : $clog2(WAYS);

    localparam S_IDLE    = 3'd0;
    localparam S_REQ     = 3'd1;
    localparam S_RECV    = 3'd2;
    localparam S_REFRESH = 3'd6;

    reg [2:0]   state;
    reg [31:0]  miss_addr;
    reg [3:0]   ar_cnt;
    reg [3:0]   r_cnt;
    reg [95:0] partial_line;
    wire [127:0] line_buf = {rdata,partial_line};
    reg         do_pref, do_pref2;  // 本 fill 预取的额外行数



    assign busy   = (state != S_IDLE);
    assign req    = (state == S_REQ) || (state == S_RECV);
    assign ar_valid = (state == S_REQ) && grant;
    assign ar_addr  = {miss_addr[31:4] + {26'b0, ar_cnt[3:2]}, ar_cnt[1:0], 2'b00};
    wire [3:0] last_beat = do_pref2 ? 4'd11 : do_pref ? 4'd7 : 4'd3;
    assign last_r = (state == S_RECV) && rvalid && (r_cnt == last_beat);

    // ---- SRAM 端口 ----
    // Every fourth accepted response completes a cache line.
    // Only the preceding three words must be buffered.
    wire we = state == S_RECV && rvalid && r_cnt[1:0]==3;
    wire [31:0] fill_line_addr = {miss_addr[31:4]+{26'b0,r_cnt[3:2]},4'b0};
    wire [IBITS-1:0] index = we ? fill_line_addr[IBITS+3:4]
                     : front_stall ? pc_id[IBITS+3:4] : pc_f[IBITS+3:4];
    wire [IBITS-1:0] fill_set  = fill_line_addr[IBITS+3:4];
    wire [TAGW-1:0]  fill_tag  = fill_line_addr[31:4+IBITS];
    wire [TAGW-1:0]  pc_tag    = pc_id[31:4+IBITS];

    // ---- 替换策略：2 路时每 set 一个 LRU 位；1 路时固定 way 0 ----
    reg lru [0:SETS-1];
    function [WAY_BITS-1:0] victim_of;
        input [IBITS-1:0] set;
        begin
            if (WAYS == 1) victim_of = {WAY_BITS{1'b0}};
            else           victim_of = lru[set];
        end
    endfunction
    wire [WAY_BITS-1:0] fill_victim = victim_of(fill_set);


    wire [TAGW:0] tag_rdata [0:WAYS-1];
    wire [127:0]  data_rdata [0:WAYS-1];
    wire [WAYS-1:0] way_hit;

    genvar wi;
    generate
        for (wi = 0; wi < WAYS; wi = wi + 1) begin : g_way
            wire fill_we = we && (fill_victim == wi);
            wire [TAGW:0] rd_tag;
            wire [127:0]  rd_data;

            sram_fakeram #(.DEPTH(SETS), .WIDTH(TAGW+1), .WRITE_GRANULARITY(TAGW+1)) tag_ram (
                .clk(clk), .en(1'b1), .we(fill_we), .wmask(1'b1),
                .addr(index),
                .wdata({1'b1, fill_tag}), .rdata(rd_tag));

            sram_fakeram #(.DEPTH(SETS), .WIDTH(128), .WRITE_GRANULARITY(128)) data_ram (
                .clk(clk), .en(1'b1), .we(fill_we), .wmask(1'b1),
                .addr(index),
                .wdata(line_buf[127:0]),
                .rdata(rd_data));

            assign tag_rdata[wi]  = rd_tag;
            assign data_rdata[wi] = rd_data;
            reg [SETS-1:0] present;
            always @(posedge clk) begin
                if (reset) present <= 0;
                else if (fill_we) present[fill_set] <= 1;
            end
            assign way_hit[wi] = present[pc_id[IBITS+3:4]] && rd_tag == {1'b1,pc_tag};
        end
    endgenerate

    assign hit = !busy && |way_hit;

    reg [127:0] data_sel;
    integer wj;
    always @(*) begin
        data_sel = data_rdata[0];
        for (wj = 0; wj < WAYS; wj = wj + 1)
            if (way_hit[wj]) data_sel = data_rdata[wj];
    end

    assign instr = data_sel[{pc_id[3:2], 5'b0} +: 32];
    // Copy only word zero and its tag for a fetch spanning two lines.
    wire [IBITS-1:0] lookahead = we ? index : index + 1'b1;
    wire [31:0] following = pc_id + 4;
    wire [TAGW+31:0] prefix;
    reg [SETS-1:0] known;
    wire known_read = known[following[IBITS+3:4]];
    always @(posedge clk) begin
        if (reset) known <= 0;
        else if (we) known[fill_set] <= 1;
    end
    sram_fakeram #(.DEPTH(SETS), .WIDTH(TAGW+32), .WRITE_GRANULARITY(TAGW+32)) boundary (
        .clk(clk), .en(1'b1), .we(we), .wmask(1'b1), .addr(lookahead),
        .wdata({fill_tag,line_buf[31:0]}), .rdata(prefix));
    wire split = pc_id[3:2] == 3;
    assign instr2 = split ? prefix[31:0] : data_sel[{pc_id[3:2]+2'd1,5'b0} +: 32];
    assign hit2 = hit && (!split || (known_read && prefix[TAGW+31:32] == following[31:4+IBITS]));

    // LRU 更新：命中时下次替换另一路；填充时下次替换当前路的另一路
    integer lj;
    always @(posedge clk) begin
        if (reset) begin
            for (lj = 0; lj < SETS; lj = lj + 1) lru[lj] = 1'b0;
        end else begin
            if (hit) lru[pc_id[IBITS+3:4]] <= way_hit[0];
            if (we)  lru[fill_set] <= ~fill_victim[0];
        end
    end

    always @(posedge clk) begin
        if (reset) begin
            state      <= S_IDLE;
            ar_cnt     <= 4'd0;
            r_cnt      <= 4'd0;
        end else begin
            case (state)
                S_IDLE: if (miss) begin
                    miss_addr <= pc_id;
                    ar_cnt    <= 4'd0;
                    // 预取至多两行（不出 RAM 范围时）
                    do_pref   <= (WAYS == 1) && ((pc_id + 32'd16) < 32'h10000000);
                    do_pref2  <= (WAYS == 1) && ((pc_id + 32'd32) < 32'h10000000);
                    state     <= S_REQ;
                end
                S_REQ: if (grant && ar_ready) begin
                    if (ar_cnt == last_beat) begin
                        state <= S_RECV;
                        r_cnt <= 4'd0;
                    end
                    ar_cnt <= ar_cnt + 3'd1;
                end
                S_RECV: if (rvalid) begin
                    case (r_cnt[1:0])
                        0: partial_line[31:0] <= rdata;
                        1: partial_line[63:32] <= rdata;
                        2: partial_line[95:64] <= rdata;
                        default: ;
                    endcase
                    if (r_cnt==last_beat) state <= S_REFRESH;
                    r_cnt <= r_cnt + 1'b1;
                end
                S_REFRESH: state <= S_IDLE;
                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
