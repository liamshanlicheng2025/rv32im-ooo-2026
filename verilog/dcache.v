// A refill owns one 128-byte sector. Eight interleaved banks let
// reads proceed while the rest of the sector streams in.
// LINES remains the legacy capacity parameter measured in 16-byte units.
module dcache #(
    parameter LINES = 1024,         // 总行数（容量 = LINES * 16B）
    parameter WAYS  = 1             // 相联度：1 或 2
) (
    input  wire        clk,
    input  wire        reset,
    input  wire [31:0] ex_addr,      // EX 拍组合地址
    input  wire [31:0] mem_addr,     // MEM 拍地址（EX/MEM 寄存器）
    input  wire        hold,         // 停顿/REFRESH 期间保持读 mem_addr
    input wire [31:0] store_addr,
    input  wire        store_wr,     // MEM 拍 store 命中写
    input  wire [31:0] store_wdata,
    input  wire [3:0] store_wmask,
    output wire        hit,
    output wire [31:0] load_data,
    input  wire        miss,         // load miss（仅 IDLE 时有效）
    output wire        fill_clash, // Store conflicts with tag installation, sector fill or bank write.
    input  wire        sb_clear,     // store buffer 中无落在 miss line 的项
    // AXI 读通道（经顶层仲裁器共享）
    output wire        req,
    input  wire        grant,
    output wire [31:0] ar_addr,
    output wire        ar_valid,
    input  wire        ar_ready,
    input  wire [31:0] rdata,
    input  wire        rvalid,
    output wire        last_r
);

    localparam SETS = LINES / (8 * WAYS);
    localparam SET_BITS = $clog2(SETS);
    localparam TAG_BITS = 32 - SET_BITS - 7;
    wire [SET_BITS-1:0] read_set = hold ? mem_addr[6+SET_BITS:7] : ex_addr[6+SET_BITS:7];
    wire [SET_BITS-1:0] current_set = mem_addr[6+SET_BITS:7];
    wire [4:0] word = mem_addr[6:2];
    reg [31:0] base;
    reg [5:0] sent, received;
    reg [31:0] available;
    reg active, victim, install;
    always @(posedge clk) install <= !reset && start;
    reg [SETS-1:0] replace_way;
    wire [SET_BITS-1:0] fill_set = base[6+SET_BITS:7];
    wire [4:0] beat = base[6:2] + received[4:0];
    wire [4:0] request_word = base[6:2] + sent[4:0];
    wire filling = active && grant && rvalid;
    assign req = active;
    assign ar_valid = active && grant && !sent[5];
    assign ar_addr = {base[31:7], request_word, 2'b00};
    assign last_r = filling && received == 31;
    wire [SET_BITS-1:0] store_set = store_addr[6+SET_BITS:7];
    assign fill_clash = install || (active && store_addr[31:7] == base[31:7]) ||
                        (filling && beat[2:0] == store_addr[4:2]);

    wire [WAYS-1:0] match;
    wire [WAYS-1:0] resident;
    wire [31:0] way_data [0:WAYS-1];
    wire start = !active && miss && sb_clear && !(|resident);
    wire choose = WAYS == 1 ? 1'b0 : replace_way[current_set];
    reg [4:0] blocked_word;
    reg blocked, blocked_way;
    always @(posedge clk) begin
        if (reset) begin
            active <= 0;
            replace_way <= 0;
            blocked <= 0;
            sent <= 0;
            received <= 0;
            base <= 0;
            victim <= 0;
            available <= 0;
        end else begin
            blocked <= filling;
            blocked_word <= beat;
            blocked_way <= victim;
            if (|match) replace_way[current_set] <= match[0];
            if (start) begin
                active <= 1;
                base <= mem_addr;
                victim <= choose;
                replace_way[current_set] <= !choose;
                sent <= 0;
                received <= 0;
                available <= 0;
            end
            if (ar_valid && ar_ready) sent <= sent + 1;
            if (filling) begin
                available[beat] <= 1;
                received <= received + 1;
                if (last_r) active <= 0;
            end
        end
    end

    // A single-port bank cannot return the data of a simultaneous read.
    // Retry the held lookup after this conflict, without starting another fill.
    genvar w, b;
    generate for (w=0; w<WAYS; w=w+1) begin: ways
        reg [TAG_BITS-1:0] tags [0:SETS-1];
        reg [SETS-1:0] present;
        always @(posedge clk) begin
            if (reset) present <= 0;
            else if (install && victim == w) begin
                present[fill_set] <= 1;
                tags[fill_set] <= base[31:7+SET_BITS];
            end
        end
        integer ti;
        reg [TAG_BITS-1:0] load_tag, store_tag;
        always @* begin
            load_tag = 0;
            store_tag = 0;
            for (ti=0; ti<SETS; ti=ti+1) begin
                load_tag = load_tag | ({TAG_BITS{current_set==ti}} & tags[ti]);
                store_tag = store_tag | ({TAG_BITS{store_set==ti}} & tags[ti]);
            end
        end
        wire incoming = active && fill_set == current_set && victim == w;
        wire bank_retry = blocked && blocked_way == w && blocked_word[2:0] == word[2:0];
        assign resident[w] = present[current_set] && load_tag == mem_addr[31:7+SET_BITS];
        wire readable = resident[w] && (!incoming || available[word]);
        assign match[w] = readable && !bank_retry;
        wire [31:0] bank_data [0:7];
        for (b=0; b<8; b=b+1) begin: columns
            wire refill = filling && victim == w && beat[2:0] == b;
            wire update = store_wr && store_addr[4:2] == b && present[store_set] &&
                          store_tag == store_addr[31:7+SET_BITS];
            wire [3:0] mask = store_wmask;
            sram_fakeram #(.DEPTH(SETS*4), .WIDTH(32), .WRITE_GRANULARITY(8)) data (
                .clk(clk), .en(1'b1), .we(refill || update),
                .addr(refill ? {fill_set,beat[4:3]} : update ? {store_set,store_addr[6:5]} :
                      {read_set,hold ? mem_addr[6:5] : ex_addr[6:5]}),
                .wdata(refill ? rdata : store_wdata[31:0]),
                .wmask(refill ? 4'hf : mask), .rdata(bank_data[b]));
        end
        assign way_data[w] = bank_data[word[2:0]];
    end endgenerate
    // A returning word is consumable before the single-port data bank
    // becomes readable again. Check the full aligned address, including tag.
    wire returned_word = filling && {base[31:7],beat} == mem_addr[31:2];
    assign hit = returned_word || |match;
    wire [31:0] selected;
    generate if (WAYS == 1) begin: direct assign selected = way_data[0]; end
    else begin: associative assign selected = match[0] ? way_data[0] : way_data[1]; end
    endgenerate
    assign load_data = returned_word ? rdata : selected;
endmodule
