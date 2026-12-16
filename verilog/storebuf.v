// storebuf.v —— 8 项 store buffer（写穿队列）
// MEM 拍的 store 压入；按 FIFO 顺序向 AXI 发 AW/W（背靠背，每拍可发一项），
// 收到 B 后弹出。bready 常 1，响应按序返回，因此每收到一个 bvalid 弹一项。
// chk_line：检查是否有任何未弹出项落在同一 128B sector（供 d-cache 填充门控）。
module storebuf (
    input  wire        clk,
    input  wire        reset,
    input  wire        push,
    input  wire [31:0] push_addr,   // 4 字节对齐地址
    input  wire [31:0] push_data,   // 已按字节 lane 摆好的数据
    input  wire [3:0]  push_strb,
    output wire        full,
    input  wire [27:0] chk_line,    // addr[31:4]
    output reg         chk_clear,
    output reg  [31:0] awaddr,
    output reg         awvalid,
    input  wire        awready,
    output reg  [31:0] wdata,
    output reg  [3:0]  wstrb,
    output reg         wvalid,
    input  wire        wready,
    input  wire        bvalid
);
    parameter DEPTH = 8;
    localparam IDXW = (DEPTH <= 1) ? 1 : $clog2(DEPTH);
    localparam PTRW = IDXW + 1;

    reg [31:0] addr_q [0:DEPTH-1];
    reg [31:0] data_q [0:DEPTH-1];
    reg [3:0]  strb_q [0:DEPTH-1];
    reg [PTRW-1:0] head, tail, issue;   // 多 1 位用于计数
    reg        issuing;

    wire [PTRW-1:0] cnt = tail - head;
    assign full = (cnt == DEPTH);

    reg [DEPTH-1:0] resident;
    always @(posedge clk) begin
        if (reset) resident <= 0;
        else begin
            if (bvalid) resident[head[IDXW-1:0]] <= 0;
            if (push) resident[tail[IDXW-1:0]] <= 1;
        end
    end
    integer k;
    always @* begin
        chk_clear = 1;
        for (k=0; k<DEPTH; k=k+1)
            if (resident[k] && addr_q[k][31:7]==chk_line[27:3]) chk_clear = 0;
    end

    wire issue_done = issuing &&
                      (!awvalid || (awvalid && awready)) &&
                      (!wvalid  || (wvalid  && wready));

    wire [PTRW-1:0] start_i = issuing ? issue + 1'b1 : issue;
    // 可启动：队列中还有未发射项，或本拍正好多压入一项
    wire       start   = (issuing && !issue_done) ? 1'b0
                       : (start_i != tail) || push;
    // 启动项数据：start_i==tail 表示就是本拍 push 的项（尚未写入队列）
    wire [31:0] start_addr = (start_i == tail) ? push_addr : addr_q[start_i[IDXW-1:0]];
    wire [31:0] start_data = (start_i == tail) ? push_data : data_q[start_i[IDXW-1:0]];
    wire [3:0]  start_strb = (start_i == tail) ? push_strb : strb_q[start_i[IDXW-1:0]];

    always @(posedge clk) begin
        if (reset) begin
            head    <= {PTRW{1'b0}};
            tail    <= {PTRW{1'b0}};
            issue   <= {PTRW{1'b0}};
            issuing <= 1'b0;
            awvalid <= 1'b0;
            wvalid  <= 1'b0;
        end else begin
            if (bvalid) head <= head + 1'b1;
            if (push) begin
                addr_q[tail[IDXW-1:0]] <= push_addr;
                data_q[tail[IDXW-1:0]] <= push_data;
                strb_q[tail[IDXW-1:0]] <= push_strb;
                tail <= tail + 1'b1;
            end
            if (issuing && !issue_done) begin
                if (awvalid && awready) awvalid <= 1'b0;
                if (wvalid && wready)  wvalid  <= 1'b0;
            end else begin
                if (issuing) issue <= issue + 1'b1;   // 当前项发完，推进
                if (start) begin
                    issuing <= 1'b1;
                    awvalid <= 1'b1;
                    awaddr  <= start_addr;
                    wvalid  <= 1'b1;
                    wdata   <= start_data;
                    wstrb   <= start_strb;
                end else begin
                    issuing <= 1'b0;
                    awvalid <= 1'b0;
                    wvalid  <= 1'b0;
                end
            end
        end
    end
endmodule
