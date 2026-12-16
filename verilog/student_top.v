// ============================================================================
// RV32IM: dual dispatch and retirement, unified issue queue, PRF and ROB.
// Fetch uses a two-slot target predictor, a speculative return stack and a ring.
// Stores reach memory only at retirement. A following load may overlap if
// its single-port SRAM bank differs. Rename checkpoints use synchronous RAM.
// ============================================================================

`include "verilog/params.vh"

module student_top (
    input  wire        clock,
    input  wire        reset,

    output wire [31:0] araddr,
    output wire        arvalid,
    input  wire        arready,
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    input  wire        rvalid,
    output wire        rready,

    output wire [31:0] awaddr,
    output wire        awvalid,
    input  wire        awready,
    output wire [31:0] wdata,
    output wire [3:0]  wstrb,
    output wire        wvalid,
    input  wire        wready,

    input  wire [1:0]  bresp,
    input  wire        bvalid,
    output wire        bready
);
    // ---------------- 操作码 ----------------
    localparam OP_LUI    = 7'b0110111;
    localparam OP_AUIPC  = 7'b0010111;
    localparam OP_JAL    = 7'b1101111;
    localparam OP_JALR   = 7'b1100111;
    localparam OP_BRANCH = 7'b1100011;
    localparam OP_LOAD   = 7'b0000011;
    localparam OP_STORE  = 7'b0100011;
    localparam OP_OPIMM  = 7'b0010011;
    localparam OP_OP     = 7'b0110011;

    localparam ALU_ADD = 4'd0, ALU_SUB = 4'd1, ALU_SLL = 4'd2, ALU_SLT = 4'd3,
               ALU_SLTU = 4'd4, ALU_XOR = 4'd5, ALU_SRL = 4'd6, ALU_SRA = 4'd7,
               ALU_OR  = 4'd8, ALU_AND = 4'd9, ALU_PASSB = 4'd10;

    // ==================== 可配置微架构参数 ====================
    parameter ISSUE_WIDTH = `CPU_ISSUE_WIDTH;      // 发射宽度：1 或 2
    parameter ROB_DEPTH   = `CPU_ROB_DEPTH;     // ROB 有效深度：16/32
    parameter PRF_SIZE    = `CPU_PRF_SIZE;     // 可分配物理寄存器数：64/96/128
    parameter RS_DEPTH    = `CPU_RS_DEPTH;     // number of physical reservation stations
    parameter MOB_DEPTH   = `CPU_MOB_DEPTH;     // MOB 有效深度：8/16
    parameter Q_DEPTH     = `CPU_Q_DEPTH;      // 2 to 7 entries in an eight-slot ring
    parameter ICACHE_LINES = `CPU_ICACHE_LINES;   // I-Cache 行数
    parameter DCACHE_LINES = `CPU_DCACHE_LINES;  // D-Cache 行数
    parameter ICACHE_WAYS  = `CPU_ICACHE_WAYS;     // I-Cache 相联度
    parameter DCACHE_WAYS  = `CPU_DCACHE_WAYS;     // D-Cache 相联度
    parameter STORE_BUF_DEPTH = `CPU_STORE_BUF_DEPTH;  // Store Buffer 深度

    localparam RSN = RS_DEPTH;            // 物理 RS 槽位数
    localparam ROBN = 32;           // 物理 ROB 槽位数
    localparam MOBN = 16;           // 物理 MOB 槽位数
    localparam FATN = 24;           // fully associative prediction entries
    localparam ISSUE2 = (ISSUE_WIDTH >= 2);

    function [31:0] load_extend;
        input [31:0] word;
        input [2:0]  f3;
        input [1:0]  a;
        reg [4:0] sh;
        begin
            sh = {a, 3'b000};
            case (f3)
                3'b000:  load_extend = {{24{word[sh+7]}},  word[sh +: 8]};
                3'b001:  load_extend = {{16{word[sh+15]}}, word[sh +: 16]};
                3'b010:  load_extend = word;
                3'b100:  load_extend = {24'b0, word[sh +: 8]};
                3'b101:  load_extend = {16'b0, word[sh +: 16]};
                default: load_extend = word;
            endcase
        end
    endfunction

    function is_young;
        input [4:0] tag, br, tl;
        reg [4:0] d, r;
        begin
            d = tag - br;
            r = tl - br;
            is_young = (d != 5'd0) && (d < r);
        end
    endfunction

    // 译码宏（对任意指令字）
    `define DECODE(pref, iw) \
        wire [6:0] pref``_op  = iw[6:0]; \
        wire [2:0] pref``_f3  = iw[14:12]; \
        wire [6:0] pref``_f7  = iw[31:25]; \
        wire [4:0] pref``_rs1 = iw[19:15]; \
        wire [4:0] pref``_rs2 = iw[24:20]; \
        wire [4:0] pref``_rd  = iw[11:7]; \
        wire pref``_lui    = (pref``_op == OP_LUI); \
        wire pref``_auipc  = (pref``_op == OP_AUIPC); \
        wire pref``_jal    = (pref``_op == OP_JAL); \
        wire pref``_jalr   = (pref``_op == OP_JALR); \
        wire pref``_branch = (pref``_op == OP_BRANCH); \
        wire pref``_load   = (pref``_op == OP_LOAD); \
        wire pref``_store  = (pref``_op == OP_STORE); \
        wire pref``_opimm  = (pref``_op == OP_OPIMM); \
        wire pref``_opr    = (pref``_op == OP_OP); \
        wire pref``_mext   = pref``_opr && (pref``_f7 == 7'b0000001); \
        wire pref``_mem    = pref``_load || pref``_store; \
        wire [31:0] pref``_imm = \
            (pref``_lui || pref``_auipc) ? {iw[31:12], 12'b0} : \
            pref``_jal    ? {{12{iw[31]}}, iw[19:12], iw[20], iw[30:21], 1'b0} : \
            pref``_branch ? {{20{iw[31]}}, iw[7], iw[30:25], iw[11:8], 1'b0} : \
            pref``_store  ? {{20{iw[31]}}, iw[31:25], iw[11:7]} : \
                            {{20{iw[31]}}, iw[31:20]}; \
        wire pref``_regwrite = pref``_lui || pref``_auipc || pref``_jal || pref``_jalr || \
                               pref``_load || pref``_opimm || pref``_opr; \
        wire pref``_srcb_imm = pref``_lui || pref``_auipc || pref``_opimm || pref``_load || pref``_store; \
        wire pref``_srca_pc  = pref``_auipc; \
        wire pref``_has_pdst = pref``_regwrite && (pref``_rd != 5'd0); \
        wire pref``_s1_need  = !pref``_lui && !pref``_auipc && !pref``_jal; \
        wire pref``_s2_need  = pref``_opr || pref``_branch || pref``_store; \
        wire pref``_call = (pref``_jal || pref``_jalr) && (pref``_rd == 5'd1); \
        wire pref``_ret  = pref``_jalr && (pref``_rs1 == 5'd1) && (pref``_rd == 5'd0);

    function [3:0] aluop_of;
        input [31:0] iw;
        begin
            if (iw[6:0] == OP_LUI) aluop_of = ALU_PASSB;
            else if (iw[6:0] == OP_AUIPC || iw[6:0] == OP_JAL || iw[6:0] == OP_JALR ||
                     iw[6:0] == OP_LOAD || iw[6:0] == OP_STORE) aluop_of = ALU_ADD;
            else if (iw[6:0] == OP_OPIMM) begin
                case (iw[14:12])
                    3'b000:  aluop_of = ALU_ADD;
                    3'b010:  aluop_of = ALU_SLT;
                    3'b011:  aluop_of = ALU_SLTU;
                    3'b100:  aluop_of = ALU_XOR;
                    3'b110:  aluop_of = ALU_OR;
                    3'b111:  aluop_of = ALU_AND;
                    3'b001:  aluop_of = ALU_SLL;
                    default: aluop_of = iw[30] ? ALU_SRA : ALU_SRL;
                endcase
            end else if (iw[6:0] == OP_OP && iw[31:25] != 7'b0000001) begin
                case (iw[14:12])
                    3'b000:  aluop_of = iw[30] ? ALU_SUB : ALU_ADD;
                    3'b001:  aluop_of = ALU_SLL;
                    3'b010:  aluop_of = ALU_SLT;
                    3'b011:  aluop_of = ALU_SLTU;
                    3'b100:  aluop_of = ALU_XOR;
                    3'b101:  aluop_of = iw[30] ? ALU_SRA : ALU_SRL;
                    3'b110:  aluop_of = ALU_OR;
                    default: aluop_of = ALU_AND;
                endcase
            end else aluop_of = ALU_ADD;
        end
    endfunction

    // ==================== 分支预测器表项 ====================
    localparam BT_BR  = 2'd0;
    localparam BT_JMP = 2'd1;
    localparam BT_RET = 2'd2;

    // Fetch target table
    reg [31:0] preceding_pc [0:FATN-1];
    reg [31:0] fat_pc [0:FATN-1];
    reg [31:0] fat_target [0:FATN-1];
    reg [1:0]  fat_type [0:FATN-1];
    reg [FATN-1:0] fat_valid;
    reg [4:0]  fat_rr;
    reg [FATN-1:0] confident;

    reg [31:0] pc_f;

    wire [FATN-1:0] fat_match1, fat_match2;
    genvar gi;
    generate
        for (gi = 0; gi < FATN; gi = gi + 1) begin : g_fat
            assign fat_match1[gi] = fat_valid[gi] && !target_write[gi] && (fat_pc[gi] == pc_f);
            assign fat_match2[gi] = fat_valid[gi] && !target_write[gi] && (preceding_pc[gi] == pc_f);
        end
    endgenerate

    integer fi;
    reg [31:0] fat1_target, fat2_target;
    reg [1:0]  fat1_type, fat2_type;
    always @(*) begin
        fat1_target = 32'b0; fat1_type = 2'b0;
        fat2_target = 32'b0; fat2_type = 2'b0;
        for (fi = FATN-1; fi >= 0; fi = fi - 1) begin
            fat1_target = fat1_target | ({32{fat_match1[fi]}} & fat_target[fi]);
            fat1_type = fat1_type | ({2{fat_match1[fi]}} & fat_type[fi]);
            fat2_target = fat2_target | ({32{fat_match2[fi]}} & fat_target[fi]);
            fat2_type = fat2_type | ({2{fat_match2[fi]}} & fat_type[fi]);
        end
    end

    // Speculative return stack
    reg [31:0] ras [0:15];
    reg [4:0] ras_sp;
    reg [4:0] saved_sp [0:7];
    wire        commit0, commit1;
    wire [4:0]  rh  = rob_head[4:0];
    wire [4:0]  rh1 = rob_head[4:0] + 5'd1;
    reg [31:0] ras_top;
    integer rp;
    always @* begin
        ras_top = 0;
        for (rp=0;rp<16;rp=rp+1)
            ras_top = ras_top | ({32{ras_sp[3:0] == ((rp+1)%16)}} & ras[rp]);
    end

    // ==================== 取指队列 ====================
    reg [96:0] fetch_fifo[0:7];
    reg [7:0] head_mask;
    reg [2:0] fetch_tail;
    wire [31:0] q_pc[0:1], q_ins[0:1], q_iftg[0:1];
    wire q_ift[0:1];
    reg [96:0] slot0,slot1;
    integer fq;
    always @* begin
        slot0 = 0;
        slot1 = 0;
        for (fq=0; fq<8; fq=fq+1) begin
            slot0 = slot0 | ({97{head_mask[fq]}} & fetch_fifo[fq]);
            slot1 = slot1 | ({97{head_mask[(fq+7)%8]}} & fetch_fifo[fq]);
        end
    end
    assign {q_pc[0],q_ins[0],q_ift[0],q_iftg[0]} = slot0;
    assign {q_pc[1],q_ins[1],q_ift[1],q_iftg[1]} = slot1;
    reg [2:0]  q_cnt;

    // 在飞读（单 outstanding）
    reg        pend_v;
    reg        pend_m2;               // 取两个槽（f1,f2）
    reg [31:0] pend_pc;
    reg        pend_ift1, pend_ift2;
    reg [31:0] pend_iftg1, pend_iftg2;

    wire [31:0] ic_instr, ic_instr2;
    wire        ic_hit, ic_hit2, ic_busy;

    wire ic_miss  = pend_v && !ic_hit;
    wire front_stall = ic_miss || ic_busy;

    // Resolved branch inputs
    wire        iss0_fire;
    wire [31:0] iss0_pc;
    wire        iss0_is_cbranch, iss0_is_jalr, iss0_is_ret;
    wire        br0_taken;
    wire [31:0] resolve_target;

    wire br0_resolve   = iss0_fire && iss0_is_cbranch;
    wire jalr0_resolve = iss0_fire && iss0_is_jalr;
    // ==================== FAT 学习/失效（解析时） ====================
    reg         flush;
    reg [31:0] flush_target;
    reg [4:0]   flush_idx;

    wire pop_redirect;
    wire [31:0] pop_red_target, pop_red_pc;
    // A direct JAL can train from its verified queue entry. Training
    // need not wait for a free execution slot or a RAT allocation.
    wire learn_jump, learn_slot0;
    wire [31:0] jump_dest;
    reg train, train_taken;
    reg [31:0] train_pc, train_target;
    reg [1:0] train_kind;
    always @(posedge clock) begin
        train <= !reset && (learn_jump || jalr0_resolve || br0_resolve);
        train_pc <= learn_jump ? pop_red_pc : iss0_pc;
        train_taken <= learn_jump || jalr0_resolve || br0_taken;
        train_target <= learn_jump ? jump_dest : resolve_target;
        train_kind <= learn_jump ? BT_JMP : br0_resolve ? BT_BR : iss0_is_ret ? BT_RET : BT_JMP;
    end
    wire [FATN-1:0] training_hit;
    reg [FATN-1:0] target_write;
    reg [31:0] buffered_target, buffered_pc, buffered_before;
    reg [1:0] buffered_kind;
    always @(posedge clock) begin
        buffered_pc <= train_pc;
        buffered_before <= train_pc - 4;
        buffered_kind <= train_kind;
    end
    always @(posedge clock) buffered_target <= train_target;
    generate for (gi=0;gi<FATN;gi=gi+1) begin: update_target
        always @(posedge clock) begin
            target_write[gi] <= !reset && train && train_taken &&
                (training_hit[gi] || (!(|training_hit) && fat_rr==gi));
            if (target_write[gi]) begin
                fat_target[gi] <= buffered_target;
                fat_pc[gi] <= buffered_pc;
                preceding_pc[gi] <= buffered_before;
            end
        end
        assign training_hit[gi] = fat_valid[gi] && (target_write[gi] ? buffered_pc==train_pc : fat_pc[gi]==train_pc);
        always @(posedge clock) begin
            if (reset) fat_valid[gi] <= 0;
            else if (train) begin
                if (train_taken && (training_hit[gi] || (!(|training_hit) && fat_rr==gi))) begin


                    fat_type[gi] <= train_kind;
                    fat_valid[gi] <= 1;
                    confident[gi] <= training_hit[gi];
                end else if (!train_taken && training_hit[gi]) begin
                    fat_valid[gi] <= confident[gi];
                    confident[gi] <= 0;
                end
            end
        end
    end endgenerate
    always @(posedge clock) begin
        if (reset) fat_rr <= 0;
        else if (train && train_taken && (!(|training_hit) || training_hit[fat_rr]))
            fat_rr <= fat_rr == FATN-1 ? 0 : fat_rr + 1'b1;
    end

    // ==================== 取指：IF 级预测与读发射 ====================
    // FAT 对 pc_f / pc_f+4 各查一次
    wire pending1 = |target_write && buffered_pc == pc_f;
    wire f1_fat_taken = pending1 || |fat_match1;
    wire [31:0] f1_fat_target = pending1 ?
        (buffered_kind==BT_RET ? ras_top : buffered_target) :
        (fat1_type == BT_RET ? ras_top : fat1_target);
    wire pending2 = |target_write && buffered_before == pc_f;
    wire f2_fat_taken = pending2 || |fat_match2;
    wire [31:0] f2_fat_target = pending2 ?
        (buffered_kind==BT_RET ? ras_top : buffered_target) :
        (fat2_type == BT_RET ? ras_top : fat2_target);

    // 队列空位（本拍弹出 + 本拍到货后）
    wire [1:0] pop_n;                 // 本拍弹出条数（0/1/2），后文定义
    // 数据到达（上一拍请求 hit）时入队
    wire        arrive    = pend_v && ic_hit;
    wire        arrive2   = arrive && pend_m2 && ic_hit2;
    wire [1:0]  arr_n     = arrive ? (arrive2 ? 2'd2 : 2'd1) : 2'd0;
    wire [3:0]  q_used    = {1'b0, q_cnt} + {2'b0, arr_n};
    wire [2:0]  q_space   = (q_used >= Q_DEPTH) ? 3'd0 : (Q_DEPTH - q_used);

    wire split_retry = arrive && pend_m2 && !ic_hit2;
    wire [1:0] fw_avail = 2'd2;

    wire [1:0] push_m = (q_space == 3'd0) ? 2'd0 :
                        f1_fat_taken ? 2'd1 :
                        (q_space == 3'd1) ? 2'd1 :
                        (ISSUE2 ? fw_avail : 2'd1);
    // 每拍都可以发新请求；上一拍请求的结果本拍到货
    wire can_issue_read = (push_m != 2'd0) && !ic_miss && !ic_busy && !split_retry;

    wire [31:0] pc_one = pc_f + 4;
    wire [31:0] pc_two = pc_f + 8;
    wire [31:0] pc_f_next = f1_fat_taken ? f1_fat_target :
                            (push_m == 2'd2 && f2_fat_taken) ? f2_fat_target :
                            push_m == 2 ? pc_two : pc_one;

    wire        icache_hold = front_stall;
    // ==================== 后端结构 ====================
    reg [6:0]  RAT  [0:31];
    wire [223:0] map_input, map_output;
    reg restoring;
    always @(posedge clock) restoring <= !reset && flush;
    reg [3:0]  snap_head, snap_tail;
    reg [31:0] prf  [0:PRF_SIZE-1];
    reg [PRF_SIZE-1:0] prf_ready;
    localparam FL_BITS = PRF_SIZE > 96 ? 7 : 6;
    reg [6:0]  fl [0:(1<<FL_BITS)-1];
    reg [7:0]  fl_head, fl_tail;

    // ROB
    reg        rob_done      [0:ROBN-1];
    reg [31:0] rob_pc        [0:ROBN-1];
    reg        rob_is_store  [0:ROBN-1];
    reg        rob_is_call   [0:ROBN-1];
    reg        rob_is_ret    [0:ROBN-1];
    reg        rob_pred_taken[0:ROBN-1];
    reg [4:0]  rob_rd        [0:ROBN-1];
    reg        rob_has_pdst  [0:ROBN-1];
    reg [6:0]  rob_pdst      [0:ROBN-1];
    reg [6:0]  rob_pold      [0:ROBN-1];
    reg [7:0]  rob_fl_head   [0:ROBN-1];
    reg [4:0]  rob_mob_tail  [0:ROBN-1];
    reg [5:0]  rob_next_tail [0:ROBN-1];
    reg [3:0]  rob_snap_idx  [0:ROBN-1];
    reg        rob_snap_val  [0:ROBN-1];
    reg [5:0]  rob_head, rob_tail;

    // One decoder for all the rollback fields in a ROB entry.
    reg [22:0] rewind_entry;
    integer rew;
    always @* begin
        rewind_entry = 0;
        for (rew=0; rew<ROBN; rew=rew+1)
            rewind_entry = rewind_entry | ({23{flush_idx==rew}} &
                  {rob_next_tail[rew],rob_fl_head[rew],rob_mob_tail[rew],rob_snap_idx[rew]});
    end
    wire [3:0] recovery_snap = rewind_entry[3:0];
    // Share a one-hot decode for each retirement slot.
    wire rob_done_c0;
    wire rob_is_store_c0;
    wire [6:0] rob_pold_c0;
    wire rob_has_pdst_c0;
    wire rob_snap_val_c0;
    reg [10:0] retire0;
    integer rj0;
    always @* begin
        retire0 = 0;
        for (rj0=0;rj0<ROBN;rj0=rj0+1)
            retire0 = retire0 | ({11{rh==rj0}} & {
                rob_done[rj0], rob_is_store[rj0], rob_pold[rj0], rob_has_pdst[rj0], rob_snap_val[rj0]});
    end
    assign {rob_done_c0, rob_is_store_c0, rob_pold_c0, rob_has_pdst_c0, rob_snap_val_c0} = retire0;
    wire rob_done_c1;
    wire rob_is_store_c1;
    wire [6:0] rob_pold_c1;
    wire rob_has_pdst_c1;
    wire rob_snap_val_c1;
    reg [10:0] retire1;
    integer rj1;
    always @* begin
        retire1 = 0;
        for (rj1=0;rj1<ROBN;rj1=rj1+1)
            retire1 = retire1 | ({11{rh1==rj1}} & {
                rob_done[rj1], rob_is_store[rj1], rob_pold[rj1], rob_has_pdst[rj1], rob_snap_val[rj1]});
    end
    assign {rob_done_c1, rob_is_store_c1, rob_pold_c1, rob_has_pdst_c1, rob_snap_val_c1} = retire1;
    wire        rob_nonempty = (rob_head != rob_tail);
    wire [5:0]  rob_cnt      = rob_tail - rob_head;
    wire        rob_full1    = (rob_cnt >= ROB_DEPTH - 2);   // 留 2 条位置
    wire        rob_full2    = (rob_cnt >= ROB_DEPTH - 3);

    // RS
    reg        rs_valid   [0:RSN-1];
    reg [4:0]  rs_tag     [0:RSN-1];
    reg [31:0] rs_pc      [0:RSN-1];
    reg [31:0] rs_imm     [0:RSN-1];
    reg [3:0]  rs_aluop   [0:RSN-1];
    reg        rs_srca_pc [0:RSN-1];
    reg        rs_srcb_imm[0:RSN-1];
    reg [2:0]  rs_f3      [0:RSN-1];
    reg        rs_is_load [0:RSN-1];
    reg        rs_is_store[0:RSN-1];
    reg        rs_is_branch[0:RSN-1];
    reg        rs_is_jalr [0:RSN-1];
    reg        rs_is_ret_r[0:RSN-1];
    reg        rs_is_mul  [0:RSN-1];
    reg        rs_is_div  [0:RSN-1];
    reg        rs_wb_pc4  [0:RSN-1];
    reg        rs_pred_taken [0:RSN-1];
    reg [31:0] rs_pred_target[0:RSN-1];
    reg [6:0]  rs_pdst    [0:RSN-1];
    reg        rs_has_pdst[0:RSN-1];
    reg [4:0]  rs_mob_ptr [0:RSN-1];
    reg [6:0]  rs_s1_tag  [0:RSN-1];
    reg        rs_s1_rdy  [0:RSN-1];
    reg [31:0] rs_s1_val  [0:RSN-1];
    reg [6:0]  rs_s2_tag  [0:RSN-1];
    reg        rs_s2_rdy  [0:RSN-1];
    reg [31:0] rs_s2_val  [0:RSN-1];

    wire [RSN-1:0] rs_valid_vec;
    genvar gv;
    generate
        for (gv = 0; gv < RSN; gv = gv + 1) begin : g_rsv
            assign rs_valid_vec[gv] = rs_valid[gv];
        end
    endgenerate
    reg [5:0] rs_used_cnt;
    wire [5:0] rs_free_cnt = RSN - rs_used_cnt;
    wire rs_full1 = (rs_used_cnt >= RS_DEPTH);
    wire rs_full2 = (rs_used_cnt >= RS_DEPTH - 1);

    // MOB
    reg [4:0]  mob_tag     [0:MOBN-1];
    reg        mob_is_store[0:MOBN-1];
    reg        mob_addr_rdy[0:MOBN-1];
    reg [31:0] mob_addr    [0:MOBN-1];
    reg [31:0] mob_data    [0:MOBN-1];
    reg [2:0]  mob_f3      [0:MOBN-1];
    reg [4:0]  mob_head, mob_tail;

    wire        mob_nonempty = (mob_head != mob_tail);
    wire [4:0]  mob_cnt      = mob_tail - mob_head;
    wire        mob_full     = (mob_cnt >= MOB_DEPTH);

    // ==================== CDB ====================
    wire        cdbA_valid, cdbA_has;
    wire [6:0]  cdbA_pdst;
    wire [4:0]  cdbA_tag;
    wire [31:0] cdbA_val;
    wire        cdbB_valid, cdbB_has;
    wire [6:0]  cdbB_pdst;
    wire [4:0]  cdbB_tag;
    wire [31:0] cdbB_val;
    wire        cdb1_valid, cdb1_has;
    wire [6:0]  cdb1_pdst;
    wire [4:0]  cdb1_tag;
    wire [31:0] cdb1_val;

    // ==================== LSU 早期声明（供 issue 选择引用） ====================
    wire [31:0] dc_word;
    wire         dc_hit, dc_fill_clash;
    wire         dc_req, ic_req;
    wire [31:0]  dc_ar_addr, ic_ar_addr;
    wire         dc_ar_valid, ic_ar_valid;
    wire         dc_last_r, ic_last_r;
    wire         sb_full, sb_clear;

    reg        ld_mem_valid;
    reg [4:0]  ld_mem_tag;
    reg [6:0]  ld_mem_pdst;
    reg        ld_mem_has;
    reg [2:0]  ld_mem_f3;

    reg [31:0] mem_addr_r;


    wire ld_resolved = ld_mem_valid && dc_hit;
    wire [31:0] ld_ext = load_extend(dc_word,ld_mem_f3,mem_addr_r[1:0]);

    // ==================== pop（dispatch）译码与预测复核 ====================
    wire [31:0] iw0 = q_ins[0];
    wire [31:0] iw1 = q_ins[1];
    `DECODE(d0, iw0)
    `DECODE(d1, iw1)

    // slot0 的 ID 级预测
    wire q0_control = d0_jal || d0_ret;
    wire p0_pred_taken = q0_control || q_ift[0];
    wire [31:0] p0_pred_target = d0_ret ? ras_top : q_iftg[0];
    wire p0_mismatch = !q_ift[0] || q_iftg[0] != p0_pred_target;
    wire redir0_pre = (q_cnt > 3'd0) && q0_control && p0_mismatch && !flush;
    wire [31:0] redir0_target = p0_pred_target;
    wire redir0;
    wire eff0_taken  = p0_pred_taken;
    wire [31:0] eff0_target = p0_pred_target;

    // slot1 的 ID 级预测
    wire q1_control = d1_jal || d1_ret;
    wire p1_pred_taken = q1_control || q_ift[1];
    wire [31:0] p1_pred_target = d1_ret ? ras_top : q_iftg[1];
    wire p1_mismatch = !q_ift[1] || q_iftg[1] != p1_pred_target;
    wire redir1_pre = (q_cnt > 3'd1) && q1_control && p1_mismatch && !flush;
    wire [31:0] redir1_target = p1_pred_target;
    wire redir1;
    wire eff1_taken  = p1_pred_taken;
    wire [31:0] eff1_target = p1_pred_target;

    assign pop_redirect      = redir0 || redir1;
    assign pop_red_target    = redir0 ? redir0_target : redir1_target;
    assign learn_slot0 = q_cnt!=0 && d0_jal && !q_ift[0];
    assign learn_jump = learn_slot0 || (q_cnt>1 && d1_jal && !q_ift[1]);
    assign jump_dest = learn_slot0 ? q_iftg[0] : q_iftg[1];
    assign pop_red_pc        = learn_slot0 ? q_pc[0] : q_pc[1];

    // ==================== 后端资源 / pop 决策 ====================
    wire snap_full = (snap_head[2:0] == snap_tail[2:0]) &&
                     (snap_head[3] != snap_tail[3]);
    wire [6:0] fl_free = fl_tail - fl_head;

    wire dsp0_need_snap = d0_branch || d0_jalr;
    wire dsp1_need_snap = d1_branch || d1_jalr;
    wire [1:0] nmem  = {1'b0, d0_mem} + {1'b0, d1_mem};
    wire [1:0] npdst = {1'b0, d0_has_pdst} + {1'b0, d1_has_pdst};

    wire can0 = !restoring && (q_cnt > 3'd0) && !flush &&
                !rs_full1 && !rob_full1 &&
                (!d0_mem || !mob_full) &&
                (!dsp0_need_snap || !snap_full) &&
                (!d0_has_pdst || (fl_free >= 7'd1));
    wire can1_pre = ISSUE2 && can0 && (q_cnt > 3'd1) && !redir0_pre && !(dsp0_need_snap && dsp1_need_snap) &&
                !rs_full2 && !rob_full2 &&
                (mob_cnt + nmem <= MOB_DEPTH) &&
                (!dsp1_need_snap || !snap_full) &&
                (fl_free >= {5'b0, npdst});
    assign redir0 = redir0_pre && can0;
    assign redir1 = redir1_pre && can1_pre;
    // redir0：只弹 q0（q1 及以后作废）；redir1：q0/q1 都弹（q1 用纠正后的预测）；
    // 否则按资源弹 1 或 2 条
    assign pop_n = can1_pre ? 2'd2 : (can0 ? 2'd1 : 2'd0);
    wire can1 = (pop_n == 2'd2);
    wire dsp0_en = can0;
    wire dsp1_en = can1_pre;

    // ==================== 重命名（两槽） ====================
    reg [6:0] alloc0, alloc_second;
    integer flrow;
    wire [FL_BITS-1:0] free_next = fl_head[FL_BITS-1:0] + 1'b1;
    always @* begin
        alloc0 = 0;
        alloc_second = 0;
        for (flrow=0;flrow<(1<<FL_BITS);flrow=flrow+1) begin
            alloc0 = alloc0 | ({7{fl_head[FL_BITS-1:0]==flrow}} & fl[flrow]);
            alloc_second = alloc_second | ({7{free_next==flrow}} & fl[flrow]);
        end
    end
    wire [6:0] alloc1 = d0_has_pdst ? alloc_second : alloc0;

    // CDB 旁路匹配（dispatch 用）
    function [6:0] lookup_map;
        input [4:0] architectural;
        integer ar;
        begin
            lookup_map=0;
            for (ar=0;ar<32;ar=ar+1)
                lookup_map = lookup_map | ({7{architectural==ar}} & RAT[ar]);
        end
    endfunction
    wire [6:0] r0_s1 = lookup_map(d0_rs1);
    wire [6:0] r0_s2 = lookup_map(d0_rs2);
    wire       r1_s1_new = d0_has_pdst && (d1_rs1 == d0_rd);
    wire       r1_s2_new = d0_has_pdst && (d1_rs2 == d0_rd);
    wire [6:0] r1_s1 = r1_s1_new ? alloc0 : lookup_map(d1_rs1);
    wire [6:0] r1_s2 = r1_s2_new ? alloc0 : lookup_map(d1_rs2);

    reg wbA_en;
    reg [6:0] wbA_dst;
    reg [31:0] wbA_data;
    always @(posedge clock) begin
        wbA_en <= !reset && cdbA_valid && cdbA_has;
        wbA_dst <= cdbA_pdst;
        wbA_data <= cdbA_val;
        if (wbA_en) prf[wbA_dst] <= wbA_data;
    end
    reg wbB_en;
    reg [6:0] wbB_dst;
    reg [31:0] wbB_data;
    always @(posedge clock) begin
        wbB_en <= !reset && cdbB_valid && cdbB_has;
        wbB_dst <= cdbB_pdst;
        wbB_data <= cdbB_val;
        if (wbB_en) prf[wbB_dst] <= wbB_data;
    end
    reg wb1_en;
    reg [6:0] wb1_dst;
    reg [31:0] wb1_data;
    always @(posedge clock) begin
        wb1_en <= !reset && cdb1_valid && cdb1_has;
        wb1_dst <= cdb1_pdst;
        wb1_data <= cdb1_val;
        if (wb1_en) prf[wb1_dst] <= wb1_data;
    end
    function [31:0] pick_val;
        input [6:0] tag;
        input       dummy;
        integer pi;
        begin
            if (tag == 6'd0) pick_val = 32'b0;
            else if (cdbA_valid && cdbA_has && cdbA_pdst == tag) pick_val = cdbA_val;
            else if (cdbB_valid && cdbB_has && cdbB_pdst == tag) pick_val = cdbB_val;
            else if (cdb1_valid && cdb1_has && cdb1_pdst == tag) pick_val = cdb1_val;
            else if (wbA_en && wbA_dst == tag) pick_val = wbA_data;
            else if (wbB_en && wbB_dst == tag) pick_val = wbB_data;
            else if (wb1_en && wb1_dst == tag) pick_val = wb1_data;
            else begin
                pick_val = 0;
                for (pi=0; pi<PRF_SIZE; pi=pi+1)
                    pick_val = pick_val | ({32{tag==pi}} & prf[pi]);
            end
        end
    endfunction
    function pick_rdy;
        input [6:0] tag;
        begin
            pick_rdy = (tag == 6'd0) ||
                       (cdbA_valid && cdbA_has && cdbA_pdst == tag) ||
                       (cdbB_valid && cdbB_has && cdbB_pdst == tag) ||
                       (cdb1_valid && cdb1_has && cdb1_pdst == tag) ||
                       prf_ready[tag];
        end
    endfunction

    wire [6:0] pold0 = lookup_map(d0_rd);
    wire [6:0] pold1 = (d0_has_pdst && (d1_rd == d0_rd)) ? alloc0 : lookup_map(d1_rd);

    // RS 空槽选择（两个）
    wire [RSN-1:0] holes = ~rs_valid_vec;
    wire [RSN-1:0] free0 = holes & -holes;
    wire [RSN-1:0] free1;
    generate for (gv=0;gv<RSN;gv=gv+1) begin: second_hole
        wire [RSN-1:0] lower = holes & ((1<<gv)-1);
        assign free1[gv] = holes[gv] && |lower && !(|(lower & (lower-1'b1)));
    end endgenerate
    integer di;
    reg [4:0] rs_alloc0, rs_alloc1;
    always @(*) begin
        rs_alloc0 = 5'd0;
        rs_alloc1 = 5'd0;
        for (di = RSN-1; di >= 0; di = di - 1)
            if (!rs_valid[di]) rs_alloc0 = di[4:0];
        for (di = RSN-1; di >= 0; di = di - 1)
            if (!rs_valid[di] && (di[4:0] != rs_alloc0)) rs_alloc1 = di[4:0];
    end

    // ==================== issue 选择 ====================
    wire        ld_port_free;
    wire        div_done_bcast;
    wire [31:0] st_addr;
    wire st_go;
    wire leading_store = mob_is_store[mob_head[3:0]];
    wire [3:0] load_slot = mob_head[3:0] + leading_store;
    wire [RSN-1:0] cand0, cand1, candL;
    generate
        for (gv = 0; gv < RSN; gv = gv + 1) begin : g_cand
            wire mob_head_is_me = mob_cnt > leading_store &&
                                  !mob_is_store[load_slot] &&
                                  (mob_tag[load_slot] == rs_tag[gv]);
            wire rdy = rs_valid[gv] && rs_s1_rdy[gv] && rs_s2_rdy[gv];
            assign candL[gv] = rdy && rs_is_load[gv] && mob_head_is_me;
            assign cand0[gv] = rdy && !rs_is_load[gv] && !(rs_is_mul[gv] && div_done) &&
                               !(rs_is_div[gv] && div_busy);
            assign cand1[gv] = rdy && !rs_is_load[gv] && !rs_is_store[gv] &&
                               !rs_is_branch[gv] && !rs_is_jalr[gv] &&
                               !rs_is_mul[gv] && !rs_is_div[gv];
        end
    endgenerate

    wire [RSN-1:0] dedicated;
    generate for (gv=0;gv<RSN;gv=gv+1) begin: prefer_single_port
        assign dedicated[gv] = cand0[gv] && (rs_is_branch[gv] || rs_is_jalr[gv] ||
                rs_is_store[gv] || rs_is_mul[gv] || rs_is_div[gv]);
    end endgenerate
    wire [RSN-1:0] first_choices = |dedicated ? dedicated : cand0;
    integer ii;
    reg [4:0] iss0_idx, iss1_idx;
    always @(*) begin
        iss0_idx = 5'd0;
        for (ii = RSN-1; ii >= 0; ii = ii - 1)
            if (first_choices[ii]) iss0_idx = ii[4:0];
    end
    wire [RSN-1:0] pick_special = dedicated & -dedicated;
    wire [RSN-1:0] pick_regular = cand1 & -cand1;
    wire [RSN-1:0] grant0 = |dedicated ? pick_special : pick_regular;
    wire [RSN-1:0] cand1m = cand1;
    wire [RSN-1:0] grant1;
    generate for (gv=0;gv<RSN;gv=gv+1) begin: upper_priority
        assign grant1[gv] = cand1m[gv] && !(|(cand1m >> (gv+1)));
    end endgenerate
    wire [RSN-1:0] grantL = candL; // MOB tag uniquely identifies a live load
    always @(*) begin
        iss1_idx = 5'd0;
        for (ii = 0; ii < RSN; ii = ii + 1)
            if (cand1m[ii]) iss1_idx = ii[4:0];
    end
    // The two selectors run independently. Only a single ready ALU
    // can win both grants. Suppress its duplicate before writeback.
    assign iss0_fire = |cand0 && !flush && !mul_pending && !div_done_bcast;
    wire iss1_fire = ISSUE2 && !flush && |cand1 && !(iss0_fire && !(|dedicated) && !(|(cand1 & (cand1-1'b1))));
    wire issL_fire;

    // During recovery a variable number of rows are killed. Recount
    // before restarting dispatch, otherwise track only entry/exit events.
    always @(posedge clock) begin
        if (reset) rs_used_cnt <= 0;
        else if (restoring) rs_used_cnt <= $countones(rs_valid_vec) - iss0_fire - iss1_fire - issL_fire;
        else rs_used_cnt <= rs_used_cnt + pop_n - iss0_fire - iss1_fire - issL_fire;
    end

    // Mask the ready rows directly, then combine their fields.
    wire [31:0] port0_rs_pc;
    wire [4:0] port0_rs_tag;
    wire [31:0] port0_rs_imm;
    wire [3:0] port0_rs_aluop;
    wire port0_rs_srca_pc;
    wire port0_rs_srcb_imm;
    wire [2:0] port0_rs_f3;
    wire port0_rs_is_store;
    wire port0_rs_is_branch;
    wire port0_rs_is_jalr;
    wire port0_rs_is_ret_r;
    wire port0_rs_is_mul;
    wire port0_rs_is_div;
    wire port0_rs_wb_pc4;
    wire port0_rs_pred_taken;
    wire [31:0] port0_rs_pred_target;
    wire [6:0] port0_rs_pdst;
    wire port0_rs_has_pdst;
    wire [4:0] port0_rs_mob_ptr;
    wire [31:0] port0_rs_s1_val;
    wire [31:0] port0_rs_s2_val;
    reg [194:0] payload0;
    integer row0;
    always @* begin
        payload0 = 0;
        for (row0=0;row0<RSN;row0=row0+1) begin
            payload0 = payload0 | {
                {32{grant0[row0] && (rs_is_branch[row0] || rs_wb_pc4[row0] || rs_srca_pc[row0])}} & rs_pc[row0],
                {5{grant0[row0]}} & rs_tag[row0],
                {32{grant0[row0] && (rs_srcb_imm[row0] || rs_is_branch[row0] || rs_is_jalr[row0] || rs_is_store[row0])}} & rs_imm[row0],
                {4{grant0[row0]}} & rs_aluop[row0],
                grant0[row0] && rs_srca_pc[row0],
                grant0[row0] && rs_srcb_imm[row0],
                {3{grant0[row0]}} & rs_f3[row0],
                grant0[row0] && rs_is_store[row0],
                grant0[row0] && rs_is_branch[row0],
                grant0[row0] && rs_is_jalr[row0],
                grant0[row0] && rs_is_ret_r[row0],
                grant0[row0] && rs_is_mul[row0],
                grant0[row0] && rs_is_div[row0],
                grant0[row0] && rs_wb_pc4[row0],
                grant0[row0] && rs_pred_taken[row0],
                {32{grant0[row0] && rs_pred_taken[row0]}} & rs_pred_target[row0],
                {7{grant0[row0]}} & rs_pdst[row0],
                grant0[row0] && rs_has_pdst[row0],
                {5{grant0[row0]}} & rs_mob_ptr[row0],
                {32{grant0[row0]}} & rs_s1_val[row0],
                {32{grant0[row0] && (!rs_srcb_imm[row0] || rs_is_store[row0] || rs_is_branch[row0])}} & rs_s2_val[row0]};
        end
    end
    assign {port0_rs_pc,
            port0_rs_tag,
            port0_rs_imm,
            port0_rs_aluop,
            port0_rs_srca_pc,
            port0_rs_srcb_imm,
            port0_rs_f3,
            port0_rs_is_store,
            port0_rs_is_branch,
            port0_rs_is_jalr,
            port0_rs_is_ret_r,
            port0_rs_is_mul,
            port0_rs_is_div,
            port0_rs_wb_pc4,
            port0_rs_pred_taken,
            port0_rs_pred_target,
            port0_rs_pdst,
            port0_rs_has_pdst,
            port0_rs_mob_ptr,
            port0_rs_s1_val,
            port0_rs_s2_val} = payload0;
    wire [31:0] port1_rs_pc;
    wire [4:0] port1_rs_tag;
    wire [31:0] port1_rs_imm;
    wire [3:0] port1_rs_aluop;
    wire port1_rs_srca_pc;
    wire port1_rs_srcb_imm;
    wire port1_rs_wb_pc4;
    wire [6:0] port1_rs_pdst;
    wire port1_rs_has_pdst;
    wire [31:0] port1_rs_s1_val;
    wire [31:0] port1_rs_s2_val;
    reg [147:0] payload1;
    integer row1;
    always @* begin
        payload1 = 0;
        for (row1=0;row1<RSN;row1=row1+1)
            payload1 = payload1 | ({148{grant1[row1]}} & {
                ((rs_srca_pc[row1] || rs_wb_pc4[row1]) ? rs_pc[row1] : 32'b0),
                rs_tag[row1],
                (rs_srcb_imm[row1] ? rs_imm[row1] : 32'b0),
                rs_aluop[row1],
                rs_srca_pc[row1],
                rs_srcb_imm[row1],
                rs_wb_pc4[row1],
                rs_pdst[row1],
                rs_has_pdst[row1],
                rs_s1_val[row1],
                (rs_srcb_imm[row1] ? 32'b0 : rs_s2_val[row1])});
    end
    assign {port1_rs_pc,
            port1_rs_tag,
            port1_rs_imm,
            port1_rs_aluop,
            port1_rs_srca_pc,
            port1_rs_srcb_imm,
            port1_rs_wb_pc4,
            port1_rs_pdst,
            port1_rs_has_pdst,
            port1_rs_s1_val,
            port1_rs_s2_val} = payload1;
    wire [4:0] portL_rs_tag;
    wire [31:0] portL_rs_imm;
    wire [2:0] portL_rs_f3;
    wire [6:0] portL_rs_pdst;
    wire portL_rs_has_pdst;
    wire [31:0] portL_rs_s1_val;
    reg [79:0] payloadL;
    integer rowL;
    always @* begin
        payloadL = 0;
        for (rowL=0;rowL<RSN;rowL=rowL+1)
            payloadL = payloadL | ({80{grantL[rowL]}} & {
                rs_tag[rowL],
                rs_imm[rowL],
                rs_f3[rowL],
                rs_pdst[rowL],
                rs_has_pdst[rowL],
                rs_s1_val[rowL]});
    end
    assign {portL_rs_tag,
            portL_rs_imm,
            portL_rs_f3,
            portL_rs_pdst,
            portL_rs_has_pdst,
            portL_rs_s1_val} = payloadL;
    // port0 字段
    assign iss0_pc         = port0_rs_pc;
    wire [4:0]  iss0_tag   = port0_rs_tag;
    wire [31:0] iss0_imm   = port0_rs_imm;
    wire [3:0]  iss0_aluop = port0_rs_aluop;
    wire        iss0_srca_pc  = port0_rs_srca_pc;
    wire        iss0_srcb_imm = port0_rs_srcb_imm;
    wire [2:0]  iss0_f3    = port0_rs_f3;
    wire        iss0_is_store = port0_rs_is_store;
    assign      iss0_is_cbranch = port0_rs_is_branch;
    assign      iss0_is_jalr    = port0_rs_is_jalr;
    assign      iss0_is_ret     = port0_rs_is_jalr && port0_rs_is_ret_r;
    wire        iss0_is_mul  = port0_rs_is_mul;
    wire        iss0_is_div  = port0_rs_is_div;
    wire        iss0_wb_pc4  = port0_rs_wb_pc4;
    wire        iss0_pred_taken = port0_rs_pred_taken;
    wire [31:0] iss0_pred_target = port0_rs_pred_target;
    wire [6:0]  iss0_pdst  = port0_rs_pdst;
    wire        iss0_has_pdst = port0_rs_has_pdst;
    wire [4:0]  iss0_mob_ptr = port0_rs_mob_ptr;
    wire [31:0] iss0_op1 = port0_rs_s1_val;
    wire [31:0] iss0_op2 = port0_rs_s2_val;

    // port1 字段
    wire [31:0] iss1_pc    = port1_rs_pc;
    wire [4:0]  iss1_tag   = port1_rs_tag;
    wire [31:0] iss1_imm   = port1_rs_imm;
    wire [3:0]  iss1_aluop = port1_rs_aluop;
    wire        iss1_srca_pc  = port1_rs_srca_pc;
    wire        iss1_srcb_imm = port1_rs_srcb_imm;
    wire        iss1_wb_pc4  = port1_rs_wb_pc4;
    wire [6:0]  iss1_pdst  = port1_rs_pdst;
    wire        iss1_has_pdst = port1_rs_has_pdst;
    wire [31:0] iss1_op1 = port1_rs_s1_val;
    wire [31:0] iss1_op2 = port1_rs_s2_val;

    // load 通道字段
    wire [4:0]  issL_idx;
    reg  [4:0]  issL_idx_r;
    always @(*) begin
        issL_idx_r = 5'd0;
        for (ii = RSN-1; ii >= 0; ii = ii - 1)
            if (candL[ii]) issL_idx_r = ii[4:0];
    end
    assign issL_idx = issL_idx_r;
    wire [4:0]  issL_tag  = portL_rs_tag;
    wire [31:0] issL_imm  = portL_rs_imm;
    wire [2:0]  issL_f3   = portL_rs_f3;
    wire [6:0]  issL_pdst = portL_rs_pdst;
    wire        issL_has  = portL_rs_has_pdst;
    wire [31:0] issL_op1 = portL_rs_s1_val;

    // ==================== EX port0（0 拍组合） ====================
    // Select an operand locally before collecting the winning row.
    reg [31:0] alu0_a, alu0_b;
    integer ax;
    always @* begin
        alu0_a = 0;
        alu0_b = 0;
        for (ax=0;ax<RSN;ax=ax+1) begin
            alu0_a = alu0_a | ({32{grant0[ax]}} &
                     (rs_srca_pc[ax] ? rs_pc[ax] : rs_s1_val[ax]));
            alu0_b = alu0_b | ({32{grant0[ax]}} &
                     (rs_srcb_imm[ax] ? rs_imm[ax] : rs_s2_val[ax]));
        end
    end

    // Carry-select: compute both possible upper halves in parallel.
    function [31:0] arithmetic;
        input [31:0] left,right;
        input subtract;
        reg [16:0] low;
        reg [15:0] high0,high1;
        reg [31:0] adjusted;
        begin
            adjusted = right ^ {32{subtract}};
            low = {1'b0,left[15:0]} + {1'b0,adjusted[15:0]} + subtract;
            high0 = left[31:16] + adjusted[31:16];
            high1 = left[31:16] + adjusted[31:16] + 16'd1;
            arithmetic = {low[16] ? high1 : high0, low[15:0]};
        end
    endfunction

    function [31:0] alu_do;
        input [3:0]  op;
        input [31:0] a, b;
        begin
            case (op)
                ALU_ADD: alu_do = arithmetic(a,b,1'b0);
                ALU_SUB: alu_do = arithmetic(a,b,1'b1);

                ALU_SLL:   alu_do = a << b[4:0];
                ALU_SLT:   alu_do = ($signed(a) < $signed(b)) ? 32'd1 : 32'd0;
                ALU_SLTU:  alu_do = (a < b) ? 32'd1 : 32'd0;
                ALU_XOR:   alu_do = a ^ b;
                ALU_SRL:   alu_do = a >> b[4:0];
                ALU_SRA:   alu_do = $signed(a) >>> b[4:0];
                ALU_OR:    alu_do = a | b;
                ALU_AND:   alu_do = a & b;
                default:   alu_do = b;
            endcase
        end
    endfunction

    wire [31:0] alu0_res = alu_do(iss0_aluop, alu0_a, alu0_b);

    // A multiply reserves port A for its return. Sign extension is
    // independent for the two operands (MULHSU signs only the left).
    reg signed [32:0] mul_left, mul_right;
    reg mul_high, mul_pending;
    reg [4:0] mul_tag;
    reg [6:0] mul_dest;
    reg mul_has;
    wire signed [65:0] product = mul_left * mul_right;
    wire [31:0] mul_value = mul_high ? product[63:32] : product[31:0];
    always @(posedge clock) begin
        mul_pending <= !reset && iss0_fire && iss0_is_mul;
        if (iss0_fire && iss0_is_mul) begin
            mul_left <= {iss0_op1[31] && iss0_f3[1:0]!=3,iss0_op1};
            mul_right <= {iss0_op2[31] && !iss0_f3[1],iss0_op2};
            mul_high <= |iss0_f3[1:0];
            mul_tag <= iss0_tag;
            mul_dest <= iss0_pdst;
            mul_has <= iss0_has_pdst;
        end
    end
    wire [31:0] iss0_result = iss0_wb_pc4 ? iss0_pc + 4 : alu0_res;

    // port0 分支解析
    reg br0_taken_c;
    always @(*) begin
        case (iss0_f3)
            3'b000:  br0_taken_c = (iss0_op1 == iss0_op2);
            3'b001:  br0_taken_c = (iss0_op1 != iss0_op2);
            3'b100:  br0_taken_c = ($signed(iss0_op1) <  $signed(iss0_op2));
            3'b101:  br0_taken_c = ($signed(iss0_op1) >= $signed(iss0_op2));
            3'b110:  br0_taken_c = (iss0_op1 <  iss0_op2);
            3'b111:  br0_taken_c = (iss0_op1 >= iss0_op2);
            default: br0_taken_c = 1'b0;
        endcase
    end
    assign br0_taken = br0_taken_c;
    wire        resolve_taken = iss0_is_jalr || (iss0_is_cbranch && br0_taken_c);
    wire [31:0] actual_target = iss0_is_jalr ? ((iss0_op1 + iss0_imm) & 32'hfffffffe)
                                             : (iss0_pc + iss0_imm);
    assign resolve_target = actual_target;
    wire resolve = iss0_fire && (iss0_is_cbranch || iss0_is_jalr);
    always @(posedge clock) begin
        flush <= !reset && !flush && resolve &&
               (resolve_taken != iss0_pred_taken ||
                (resolve_taken && actual_target != iss0_pred_target));
        flush_target <= resolve_taken ? actual_target : iss0_pc + 4;
        flush_idx <= iss0_tag;
    end

    // ==================== EX port1 ====================
    wire [31:0] alu1_a = iss1_srca_pc ? iss1_pc : iss1_op1;
    wire [31:0] alu1_b = iss1_srcb_imm ? iss1_imm : iss1_op2;
    wire [31:0] alu1_res = alu_do(iss1_aluop, alu1_a, alu1_b);
    wire [31:0] iss1_result = iss1_wb_pc4 ? (iss1_pc + 32'd4) : alu1_res;

    // ==================== 除法 ====================
    wire        div_busy, div_done;
    wire [31:0] div_result;
    reg  [4:0]  div_tag;
    reg  [6:0]  div_pdst;
    reg         div_has;
    reg         div_squash;
    reg         div_spec_r;
    reg  [31:0] div_spec_res_r;
    reg         div_done_r;
    reg  [31:0] div_result_r;

    wire div_zero = (iss0_op2 == 32'b0);
    wire div_ovf  = !iss0_f3[0] && (iss0_op1 == 32'h80000000) && (iss0_op2 == 32'hffffffff);
    wire div_special = div_zero || div_ovf;
    wire [31:0] div_spec_res = div_zero ? (iss0_f3[1] ? iss0_op1 : 32'hffffffff)
                                        : (iss0_f3[1] ? 32'b0 : 32'h80000000);
    wire div_start = iss0_fire && iss0_is_div;

    assign div_done_bcast = div_done_r && !div_squash;

    divider u_div (
        .clk(clock), .reset(reset),
        .start(div_start), .a(iss0_op1), .b(iss0_op2), .op(iss0_f3[1:0]),
        .busy(div_busy), .done(div_done), .result(div_result)
    );

    always @(posedge clock) begin
        if (reset) begin
            div_squash <= 1'b0;
            div_done_r <= 1'b0;
        end else begin
            if (div_start) begin
                div_tag        <= iss0_tag;
                div_pdst       <= iss0_pdst;
                div_has        <= iss0_has_pdst;
                div_spec_r     <= div_special;
                div_spec_res_r <= div_spec_res;
                div_squash     <= 1'b0;
            end
            if (div_done) begin
                if (!div_squash) begin
                    div_done_r   <= 1'b1;
                    div_result_r <= div_spec_r ? div_spec_res_r : div_result;
                end
                div_squash <= 1'b0;
            end else if (div_done_r) begin
                div_done_r <= 1'b0;
            end
            if (flush && (div_busy || div_done || div_done_r) &&
                is_young(div_tag, flush_idx, rob_tail[4:0])) begin
                div_squash <= 1'b1;
                div_done_r <= 1'b0;
            end
        end
    end
    wire div_cdb_squash = div_done_bcast && flush &&
                          is_young(div_tag, flush_idx, rob_tail[4:0]);

    // ==================== CDBA / CDBB ====================
    wire iss0_uses_cdb = !iss0_is_mul && !iss0_is_store && !iss0_is_cbranch && !iss0_is_div;
    assign cdbA_valid = mul_pending || (iss0_fire && iss0_uses_cdb) || (div_done_bcast && !div_cdb_squash);
    assign cdbA_tag   = mul_pending ? mul_tag : div_done_bcast ? div_tag  : iss0_tag;
    assign cdbA_pdst  = mul_pending ? mul_dest : div_done_bcast ? div_pdst : iss0_pdst;
    assign cdbA_has   = mul_pending ? mul_has : div_done_bcast ? div_has  : iss0_has_pdst;
    assign cdbA_val   = mul_pending ? mul_value : div_done_bcast ? div_result_r : iss0_result;

    assign cdbB_valid = iss1_fire;
    assign cdbB_tag   = iss1_tag;
    assign cdbB_pdst  = iss1_pdst;
    assign cdbB_has   = iss1_has_pdst;
    assign cdbB_val   = iss1_result;

    // ==================== LSU / d-cache 接口 ====================
    wire ld_kill     = flush && ld_mem_valid &&
                       is_young(ld_mem_tag, flush_idx, rob_tail[4:0]);

    // A retiring store can share the cycle with one other instruction
    wire [3:0] mh  = mob_head[3:0];
    wire head_store_rdy = rob_nonempty && rob_done_c0 && rob_is_store_c0 &&
                          mob_nonempty && mob_is_store[mh] &&
                          (mob_tag[mh] == rh) && mob_addr_rdy[mh];
    wire store_after_alu = ISSUE2 && commit0 && rob_cnt >= 2 && rob_done_c1 &&
                           rob_is_store_c1 && mob_nonempty && mob_is_store[mh] &&
                           mob_tag[mh] == rh1 && mob_addr_rdy[mh];
    assign st_go = !flush && (head_store_rdy || store_after_alu) && !sb_full && !dc_fill_clash &&
                 (!ld_mem_valid || ld_resolved);
    wire dc_store_wr = st_go;
    wire sb_push     = st_go;
    wire st_commit_done = st_go;

    // Decode once per entry; avoid broadcasting a binary index to
    // every bit of every pair of rows in a wide mux tree.
    reg [66:0] store_entry;
    integer mi;
    always @* begin
        store_entry = 0;
        for (mi=0; mi<MOBN; mi=mi+1)
            store_entry = store_entry | ({67{mh==mi}} &
                          {mob_f3[mi],mob_data[mi],mob_addr[mi]});
    end
    wire [2:0] st_f3 = store_entry[66:64];
    wire [31:0] st_data = store_entry[63:32];
    assign st_addr = store_entry[31:0];
    wire [31:0] st_w32  = (st_f3 == 3'b000) ? {4{st_data[7:0]}} :
                          (st_f3 == 3'b001) ? {2{st_data[15:0]}} : st_data;
    wire [3:0]  st_strb = (st_f3 == 3'b000) ? (4'b0001 << st_addr[1:0]) :
                          (st_f3 == 3'b001) ? (4'b0011 << st_addr[1:0]) : 4'b1111;

    wire [31:0] ld_issue_addr = issL_op1 + issL_imm;
    assign issL_fire = |grantL && !flush && ld_port_free &&
        (!leading_store || (st_go && ld_issue_addr[4:2] != st_addr[4:2]));
    wire [31:0] dc_ex_addr = ld_issue_addr;
    wire mem_hold = ld_mem_valid && !ld_resolved;
    assign ld_port_free = !mem_hold;

    wire dc_miss = ld_mem_valid && !ld_kill && !dc_hit;

    assign cdb1_valid = ld_resolved && !ld_kill;
    assign cdb1_tag   = ld_mem_tag;
    assign cdb1_pdst  = ld_mem_pdst;
    assign cdb1_has   = ld_mem_has;
    assign cdb1_val   = ld_ext;

    always @(posedge clock) begin
        if (reset) begin
            mem_addr_r <= 32'b0;
        end else if (!mem_hold) begin
            mem_addr_r <= dc_ex_addr;
        end
    end

    always @(posedge clock) begin
        if (reset) begin
            ld_mem_valid <= 1'b0;
        end else begin
            if (ld_kill || ld_resolved) begin
                ld_mem_valid <= 1'b0;
            end
            if (issL_fire) begin
                ld_mem_valid <= 1'b1;
                ld_mem_tag   <= issL_tag;
                ld_mem_pdst  <= issL_pdst;
                ld_mem_has   <= issL_has;
                ld_mem_f3    <= issL_f3;
            end
        end
    end

    // In-order retirement
    wire cmt0_valid = rob_nonempty && rob_done_c0 && !rob_is_store_c0;
    wire cmt1_valid = (!flush || rh != flush_idx) && (rob_cnt >= 2) && rob_done_c1 && !rob_is_store_c1;
    assign commit0 = cmt0_valid;
    assign commit1 = ISSUE2 && (cmt0_valid || st_commit_done) && (cmt1_valid || (st_go && store_after_alu));
    wire [1:0] head_adv = commit1 ? 2'd2 :
                          (commit0 || st_commit_done) ? 2'd1 : 2'd0;

    // ==================== 顺序块 ====================
    // ---- RS ----
    wire [31:0] r0_s1_value = pick_val(r0_s1, 1'b0);
    wire [31:0] r0_s2_value = pick_val(r0_s2, 1'b0);
    wire [31:0] r1_s1_value = pick_val(r1_s1, 1'b0);
    wire [31:0] r1_s2_value = pick_val(r1_s2, 1'b0);
    integer ri;
    always @(posedge clock) begin
        if (reset) begin
            for (ri = 0; ri < RSN; ri = ri + 1) rs_valid[ri] <= 1'b0;
        end else begin
            for (ri = 0; ri < RSN; ri = ri + 1) begin
                // CDB 唤醒
                if (rs_valid[ri]) begin
                    if (!rs_s1_rdy[ri]) begin
                        if (cdbA_valid && cdbA_has && (cdbA_pdst == rs_s1_tag[ri])) begin
                            rs_s1_val[ri] <= cdbA_val; rs_s1_rdy[ri] <= 1'b1;
                        end else if (cdbB_valid && cdbB_has && (cdbB_pdst == rs_s1_tag[ri])) begin
                            rs_s1_val[ri] <= cdbB_val; rs_s1_rdy[ri] <= 1'b1;
                        end else if (cdb1_valid && cdb1_has && (cdb1_pdst == rs_s1_tag[ri])) begin
                            rs_s1_val[ri] <= cdb1_val; rs_s1_rdy[ri] <= 1'b1;
                        end
                    end
                    if (!rs_s2_rdy[ri]) begin
                        if (cdbA_valid && cdbA_has && (cdbA_pdst == rs_s2_tag[ri])) begin
                            rs_s2_val[ri] <= cdbA_val; rs_s2_rdy[ri] <= 1'b1;
                        end else if (cdbB_valid && cdbB_has && (cdbB_pdst == rs_s2_tag[ri])) begin
                            rs_s2_val[ri] <= cdbB_val; rs_s2_rdy[ri] <= 1'b1;
                        end else if (cdb1_valid && cdb1_has && (cdb1_pdst == rs_s2_tag[ri])) begin
                            rs_s2_val[ri] <= cdb1_val; rs_s2_rdy[ri] <= 1'b1;
                        end
                    end
                end
                // issue 出队
                if ((iss0_fire && (iss0_idx == ri[4:0])) ||
                    (iss1_fire && (iss1_idx == ri[4:0])) ||
                    (issL_fire && (issL_idx == ri[4:0])))
                    rs_valid[ri] <= 1'b0;
                // flush 杀年轻项
                if (flush && rs_valid[ri] &&
                    is_young(rs_tag[ri], flush_idx, rob_tail[4:0]))
                    rs_valid[ri] <= 1'b0;
                // dispatch 入队
                if (free0[ri]) begin
                    rs_valid[ri]    <= dsp0_en;
                    rs_tag[ri]      <= rob_tail[4:0];
                    if (d0_branch || d0_jal || d0_jalr || d0_srca_pc)
                        rs_pc[ri]       <= q_pc[0];
                    if (!d0_opr)
                        rs_imm[ri]      <= d0_imm;
                    rs_aluop[ri]    <= aluop_of(iw0);
                    rs_srca_pc[ri]  <= d0_srca_pc;
                    rs_srcb_imm[ri] <= d0_srcb_imm;
                    rs_f3[ri]       <= d0_f3;
                    rs_is_load[ri]  <= d0_load;
                    rs_is_store[ri] <= d0_store;
                    rs_is_branch[ri]<= d0_branch;
                    rs_is_jalr[ri]  <= d0_jalr;
                    rs_is_ret_r[ri] <= d0_ret;
                    rs_is_mul[ri]   <= d0_mext && !d0_f3[2];
                    rs_is_div[ri]   <= d0_mext &&  d0_f3[2];
                    rs_wb_pc4[ri]   <= d0_jal || d0_jalr;
                    rs_pred_taken[ri]  <= eff0_taken;
                    if (eff0_taken)
                        rs_pred_target[ri] <= eff0_target;
                    rs_pdst[ri]     <= alloc0;
                    rs_has_pdst[ri] <= d0_has_pdst;
                    rs_mob_ptr[ri]  <= mob_tail;
                    rs_s1_tag[ri]   <= r0_s1;
                    rs_s1_rdy[ri]   <= !d0_s1_need || pick_rdy(r0_s1);
                    rs_s1_val[ri]   <= r0_s1_value;
                    rs_s2_tag[ri]   <= r0_s2;
                    rs_s2_rdy[ri]   <= !d0_s2_need || pick_rdy(r0_s2);
                    rs_s2_val[ri]   <= r0_s2_value;
                end
                if (free1[ri]) begin
                    rs_valid[ri]    <= dsp1_en;
                    rs_tag[ri]      <= rob_tail[4:0] + 5'd1;
                    if (d1_branch || d1_jal || d1_jalr || d1_srca_pc)
                        rs_pc[ri]       <= q_pc[1];
                    if (!d1_opr)
                        rs_imm[ri]      <= d1_imm;
                    rs_aluop[ri]    <= aluop_of(iw1);
                    rs_srca_pc[ri]  <= d1_srca_pc;
                    rs_srcb_imm[ri] <= d1_srcb_imm;
                    rs_f3[ri]       <= d1_f3;
                    rs_is_load[ri]  <= d1_load;
                    rs_is_store[ri] <= d1_store;
                    rs_is_branch[ri]<= d1_branch;
                    rs_is_jalr[ri]  <= d1_jalr;
                    rs_is_ret_r[ri] <= d1_ret;
                    rs_is_mul[ri]   <= d1_mext && !d1_f3[2];
                    rs_is_div[ri]   <= d1_mext &&  d1_f3[2];
                    rs_wb_pc4[ri]   <= d1_jal || d1_jalr;
                    rs_pred_taken[ri]  <= eff1_taken;
                    if (eff1_taken)
                        rs_pred_target[ri] <= eff1_target;
                    rs_pdst[ri]     <= alloc1;
                    rs_has_pdst[ri] <= d1_has_pdst;
                    rs_mob_ptr[ri]  <= mob_tail + {4'b0, d0_mem};
                    rs_s1_tag[ri]   <= r1_s1;
                    rs_s1_rdy[ri]   <= !d1_s1_need || (!r1_s1_new && pick_rdy(r1_s1));
                    rs_s1_val[ri]   <= r1_s1_value;
                    rs_s2_tag[ri]   <= r1_s2;
                    rs_s2_rdy[ri]   <= !d1_s2_need || (!r1_s2_new && pick_rdy(r1_s2));
                    rs_s2_val[ri]   <= r1_s2_value;
                end
            end
        end
    end

    // ---- ROB ----
    // head/tail 与数据阵列分开，避免 flush 进入 ROB 数据 mux
    always @(posedge clock) begin
        if (reset)      rob_head <= 6'd0;
        else            rob_head <= rob_head + {4'b0, head_adv};
    end

    always @(posedge clock) begin
        if (reset)      rob_tail <= 6'd0;
        else if (flush) rob_tail <= rewind_entry[22:17];
        else            rob_tail <= rob_tail + {4'b0, pop_n};
    end

    always @(posedge clock) begin
        if (cdbA_valid) rob_done[cdbA_tag] <= 1'b1;
        if (cdbB_valid) rob_done[cdbB_tag] <= 1'b1;
        if (cdb1_valid) rob_done[cdb1_tag] <= 1'b1;
        if (iss0_fire && iss0_is_cbranch) rob_done[iss0_tag] <= 1'b1;
        if (iss0_fire && iss0_is_store)   rob_done[iss0_tag] <= 1'b1;
        // The circular ROB reserves two slots. Its tail and successor
        // are always free. Only advancing tail makes these records live.
        begin
            rob_done[rob_tail[4:0]]       <= 1'b0;
            rob_pc[rob_tail[4:0]]         <= q_pc[0];
            rob_is_store[rob_tail[4:0]]   <= d0_store;
            rob_is_call[rob_tail[4:0]]    <= d0_call;
            rob_is_ret[rob_tail[4:0]]     <= d0_ret;
            rob_pred_taken[rob_tail[4:0]] <= eff0_taken;
            rob_rd[rob_tail[4:0]]         <= d0_rd;
            rob_has_pdst[rob_tail[4:0]]   <= d0_has_pdst;
            rob_pdst[rob_tail[4:0]]       <= alloc0;
            rob_pold[rob_tail[4:0]]       <= pold0;
            rob_fl_head[rob_tail[4:0]]    <= fl_head + {6'b0, d0_has_pdst};
            rob_mob_tail[rob_tail[4:0]]   <= mob_tail + {4'b0, d0_mem};
            rob_next_tail[rob_tail[4:0]]  <= rob_tail + 6'd1;
            rob_snap_idx[rob_tail[4:0]]   <= snap_tail;
            rob_snap_val[rob_tail[4:0]]   <= dsp0_need_snap;
        end
        begin
            rob_done[rob_tail[4:0]+5'd1]       <= 1'b0;
            rob_pc[rob_tail[4:0]+5'd1]         <= q_pc[1];
            rob_is_store[rob_tail[4:0]+5'd1]   <= d1_store;
            rob_is_call[rob_tail[4:0]+5'd1]    <= d1_call;
            rob_is_ret[rob_tail[4:0]+5'd1]     <= d1_ret;
            rob_pred_taken[rob_tail[4:0]+5'd1] <= eff1_taken;
            rob_rd[rob_tail[4:0]+5'd1]         <= d1_rd;
            rob_has_pdst[rob_tail[4:0]+5'd1]   <= d1_has_pdst;
            rob_pdst[rob_tail[4:0]+5'd1]       <= alloc1;
            rob_pold[rob_tail[4:0]+5'd1]       <= pold1;
            rob_fl_head[rob_tail[4:0]+5'd1]    <= fl_head + {6'b0, d0_has_pdst} + {6'b0, d1_has_pdst};
            rob_mob_tail[rob_tail[4:0]+5'd1]   <= mob_tail + {4'b0, d0_mem} + {4'b0, d1_mem};
            rob_next_tail[rob_tail[4:0]+5'd1]  <= rob_tail + 6'd2;
            rob_snap_idx[rob_tail[4:0]+5'd1]   <= snap_tail;
            rob_snap_val[rob_tail[4:0]+5'd1]   <= dsp1_need_snap;
        end
    end

    wire checkpoint_write = (dsp0_en && dsp0_need_snap) || (dsp1_en && dsp1_need_snap);
    wire [31:0] pc_id_print = dsp1_en ? q_pc[1] : q_pc[0];
    // ---- RAT / 快照 ----
    integer ai;
    // The snapshot read overlaps redirection
    always @(posedge clock) begin
        if (reset) begin
            for (ai = 0; ai < 32; ai = ai + 1) RAT[ai] <= ai[6:0];
            snap_head <= 4'd0;
            snap_tail <= 4'd0;
        end else if (flush) begin

            snap_tail <= recovery_snap + 4'd1;
            snap_head <= snap_head + {3'b0, (commit0 && rob_snap_val_c0)} +
                                     {3'b0, (commit1 && rob_snap_val_c1)};
        end else begin
            snap_head <= snap_head + {3'b0, (commit0 && rob_snap_val_c0)} +
                                     {3'b0, (commit1 && rob_snap_val_c1)};
            if (dsp0_en && dsp0_need_snap) begin
                snap_tail <= snap_tail + 4'd1;
            end else if (dsp1_en && dsp1_need_snap) begin
                snap_tail <= snap_tail + 4'd1;
            end
            if (restoring)
                for (ai=0;ai<32;ai=ai+1) RAT[ai] <= map_output[7*ai+:7];
            if (dsp0_en && d0_has_pdst) RAT[d0_rd] <= alloc0;
            if (dsp1_en && d1_has_pdst) RAT[d1_rd] <= alloc1;
        end
    end

    // The queue is empty for at least one clock after redirection.
    // Use that cycle to restore all 32 renames from a synchronous RAM.
    generate for (gv=0;gv<32;gv=gv+1) begin: checkpoint_word
        assign map_input[7*gv+:7] =
            (!dsp0_need_snap && d1_has_pdst && d1_rd==gv) ? alloc1 :
            (d0_has_pdst && d0_rd==gv) ? alloc0 : RAT[gv];
    end endgenerate
    sram_fakeram #(.WIDTH(224),.DEPTH(8),.WRITE_GRANULARITY(224)) checkpoints (
        .clk(clock), .en(flush || checkpoint_write), .we(!flush), .wmask(1'b1),
        .addr(flush ? recovery_snap[2:0] : snap_tail[2:0]),
        .wdata(map_input),.rdata(map_output));

    // ---- 空闲列表 ----
    integer fi2;
    always @(posedge clock) begin
        if (reset) begin
            fl_head <= 8'd0;
            fl_tail <= PRF_SIZE - 32;
            for (fi2 = 0; fi2 < PRF_SIZE - 32; fi2 = fi2 + 1) fl[fi2] = 7'd32 + fi2[6:0];
        end else begin
            if (commit0 && rob_has_pdst_c0) begin
                fl[fl_tail[FL_BITS-1:0]] <= rob_pold_c0;
                fl_tail <= fl_tail + 7'd1 + {6'b0, (commit1 && rob_has_pdst_c1)};
            end else if (commit1 && rob_has_pdst_c1) begin
                fl[fl_tail[FL_BITS-1:0]] <= rob_pold_c1;
                fl_tail <= fl_tail + 7'd1;
            end
            if (commit0 && commit1 && rob_has_pdst_c0 && rob_has_pdst_c1)
                fl[fl_tail[FL_BITS-1:0] + 1'b1] <= rob_pold_c1;
            if (flush) fl_head <= rewind_entry[16:9];
            else fl_head <= fl_head + {5'b0, (dsp0_en && d0_has_pdst)} +
                                      {5'b0, (dsp1_en && d1_has_pdst)};
        end
    end

    // ---- PRF ----
    always @(posedge clock) begin
        if (reset) begin
            prf_ready <= {PRF_SIZE{1'b1}};
        end else begin
            if (cdbA_valid && cdbA_has) begin
                prf_ready[cdbA_pdst] <= 1'b1;
            end
            if (cdbB_valid && cdbB_has) begin
                prf_ready[cdbB_pdst] <= 1'b1;
            end
            if (cdb1_valid && cdb1_has) begin
                prf_ready[cdb1_pdst] <= 1'b1;
            end
            if (dsp0_en && d0_has_pdst) prf_ready[alloc0] <= 1'b0;
            if (dsp1_en && d1_has_pdst) prf_ready[alloc1] <= 1'b0;
        end
    end

    // ---- MOB ----
    wire [4:0] mob_snap = rewind_entry[8:4];
    wire [4:0] mob_dh   = mob_snap - mob_head;
    wire [4:0] mob_dt   = mob_tail - mob_head;
    wire       mob_snap_behind = (mob_dh > mob_dt);

    // mob_head / mob_tail 与 MOB 数组分开，避免 flush 作为整个数组的 mux 选择
    always @(posedge clock) begin
        if (reset)               mob_head <= 5'd0;
        else if (issL_fire)      mob_head <= mob_head + 5'd1 + st_go;
        else if (st_commit_done) mob_head <= mob_head + 5'd1;
    end

    always @(posedge clock) begin
        if (reset)     mob_tail <= 5'd0;
        else if (flush) mob_tail <= mob_snap_behind ? mob_head : mob_snap;
        else            mob_tail <= mob_tail + {3'b0, (dsp0_en && d0_mem)} +
                                             {3'b0, (dsp1_en && d1_mem)};
    end

    // MOB 数组写入不做 flush 选择；flush 回滚后落在 tail 之外的项会被后续覆盖
    always @(posedge clock) begin
        if (iss0_fire && iss0_is_store) begin
            mob_addr[iss0_mob_ptr[3:0]]     <= iss0_op1 + iss0_imm;
            mob_data[iss0_mob_ptr[3:0]]     <= iss0_op2;
            mob_f3[iss0_mob_ptr[3:0]]       <= iss0_f3;
            mob_addr_rdy[iss0_mob_ptr[3:0]] <= 1'b1;
        end
        if (dsp0_en && d0_mem) begin
            mob_tag[mob_tail[3:0]]      <= rob_tail[4:0];
            mob_is_store[mob_tail[3:0]] <= d0_store;
            mob_addr_rdy[mob_tail[3:0]] <= 1'b0;
        end
        if (dsp1_en && d1_mem) begin
            mob_tag[mob_tail[3:0] + {3'b0, d0_mem}]      <= rob_tail[4:0] + 5'd1;
            mob_is_store[mob_tail[3:0] + {3'b0, d0_mem}] <= d1_store;
            mob_addr_rdy[mob_tail[3:0] + {3'b0, d0_mem}] <= 1'b0;
        end
    end

    // Update the stack on dispatch and rewind its pointer on a flush
    wire [4:0] sp_mid = ras_sp + (dsp0_en && d0_call) - (dsp0_en && d0_ret);
    wire [4:0] sp_next = sp_mid + (dsp1_en && d1_call) - (dsp1_en && d1_ret);
    always @(posedge clock) begin
        if (reset) ras_sp <= 0;
        else if (flush) ras_sp <= saved_sp[recovery_snap[2:0]];
        else begin
            ras_sp <= sp_next;
            if (dsp0_en && d0_call) ras[ras_sp[3:0]] <= q_pc[0]+4;
            if (dsp1_en && d1_call) ras[sp_mid[3:0]] <= q_pc[1]+4;
            if (dsp0_en && dsp0_need_snap) saved_sp[snap_tail[2:0]] <= sp_mid;
            else if (dsp1_en && dsp1_need_snap) saved_sp[snap_tail[2:0]] <= sp_next;
        end
    end

    // ==================== 前端：pc_f / pend / 队列 ====================
    // 只有真正的预测不一致（pop_redirect）或 flush 才清空队列。
    // 正确预测的 taken 分支不再无条件清队列，避免取消已在飞的目标取指。
    wire q_clear = flush || pop_redirect;


    // Next fetch address in priority order
    always @(posedge clock) begin
        if (reset)                 pc_f <= 32'b0;
        else if (flush)            pc_f <= flush_target;
        else if (pop_redirect)     pc_f <= pop_red_target;
        else if (split_retry)      pc_f <= pend_pc + 4;
        else if (can_issue_read)   pc_f <= pc_f_next;
    end

    // A redirect only needs to invalidate the request. Its data bits
    // can still capture a speculative read without affecting the queue.
    always @(posedge clock) begin
        if (reset || q_clear) begin
            pend_v <= 0;
            q_cnt <= 0;
        end else begin
            pend_v <= can_issue_read || (pend_v && !arrive);
            q_cnt <= q_cnt - pop_n + arr_n;
        end
        if (can_issue_read) begin
            pend_pc <= pc_f;
            pend_m2 <= push_m == 2;
            pend_ift1 <= f1_fat_taken;
            pend_iftg1 <= f1_fat_target;
            pend_ift2 <= f2_fat_taken;
            pend_iftg2 <= f2_fat_target;
        end
    end
    // A direct jump has a fixed destination, so verify it at arrival.
    // The queue keeps the corrected target and whether IF already used it.
    function [96:0] pack_fetch;
        input [31:0] pc,ins;
        input taken;
        input [31:0] guess;
        reg [31:0] jump_to;
        begin
            jump_to = pc + {{12{ins[31]}},ins[19:12],ins[20],ins[30:21],1'b0};
            if (ins[6:0] == OP_JAL)
                pack_fetch = {pc,ins,taken && guess==jump_to,jump_to};
            else
                pack_fetch = {pc,ins,taken,guess};
        end
    endfunction
    // Enqueue into the vacant tail, regardless of the current dispatch
    // decision. An outstanding fetch already reserved its own slots.
    always @(posedge clock) begin
        if (reset || q_clear) begin
            head_mask <= 8'b1;
            fetch_tail <= 0;
        end else begin
            if (pop_n==1) head_mask <= {head_mask[6:0],head_mask[7]};
            if (pop_n==2) head_mask <= {head_mask[5:0],head_mask[7:6]};
            fetch_tail <= fetch_tail + arr_n;
        end
        if (arrive) fetch_fifo[fetch_tail] <= pack_fetch(pend_pc,ic_instr,pend_ift1,pend_iftg1);
        if (arrive2) fetch_fifo[fetch_tail+3'd1] <= pack_fetch(pend_pc+32'd4,ic_instr2,pend_ift2,pend_iftg2);
    end

    // ==================== icache / dcache / storebuf / AXI ====================
    icache #(.LINES(ICACHE_LINES), .WAYS(ICACHE_WAYS)) u_icache (
        .clk(clock), .reset(reset),
        .pc_f(pc_f), .pc_id(pend_v ? pend_pc : pc_f),
        .front_stall(icache_hold),
        .instr(ic_instr), .instr2(ic_instr2), .hit(ic_hit), .hit2(ic_hit2),
        .miss(ic_miss), .busy(ic_busy),
        .req(ic_req), .grant(ic_grant),
        .ar_addr(ic_ar_addr), .ar_valid(ic_ar_valid), .ar_ready(arready),
        .rdata(rdata), .rvalid(rvalid), .last_r(ic_last_r)
    );

    dcache #(.LINES(DCACHE_LINES), .WAYS(DCACHE_WAYS)) u_dcache (
        .clk(clock), .reset(reset),
        .ex_addr(dc_ex_addr), .mem_addr(mem_addr_r), .hold(mem_hold),
        .store_addr(st_addr), .store_wr(dc_store_wr),
        .store_wdata(st_w32), .store_wmask(st_strb),
        .hit(dc_hit), .load_data(dc_word),
        .miss(dc_miss), .fill_clash(dc_fill_clash), .sb_clear(sb_clear),
        .req(dc_req), .grant(dc_grant),
        .ar_addr(dc_ar_addr), .ar_valid(dc_ar_valid), .ar_ready(arready),
        .rdata(rdata), .rvalid(rvalid), .last_r(dc_last_r)
    );

    storebuf #(.DEPTH(STORE_BUF_DEPTH)) u_storebuf (
        .clk(clock), .reset(reset),
        .push(sb_push), .push_addr({st_addr[31:2], 2'b00}),
        .push_data(st_w32), .push_strb(st_strb),
        .full(sb_full),
        .chk_line(mem_addr_r[31:4]), .chk_clear(sb_clear),
        .awaddr(awaddr), .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(wstrb), .wvalid(wvalid), .wready(wready),
        .bvalid(bvalid)
    );

    // ==================== AXI 读仲裁 ====================
    reg [1:0] ar_owner;
    wire dc_grant, ic_grant;
    always @(posedge clock) begin
        if (reset) ar_owner <= 2'd0;
        else case (ar_owner)
            2'd0: if (dc_req)      ar_owner <= 2'd1;
                  else if (ic_req) ar_owner <= 2'd2;
            2'd1: if (dc_last_r)   ar_owner <= 2'd0;
            2'd2: if (ic_last_r)   ar_owner <= 2'd0;
            default: ar_owner <= 2'd0;
        endcase
    end
    assign dc_grant = (ar_owner == 2'd1);
    assign ic_grant = (ar_owner == 2'd2);

    assign araddr  = dc_grant ? dc_ar_addr : ic_ar_addr;
    assign arvalid = dc_grant ? dc_ar_valid : (ic_grant ? ic_ar_valid : 1'b0);
    // The instruction refill FSM consumes responses only after the final AR handshake.
    assign rready = dc_grant || (ic_grant && !ic_ar_valid);
    assign bready  = 1'b1;

`ifdef OOO_DEBUG
    integer c_cycles, c_retire, c_flush;
    initial begin c_cycles=0;c_retire=0;c_flush=0; end
    always @(posedge clock) if (!reset) begin
        c_cycles <= c_cycles + 1;
        if (commit0 || st_commit_done) c_retire <= c_retire + 1 + (commit1 ? 1 : 0);
        if (flush) begin
            c_flush <= c_flush + 1;
            $display("[FLUSH] cyc=%0d pc=%h taken=%d target=%h pt=%d ptgt=%h head=%0d tail=%0d fidx=%0d ntail=%0d fpc=%h", c_cycles, iss0_pc, resolve_taken, flush_target, iss0_pred_taken, iss0_pred_target, rob_head, rob_tail, flush_idx, rewind_entry[22:17], rob_pc[flush_idx[4:0]]);
        end
        if (commit0 && rob_has_pdst_c0)
            $display("[WB] pc=%h rd=%d val=%h", rob_pc[rh], rob_rd[rh], prf[rob_pdst[rh]]);
        if (commit1 && rob_has_pdst_c1)
            $display("[WB] pc=%h rd=%d val=%h", rob_pc[rh1], rob_rd[rh1], prf[rob_pdst[rh1]]);
        if (commit0 || st_commit_done) $display("[CMT] pc=%h", rob_pc[rh]);
        if (commit1) $display("[CMT] pc=%h", rob_pc[rh1]);
        if (awvalid && awready)
            $display("[ST] addr=%h data=%h strb=%b", awaddr, wdata, wstrb);
        if (awvalid && awready && awaddr == 32'h80000000)
            $display("[PERF] cycles=%0d retire=%0d flush=%0d", c_cycles, c_retire, c_flush);
        if (can_issue_read) $display("[RD] cyc=%0d pc=%h m=%0d", c_cycles, pc_f, push_m);
        if (arrive) $display("[ARR] cyc=%0d pc=%h m2=%d ins=%h", c_cycles, pend_pc, pend_m2, ic_instr);
        if (dsp0_en) $display("[POP] cyc=%0d pc=%h ins=%h n=%0d tail=%0d", c_cycles, q_pc[0], iw0, pop_n, rob_tail);
        if (c_cycles >= 1055 && c_cycles <= 1066) begin
            $display("[R10] cyc=%0d rat10=%0d dsp0=%d dsp1=%d d0rd=%0d d1rd=%0d a0=%0d a1=%0d flh=%0d", c_cycles, RAT[10], dsp0_en, dsp1_en, d0_rd, d1_rd, alloc0, alloc1, fl_head);
        end
        if (checkpoint_write) $display("[SNW] cyc=%0d slot=%0d a0=%0d", c_cycles, snap_tail, RAT[10]);
        if ((dsp0_en && d0_has_pdst && alloc0 == 6'd10) || (dsp1_en && d1_has_pdst && alloc1 == 6'd10))
            $display("[A10] cyc=%0d pc=%h", c_cycles, pc_id_print);
        if (commit0 && rob_pold_c0 == 6'd10) $display("[F10] cyc=%0d pc=%h", c_cycles, rob_pc[rh]);
        if (commit1 && rob_pold_c1 == 6'd10) $display("[F10] cyc=%0d pc=%h", c_cycles, rob_pc[rh1]);
        if ((dsp0_en && q_pc[0] == 32'h4c) || (dsp1_en && q_pc[1] == 32'h4c))
            $display("[XOR] cyc=%0d rat10=%0d rdy=%d", c_cycles, RAT[10], prf_ready[RAT[10]]);
        if (dsp1_en) $display("[POP1] cyc=%0d pc=%h ins=%h", c_cycles, q_pc[1], iw1);
        if (pop_redirect) $display("[PRED] cyc=%0d target=%h", c_cycles, pop_red_target);
        if (iss0_fire && iss0_is_cbranch) $display("[BRI] cyc=%0d pc=%h op1=%h op2=%h taken=%d predt=%d", c_cycles, iss0_pc, iss0_op1, iss0_op2, resolve_taken, iss0_pred_taken);
        if (iss1_fire) $display("[IS1] cyc=%0d pc=%h", c_cycles, iss1_pc);
        if (cdbA_valid) $display("[CA] cyc=%0d tag=%0d pdst=%0d val=%h", c_cycles, cdbA_tag, cdbA_pdst, cdbA_val);
        if (cdbB_valid) $display("[CB] cyc=%0d tag=%0d pdst=%0d val=%h", c_cycles, cdbB_tag, cdbB_pdst, cdbB_val);
        if (c_cycles >= 70855 && c_cycles <= 70920)
            $display("[Q] cyc=%0d cnt=%0d q0=%h q1=%h q2=%h q3=%h pend=%d pc=%h m=%0d iss=%d arr=%d a2=%d popn=%0d",
                c_cycles, q_cnt, q_pc[0], q_pc[1], q_pc[2], q_pc[3], pend_v, pend_pc, push_m, can_issue_read, arrive, arrive2, pop_n);
        if (issL_fire) $display("[LDI] cyc=%0d pc=%h addr=%h", c_cycles, rs_pc[issL_idx], ld_issue_addr);
        if (cdb1_valid) $display("[LD1] cyc=%0d tag=%0d pdst=%0d val=%h", c_cycles, cdb1_tag, cdb1_pdst, cdb1_val);
        if (c_cycles >= 337 && c_cycles <= 340) begin
            for (ri = 0; ri < RSN; ri = ri + 1)
                if (rs_valid[ri] && rs_tag[ri] == 5'd14)
                    $display("[E14] cyc=%0d slot=%0d pc=%h ld=%d st=%d br=%d s1r=%d s2r=%d", c_cycles, ri, rs_pc[ri], rs_is_load[ri], rs_is_store[ri], rs_is_branch[ri], rs_s1_rdy[ri], rs_s2_rdy[ri]);
            $display("[ALLOC] cyc=%0d a0=%0d a1=%0d dsp0=%d dsp1=%d", c_cycles, rs_alloc0, rs_alloc1, dsp0_en, dsp1_en);
            $display("[C0] cyc=%0d cand0=%b cand1=%b candL=%b i0=%0d i1=%0d iL=%0d", c_cycles, cand0, cand1, candL, iss0_idx, iss1_idx, issL_idx);
        end
        if (c_cycles == 1500) begin
            $display("[MOBST] h=%0d t=%0d", mob_head, mob_tail);
            for (ri = 0; ri < RSN; ri = ri + 1)
                if (rs_valid[ri])
                    $display("[RS%0d] tag=%0d pc=%h ld=%d st=%d s1r=%d s2r=%d mob=%0d", ri, rs_tag[ri], rs_pc[ri], rs_is_load[ri], rs_is_store[ri], rs_s1_rdy[ri], rs_s2_rdy[ri], rs_mob_ptr[ri]);
            $display("[ROBST] head=%0d tail=%0d rsfree=%0d", rob_head, rob_tail, rs_free_cnt);
        end
        if (c_cycles >= 380 && c_cycles <= 410) begin
            if (flush) $display("[PCF] cyc=%0d flush -> %h", c_cycles, flush_target);
            else if (pop_redirect) $display("[PCF] cyc=%0d popredir -> %h q0=%h q1=%h d0jal=%d d1jal=%d ift0=%d ift1=%d pt0=%d pt1=%d", c_cycles, pop_red_target, q_pc[0], q_pc[1], d0_jal, d1_jal, q_ift[0], q_ift[1], p0_pred_taken, p1_pred_taken);
            else if (q0_control && eff0_taken && dsp0_en && !dsp1_en) $display("[PCF] cyc=%0d taken0 -> %h", c_cycles, eff0_target);
            else if (dsp1_en && q1_control && eff1_taken) $display("[PCF] cyc=%0d taken1 -> %h q1=%h", c_cycles, eff1_target, q_pc[1]);
            else if (can_issue_read) $display("[PCF] cyc=%0d read %h m=%0d", c_cycles, pc_f, push_m);
        end
        if (c_cycles == 71004) begin
            for (ri = 0; ri < ROBN; ri = ri + 1)
                $display("[ROB%0d] pc=%h done=%d st=%d nt=%0d", ri, rob_pc[ri], rob_done[ri], rob_is_store[ri], rob_next_tail[ri]);
        end
        if (c_cycles >= 71004 && c_cycles <= 71040)
            $display("[RH] cyc=%0d head=%0d tail=%0d pc=%h done=%d st=%d cmt0=%d cmt1=%d paired_store=%d stgo=%d", c_cycles, rob_head, rob_tail, rob_pc[rh], rob_done_c0, rob_is_store_c0, commit0, commit1, store_after_alu, st_go);
        if (c_cycles % 2000 == 1999)
            $display("[ALIVE] cyc=%0d retire=%0d flush=%0d pc_f=%h q_cnt=%0d head=%0d tail=%0d robpc=%h done=%d",
                c_cycles, c_retire, c_flush, pc_f, q_cnt, rob_head, rob_tail, rob_pc[rh], rob_done_c0);
    end
`endif

endmodule
