#include "cpu_common.h"

/* 判断 ifun 是否与 icode 匹配，用于识别非法指令编码。 */
static int valid_fun(int icode, int ifun)
{
    switch (icode) {
    case I_HALT:
    case I_NOP:
    case I_IRMOVQ:
    case I_RMMOVQ:
    case I_MRMOVQ:
    case I_CALL:
    case I_RET:
    case I_PUSHQ:
    case I_POPQ:
        return ifun == 0;
    case I_RRMOVQ:
    case I_JMP:
        return ifun >= 0 && ifun <= 6;
    case I_ALU:
        return ifun >= 0 && ifun <= 3;
    default:
        return 0;
    }
}

/* 寄存器编码是一个 4 位字段，0..14 为通用寄存器，15 表示 RNONE。 */
static int valid_reg(int reg)
{
    return reg >= 0 && reg <= RNONE;
}

void fetch(CPU *cpu)
{
    uint64_t byte0 = read_mem(cpu, cpu->pc, 1);
    if (cpu->stat != AOK) return;
    cpu->icode = (int)(byte0 >> 4);
    cpu->ifun = (int)(byte0 & 15);

    cpu->rA = RNONE;
    cpu->rB = RNONE;
    cpu->valC = 0;

    /* 遇到 halt 立即停机，不再执行后续阶段，PC 保持不变。 */
    if (cpu->icode == I_HALT) {
        cpu->stat = HLT;
        return;
    }

    uint64_t len;
    switch (cpu->icode) {
    case I_NOP:
    case I_RET:
        len = 1;
        break;
    case I_RRMOVQ:
    case I_ALU:
    case I_PUSHQ:
    case I_POPQ: {
        uint64_t regbyte = read_mem(cpu, cpu->pc + 1, 1);
        if (cpu->stat != AOK) return;
        cpu->rA = (int)(regbyte >> 4);
        cpu->rB = (int)(regbyte & 15);
        len = 2;
        break;
    }
    case I_IRMOVQ:
    case I_RMMOVQ:
    case I_MRMOVQ: {
        uint64_t regbyte = read_mem(cpu, cpu->pc + 1, 1);
        if (cpu->stat != AOK) return;
        cpu->rA = (int)(regbyte >> 4);
        cpu->rB = (int)(regbyte & 15);
        cpu->valC = read_mem(cpu, cpu->pc + 2, 8);
        if (cpu->stat != AOK) return;
        len = 10;
        break;
    }
    case I_JMP:
    case I_CALL:
        cpu->valC = read_mem(cpu, cpu->pc + 1, 8);
        if (cpu->stat != AOK) return;
        len = 9;
        break;
    default:
        /* icode 超出合法指令范围，例如硬编码的 .byte 0xFF。 */
        cpu->stat = INS;
        return;
    }

    /* 校验功能码和寄存器编码，非法编码视为 INS。 */
    if (!valid_fun(cpu->icode, cpu->ifun) ||
        !valid_reg(cpu->rA) || !valid_reg(cpu->rB)) {
        cpu->stat = INS;
        return;
    }

    cpu->valP = cpu->pc + len;
}

void decode(CPU *cpu)
{
    int srcA = RNONE;
    int srcB = RNONE;

    switch (cpu->icode) {
    case I_RRMOVQ:
    case I_RMMOVQ:
    case I_ALU:
    case I_PUSHQ:
        srcA = cpu->rA;
        break;
    case I_POPQ:
    case I_RET:
        srcA = RSP;
        break;
    default:
        break;
    }

    switch (cpu->icode) {
    case I_RRMOVQ:
    case I_IRMOVQ:
    case I_RMMOVQ:
    case I_MRMOVQ:
    case I_ALU:
        srcB = cpu->rB;
        break;
    case I_PUSHQ:
    case I_POPQ:
    case I_CALL:
    case I_RET:
        srcB = RSP;
        break;
    default:
        break;
    }

    cpu->valA = (srcA == RNONE) ? 0 : cpu->reg[srcA];
    cpu->valB = (srcB == RNONE) ? 0 : cpu->reg[srcB];
}

void execute(CPU *cpu)
{
    uint64_t valE = 0;
    int of = 0;

    switch (cpu->icode) {
    case I_RRMOVQ:
        valE = cpu->valA;
        break;
    case I_IRMOVQ:
        valE = cpu->valC;
        break;
    case I_RMMOVQ:
    case I_MRMOVQ:
        valE = cpu->valC + cpu->valB;
        break;
    case I_ALU: {
        /* Y86-64 语义：OPq rA, rB 计算 rB OP rA。 */
        uint64_t a = cpu->valA;
        uint64_t b = cpu->valB;
        switch (cpu->ifun) {
        case 0: /* addq */
            valE = a + b;
            of = (int)(((a ^ valE) & (b ^ valE)) >> 63);
            break;
        case 1: /* subq */
            valE = b - a;
            of = (int)(((b ^ a) & (b ^ valE)) >> 63);
            break;
        case 2: /* andq */
            valE = a & b;
            break;
        case 3: /* xorq */
            valE = a ^ b;
            break;
        default:
            break;
        }
        cpu->zf = (valE == 0);
        cpu->sf = (int)(valE >> 63);
        cpu->of = of;
        break;
    }
    case I_CALL:
    case I_PUSHQ:
        valE = cpu->valB - 8;
        break;
    case I_RET:
    case I_POPQ:
        valE = cpu->valB + 8;
        break;
    default:
        valE = 0;
        break;
    }

    cpu->valE = valE;

    if (cpu->icode == I_JMP || cpu->icode == I_RRMOVQ)
        cpu->cnd = check_cond(cpu, cpu->ifun);
    else
        cpu->cnd = 0;
}

void memory_stage(CPU *cpu)
{
    cpu->valM = 0;

    switch (cpu->icode) {
    case I_RMMOVQ:
        write_mem(cpu, cpu->valE, 8, cpu->valA);
        break;
    case I_MRMOVQ:
        cpu->valM = read_mem(cpu, cpu->valE, 8);
        break;
    case I_POPQ:
    case I_RET:
        /* popq/ret 从递增前的栈指针 valA 处读取返回地址或数据。 */
        cpu->valM = read_mem(cpu, cpu->valA, 8);
        break;
    case I_PUSHQ:
        write_mem(cpu, cpu->valE, 8, cpu->valA);
        break;
    case I_CALL:
        write_mem(cpu, cpu->valE, 8, cpu->valP);
        break;
    default:
        break;
    }
}

void write_back(CPU *cpu)
{
    int dstE = RNONE;
    int dstM = RNONE;

    switch (cpu->icode) {
    case I_RRMOVQ:
        if (cpu->cnd) dstE = cpu->rB;
        break;
    case I_IRMOVQ:
    case I_ALU:
        dstE = cpu->rB;
        break;
    case I_MRMOVQ:
        dstM = cpu->rA;
        break;
    case I_PUSHQ:
    case I_POPQ:
    case I_CALL:
    case I_RET:
        dstE = RSP;
        break;
    default:
        break;
    }

    if (cpu->icode == I_POPQ)
        dstM = cpu->rA;

    /* 先写 valE 再写 valM：popq %rsp 时 valM 会覆盖递增后的栈指针。 */
    if (dstE != RNONE) cpu->reg[dstE] = cpu->valE;
    if (dstM != RNONE) cpu->reg[dstM] = cpu->valM;
}

void update_pc(CPU *cpu)
{
    switch (cpu->icode) {
    case I_JMP:
        cpu->pc = cpu->cnd ? cpu->valC : cpu->valP;
        break;
    case I_CALL:
        cpu->pc = cpu->valC;
        break;
    case I_RET:
        cpu->pc = cpu->valM;
        break;
    default:
        cpu->pc = cpu->valP;
        break;
    }
}
