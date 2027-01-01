// SPDX-License-Identifier: MIT
// I0 of the built-in I2C-HID bring-up: a one-shot, read-only probe of i2c0
// (QUPv3 wrapper 0, serial engine 0 at 0x00b80000). It maps the SE, the QUP
// wrapper and TLMM, reports the SE identity registers, muxes gpio0/gpio1 to
// qup0_se0, puts the engine in FIFO (PIO) mode, programs the 400 kHz counters
// only when the firmware left none, then reads the 30-byte HID descriptor of
// the touchpad at 0x2c register 0x20 and prints it.
//
// Nothing here publishes input, enables an interrupt, writes GCC/DMA or talks
// to the USB root disk: every failure prints one `Yoga I2C:` line and returns.
// Register offsets and field names follow the project's proven GENI driver
// (GeniSpi.h) so the two can be read side by side.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>

namespace {
// ---- board addresses (Linux x1-dell-thena.dtsi / hamoa.dtsi) ----
constexpr uint64_t kSeBase = 0x00B80000;    // i2c0 SE0 in QUPv3 wrapper 0
constexpr uint32_t kSeSize = 0x4000;
constexpr uint64_t kWrapBase = 0x00BC0000;  // qupv3_0 wrapper
constexpr uint32_t kWrapSize = 0x2000;
constexpr uint64_t kTlmmBase = 0x0F100000;  // gpio0/gpio1 pin control blocks
constexpr uint32_t kTlmmSize = 0x4000;
constexpr uint32_t kTouchpadAddr = 0x2c;    // touchpad@2c
constexpr uint32_t kHidDescReg = 0x20;      // hid-descr-addr
constexpr uint32_t kDescriptorBytes = 30;   // HID descriptor length (0x001e)

// ---- SE registers (same names and offsets as GeniSpi.h) ----
constexpr uint32_t GENI_FORCE_DEFAULT_REG = 0x20;
constexpr uint32_t GENI_OUTPUT_CTRL = 0x24;
constexpr uint32_t SE_GENI_CGC_CTRL = 0x28;
constexpr uint32_t SE_GENI_STATUS = 0x40;
constexpr uint32_t GENI_SER_M_CLK_CFG = 0x48;
constexpr uint32_t GENI_IF_DISABLE_RO = 0x64;
constexpr uint32_t GENI_FW_REVISION_RO = 0x68;
constexpr uint32_t SE_GENI_CLK_SEL = 0x7c;
constexpr uint32_t SE_GENI_BYTE_GRAN = 0x254;
constexpr uint32_t SE_GENI_DMA_MODE_EN = 0x258;
constexpr uint32_t SE_GENI_TX_PACKING_CFG0 = 0x260;
constexpr uint32_t SE_GENI_TX_PACKING_CFG1 = 0x264;
constexpr uint32_t SE_GENI_RX_PACKING_CFG0 = 0x284;
constexpr uint32_t SE_GENI_RX_PACKING_CFG1 = 0x288;
constexpr uint32_t SE_I2C_TX_TRANS_LEN = 0x26c;
constexpr uint32_t SE_I2C_RX_TRANS_LEN = 0x270;
constexpr uint32_t SE_I2C_SCL_COUNTERS = 0x278;
constexpr uint32_t SE_GENI_M_CMD0 = 0x600;
constexpr uint32_t SE_GENI_M_CMD_CTRL_REG = 0x604;
constexpr uint32_t SE_GENI_M_IRQ_STATUS = 0x610;
constexpr uint32_t SE_GENI_M_IRQ_EN = 0x614;
constexpr uint32_t SE_GENI_M_IRQ_CLEAR = 0x618;
constexpr uint32_t SE_GENI_S_IRQ_CLEAR = 0x648;
constexpr uint32_t SE_DMA_TX_IRQ_CLR = 0xc44;
constexpr uint32_t SE_DMA_RX_IRQ_CLR = 0xd44;
constexpr uint32_t SE_GENI_TX_FIFOn = 0x700;
constexpr uint32_t SE_GENI_RX_FIFOn = 0x780;
constexpr uint32_t SE_GENI_RX_FIFO_STATUS = 0x804;
constexpr uint32_t SE_GENI_TX_WATERMARK_REG = 0x80c;
constexpr uint32_t SE_GENI_RX_WATERMARK_REG = 0x810;
constexpr uint32_t SE_GENI_RX_RFR_WATERMARK_REG = 0x814;
constexpr uint32_t SE_GSI_EVENT_EN = 0xe18;
constexpr uint32_t SE_IRQ_EN = 0xe1c;
constexpr uint32_t SE_HW_PARAM_0 = 0xe24;
constexpr uint32_t SE_HW_PARAM_1 = 0xe28;
constexpr uint32_t SE_DMA_GENERAL_CFG = 0xe30;
constexpr uint32_t QUPV3_HW_VER_REG = 0x4;  // wrapper-relative

// ---- register field values ----
constexpr uint32_t GENI_FORCE_DEFAULT = 1u << 0;
constexpr uint32_t GENI_SER_CLK_EN = 1u << 0;
constexpr uint32_t GENI_DEFAULT_CGC_EN = 0x7fu;
constexpr uint32_t GENI_DEFAULT_IO_OUTPUT_CTRL = 0x7fu;
constexpr uint32_t GENI_FIFO_IF_DISABLE = 1u << 0;
constexpr uint32_t GENI_FW_PROTO_SHIFT = 8;
constexpr uint32_t GENI_DMA_MODE_EN = 1u << 0;
constexpr uint32_t GENI_CLK_DIV_SHIFT = 4;
constexpr uint32_t GENI_CLK_SEL_MSK = 0x7u;
constexpr uint32_t GENI_M_OPCODE_SHIFT = 27;
constexpr uint32_t GENI_M_CMD_CANCEL = 1u << 2;
constexpr uint32_t GENI_M_CMD_ABORT = 1u << 1;
// SE_DMA_GENERAL_CFG clock gating
constexpr uint32_t GENI_DMA_RX_CGC_ON = 1u << 0;
constexpr uint32_t GENI_DMA_TX_CGC_ON = 1u << 1;
constexpr uint32_t GENI_DMA_AHB_SLV_CGC_ON = 1u << 2;
constexpr uint32_t GENI_AHB_SEC_SLV_CGC_ON = 1u << 3;
// GENI_SE_I2C is protocol 3 (geni-se.h enum).
constexpr uint32_t GENI_PROTO_I2C = 3;

// ---- M_IRQ bits (GeniSpi.h names, geni-se.h M_*_EN) ----
constexpr uint32_t GENI_M_CMD_DONE = 1u << 0;
constexpr uint32_t GENI_M_CMD_OVERRUN = 1u << 1;
constexpr uint32_t GENI_M_ILLEGAL_CMD = 1u << 2;
constexpr uint32_t GENI_M_CMD_FAILURE = 1u << 3;
constexpr uint32_t GENI_M_CMD_CANCEL_DONE = 1u << 4;
constexpr uint32_t GENI_M_CMD_ABORT_DONE = 1u << 5;
constexpr uint32_t GENI_M_GP_IRQ_0 = 1u << 9;
constexpr uint32_t GENI_M_GP_IRQ_1 = 1u << 10;  // address/data NACK
constexpr uint32_t GENI_M_GP_IRQ_2 = 1u << 11;
constexpr uint32_t GENI_M_GP_IRQ_3 = 1u << 12;  // bus protocol
constexpr uint32_t GENI_M_GP_IRQ_4 = 1u << 13;  // arbitration lost
constexpr uint32_t GENI_M_GP_IRQ_5 = 1u << 14;
constexpr uint32_t GENI_M_RX_FIFO_WATERMARK = 1u << 26;
constexpr uint32_t GENI_M_RX_FIFO_LAST = 1u << 27;
constexpr uint32_t GENI_M_TX_FIFO_WATERMARK = 1u << 30;
// The task only latches these; SE_IRQ_EN stays 0, so nothing reaches the GIC.
constexpr uint32_t kMIrqEnable = GENI_M_CMD_DONE | GENI_M_CMD_OVERRUN | GENI_M_ILLEGAL_CMD |
                                 GENI_M_CMD_FAILURE | GENI_M_CMD_CANCEL_DONE | GENI_M_CMD_ABORT_DONE |
                                 GENI_M_GP_IRQ_0 | GENI_M_GP_IRQ_1 | GENI_M_GP_IRQ_2 | GENI_M_GP_IRQ_3 |
                                 GENI_M_GP_IRQ_4 | GENI_M_GP_IRQ_5 | GENI_M_RX_FIFO_WATERMARK |
                                 GENI_M_RX_FIFO_LAST | GENI_M_TX_FIFO_WATERMARK;
// Linux i2c SE_I2C_ERR
constexpr uint32_t kI2cErrors = GENI_M_CMD_OVERRUN | GENI_M_ILLEGAL_CMD | GENI_M_CMD_FAILURE |
                                GENI_M_GP_IRQ_1 | GENI_M_GP_IRQ_3 | GENI_M_GP_IRQ_4;
constexpr uint32_t GENI_RX_WC_MASK = 0x1ffffffu;

// ---- I2C command/param fields (i2c-qcom-geni.c) ----
constexpr uint32_t GENI_I2C_WRITE = 0x1;
constexpr uint32_t GENI_I2C_READ = 0x2;
constexpr uint32_t GENI_I2C_STOP_STRETCH = 1u << 2;
constexpr uint32_t GENI_I2C_SLV_ADDR_SHIFT = 9;
constexpr uint32_t GENI_I2C_SLV_ADDR_MSK = 0xfe00u;
// 19.2 MHz source, 400 kHz: clk_div=2, t_high=5, t_low=11, t_cycle=22
constexpr uint32_t GENI_I2C_CLK_DIV = 2;
constexpr uint32_t GENI_I2C_T_HIGH = 5;
constexpr uint32_t GENI_I2C_T_LOW = 11;
constexpr uint32_t GENI_I2C_T_CYCLE = 22;
constexpr uint32_t GENI_I2C_CYCLE_COUNTER_MSK = 0x3ffu;

// ---- packing vectors (GeniSpi.h) ----
constexpr uint32_t GENI_PACK_START_SHIFT = 5;
constexpr uint32_t GENI_PACK_DIR_SHIFT = 4;
constexpr uint32_t GENI_PACK_LEN_SHIFT = 1;
constexpr uint32_t GENI_PACK_STOP = 1u << 0;
constexpr uint32_t GENI_PACK_VECTOR_SHIFT = 10;
constexpr unsigned GENI_PACK_VECTORS = 4;

// ---- TLMM pin control (pinctrl-msm encoding, see the task notes) ----
constexpr uint32_t kPin0Ctl = 0x0;     // gpio0 SDA: ctl at REG_SIZE * id
constexpr uint32_t kPin1Ctl = 0x1000;  // gpio1 SCL
// GENMASK(5,2) mux | GENMASK(1,0) pull | GENMASK(8,6) drive | BIT(13) strong pull
constexpr uint32_t kPinMask = 0x21ffu;
constexpr uint32_t kPinValue = 0x2007u;  // mux 1 = qup0_se0, pull up, 2.2k, 2 mA

// 10 us per poll: ~300 ms per transaction, 100 ms per recovery step.
constexpr unsigned kPollLimit = 30000;
constexpr unsigned kRecoverLimit = 10000;

struct Region {
    IOMemoryMap *mapping;
    volatile uint32_t *registers;
};

Region se = {nullptr, nullptr};
Region wrap = {nullptr, nullptr};
Region tlmm = {nullptr, nullptr};
unsigned txDepth;      // TX FIFO depth in 32-bit words
uint32_t sclCounters;  // snapshot from the identity stage

bool acquire(Region &region, uint64_t base, uint32_t size)
{
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    if (!memory) return false;
    region.mapping = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
    memory->release();
    if (!region.mapping) return false;
    region.registers = reinterpret_cast<volatile uint32_t *>(region.mapping->getVirtualAddress());
    return region.registers != nullptr;
}

void drop(Region &region)
{
    if (region.mapping) region.mapping->release();
    region.mapping = nullptr;
    region.registers = nullptr;
}

uint32_t seRd(uint32_t offset) { return se.registers[offset / 4]; }
void seWr(uint32_t offset, uint32_t value) { se.registers[offset / 4] = value; }
void seSet(uint32_t offset, uint32_t bits) { seWr(offset, seRd(offset) | bits); }

uint32_t tlmmRd(uint32_t offset) { return tlmm.registers[offset / 4]; }
void tlmmWr(uint32_t offset, uint32_t value) { tlmm.registers[offset / 4] = value; }

// geni_se_init: stop every event source and drop the stale status bits.
void irqClear()
{
    seWr(SE_GSI_EVENT_EN, 0);
    seWr(SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    seWr(SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
    seWr(SE_DMA_TX_IRQ_CLR, 0xffffffffu);
    seWr(SE_DMA_RX_IRQ_CLR, 0xffffffffu);
}

// geni_se_config_packing(8, 4, msb_first, tx, rx) as GeniSpi.c writes it.
void configPacking(unsigned bitsPerWord, unsigned wordsPerFifoWord, int msbFirst)
{
    uint32_t vectors[GENI_PACK_VECTORS] = {0};
    const int start = msbFirst ? static_cast<int>(bitsPerWord) - 1 : 0;
    int index = start;
    const int delta = msbFirst ? -8 : 8;
    const unsigned roundedBits = (bitsPerWord + 7) & ~7u;
    const unsigned count = roundedBits * wordsPerFifoWord / 8;
    int remaining = static_cast<int>(bitsPerWord);
    if (!count || count > GENI_PACK_VECTORS) return;
    for (unsigned i = 0; i < count; ++i) {
        const int length = (remaining < 8 ? remaining : 8) - 1;
        vectors[i] = (static_cast<uint32_t>(index) << GENI_PACK_START_SHIFT) |
                     (static_cast<uint32_t>(msbFirst != 0) << GENI_PACK_DIR_SHIFT) |
                     (static_cast<uint32_t>(length) << GENI_PACK_LEN_SHIFT);
        if (remaining <= 8) {
            index = static_cast<int>((i + 1) * 8) + start;
            remaining = static_cast<int>(bitsPerWord);
        } else {
            index += delta;
            remaining -= 8;
        }
    }
    vectors[count - 1] |= GENI_PACK_STOP;
    const uint32_t cfg0 = vectors[0] | (vectors[1] << GENI_PACK_VECTOR_SHIFT);
    const uint32_t cfg1 = vectors[2] | (vectors[3] << GENI_PACK_VECTOR_SHIFT);
    seWr(SE_GENI_TX_PACKING_CFG0, cfg0);
    seWr(SE_GENI_TX_PACKING_CFG1, cfg1);
    seWr(SE_GENI_RX_PACKING_CFG0, cfg0);
    seWr(SE_GENI_RX_PACKING_CFG1, cfg1);
    if (wordsPerFifoWord || bitsPerWord == 32) seWr(SE_GENI_BYTE_GRAN, bitsPerWord / 16);
}

// Stage A: identity dump, then the go/no-go checks. The three log lines are
// printed before any verdict so a dead engine still reports what it reads.
bool stageIdentity()
{
    const uint32_t qupVersion = wrap.registers[QUPV3_HW_VER_REG / 4];
    const uint32_t fwRevision = seRd(GENI_FW_REVISION_RO);
    const uint32_t protocol = (fwRevision >> GENI_FW_PROTO_SHIFT) & 0xffu;
    const uint32_t ifDisable = seRd(GENI_IF_DISABLE_RO);
    const uint32_t status = seRd(SE_GENI_STATUS);
    const uint32_t hwParam0 = seRd(SE_HW_PARAM_0);
    const uint32_t hwParam1 = seRd(SE_HW_PARAM_1);
    IOLog("Yoga I2C: id qup_ver=%08x fw_rev=%08x proto=%u if_disable=%08x status=%08x hw0=%08x hw1=%08x\n",
          qupVersion, fwRevision, protocol, ifDisable, status, hwParam0, hwParam1);

    sclCounters = seRd(SE_I2C_SCL_COUNTERS);
    IOLog("Yoga I2C: cfg clk_sel=%x m_clk_cfg=%08x scl_cnt=%08x dma_en=%08x tx_irq_en=%08x\n",
          seRd(SE_GENI_CLK_SEL), seRd(GENI_SER_M_CLK_CFG), sclCounters, seRd(SE_GENI_DMA_MODE_EN),
          seRd(SE_GENI_M_IRQ_EN));

    const uint32_t major = qupVersion >> 28;
    const uint32_t minor = (qupVersion >> 16) & 0xfffu;
    const uint32_t depthMask = ((major == 3 && minor >= 10) || major > 3) ? 0xff0000u : 0x3f0000u;
    txDepth = (hwParam0 & depthMask) >> 16;
    const unsigned width = (hwParam0 >> 24) & 0x3fu;

    if (!fwRevision || fwRevision == 0xffffffffu) {
        IOLog("Yoga I2C: se-not-ready fw_rev=%08x qup_ver=%08x\n", fwRevision, qupVersion);
        return false;
    }
    if (protocol != GENI_PROTO_I2C) {
        IOLog("Yoga I2C: proto-not-i2c proto=%u\n", protocol);
        return false;
    }
    if (ifDisable & GENI_FIFO_IF_DISABLE) {
        IOLog("Yoga I2C: fifo-disabled if_disable=%08x\n", ifDisable);
        return false;
    }
    if (txDepth < 4 || width != 32) {
        IOLog("Yoga I2C: fifo-shape depth=%u width=%u\n", txDepth, width);
        return false;
    }
    return true;
}

// Stage B: gpio0/gpio1 -> qup0_se0. Only the ctl word of each pin is touched.
bool stagePins()
{
    const uint32_t pin0 = tlmmRd(kPin0Ctl);
    const uint32_t pin1 = tlmmRd(kPin1Ctl);
    IOLog("Yoga I2C: pin0 old=%08x pin1 old=%08x\n", pin0, pin1);
    tlmmWr(kPin0Ctl, (pin0 & ~kPinMask) | kPinValue);
    tlmmWr(kPin1Ctl, (pin1 & ~kPinMask) | kPinValue);
    IOLog("Yoga I2C: pin0 new=%08x pin1 new=%08x\n", tlmmRd(kPin0Ctl), tlmmRd(kPin1Ctl));
    return true;
}

// Stage C: the protocol-independent half of geni_se_init, FIFO mode, polled.
bool stageInit()
{
    irqClear();
    seSet(SE_GENI_CGC_CTRL, GENI_DEFAULT_CGC_EN);
    seSet(SE_DMA_GENERAL_CFG, GENI_AHB_SEC_SLV_CGC_ON | GENI_DMA_AHB_SLV_CGC_ON |
                                  GENI_DMA_TX_CGC_ON | GENI_DMA_RX_CGC_ON);
    seWr(GENI_OUTPUT_CTRL, GENI_DEFAULT_IO_OUTPUT_CTRL);
    seWr(GENI_FORCE_DEFAULT_REG, GENI_FORCE_DEFAULT);
    seWr(SE_GENI_DMA_MODE_EN, seRd(SE_GENI_DMA_MODE_EN) & ~GENI_DMA_MODE_EN);
    seWr(SE_GSI_EVENT_EN, 0);
    seWr(SE_GENI_RX_WATERMARK_REG, txDepth - 1);
    seWr(SE_GENI_RX_RFR_WATERMARK_REG, txDepth);
    configPacking(8, 4, 1);
    seSet(SE_GENI_M_IRQ_EN, kMIrqEnable);
    seWr(SE_IRQ_EN, 0);  // status bits latch, but no SE interrupt reaches the GIC
    IOLog("Yoga I2C: se-init depth=%u pack=ok cgc=%08x\n", txDepth, seRd(SE_GENI_CGC_CTRL));
    return true;
}

// Stage D: keep the firmware's counters when they look programmed.
bool stageClock()
{
    const uint32_t clockConfig = seRd(GENI_SER_M_CLK_CFG);
    if ((clockConfig & GENI_SER_CLK_EN) && sclCounters && (sclCounters & GENI_I2C_CYCLE_COUNTER_MSK)) {
        IOLog("Yoga I2C: clk reuse sel=%u m_cfg=%08x scl=%08x\n",
              seRd(SE_GENI_CLK_SEL) & GENI_CLK_SEL_MSK, clockConfig, sclCounters);
        return true;
    }
    const uint32_t clockSelect = seRd(SE_GENI_CLK_SEL) & GENI_CLK_SEL_MSK;
    seWr(SE_GENI_CLK_SEL, clockSelect);
    seWr(GENI_SER_M_CLK_CFG, (GENI_I2C_CLK_DIV << GENI_CLK_DIV_SHIFT) | GENI_SER_CLK_EN);
    seWr(SE_I2C_SCL_COUNTERS, (GENI_I2C_T_HIGH << 20) | (GENI_I2C_T_LOW << 10) | GENI_I2C_T_CYCLE);
    IOLog("Yoga I2C: clk prog sel=%u m_cfg=%08x scl=%08x\n", clockSelect,
          seRd(GENI_SER_M_CLK_CFG), seRd(SE_I2C_SCL_COUNTERS));
    return true;
}

uint32_t addressParam(uint32_t address)
{
    return (address << GENI_I2C_SLV_ADDR_SHIFT) & GENI_I2C_SLV_ADDR_MSK;
}

// Cut a stuck command down: CANCEL first, ABORT if the engine ignores it.
void recover(uint32_t lastIrq)
{
    seWr(SE_GENI_TX_WATERMARK_REG, 0);
    seWr(SE_GENI_M_CMD_CTRL_REG, GENI_M_CMD_CANCEL);
    bool cancelled = false;
    for (unsigned n = 0; n < kRecoverLimit; ++n) {
        if (seRd(SE_GENI_M_IRQ_STATUS) & (GENI_M_CMD_CANCEL_DONE | GENI_M_CMD_DONE)) {
            cancelled = true;
            break;
        }
        IODelay(10);
    }
    bool aborted = false;
    if (!cancelled) {
        seWr(SE_GENI_M_CMD_CTRL_REG, GENI_M_CMD_ABORT);
        for (unsigned n = 0; n < kRecoverLimit; ++n) {
            if (seRd(SE_GENI_M_IRQ_STATUS) & (GENI_M_CMD_ABORT_DONE | GENI_M_CMD_DONE)) {
                aborted = true;
                break;
            }
            IODelay(10);
        }
    }
    IOLog("Yoga I2C: recover cancel_done=%u abort_done=%u status=%08x m_irq=%08x\n",
          cancelled ? 1u : 0u, aborted ? 1u : 0u, seRd(SE_GENI_STATUS), lastIrq);
    seWr(SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
}

// One polled I2C write. STOP_STRETCH keeps the bus for the read that follows.
bool i2cWrite(uint32_t address, const uint8_t *data, uint32_t length, uint32_t *lastIrq)
{
    seWr(SE_I2C_TX_TRANS_LEN, length);
    seWr(SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    seWr(SE_GENI_TX_WATERMARK_REG, 0);
    seWr(SE_GENI_M_CMD0, (GENI_I2C_WRITE << GENI_M_OPCODE_SHIFT) | addressParam(address) |
                             GENI_I2C_STOP_STRETCH);
    seWr(SE_GENI_TX_WATERMARK_REG, 1);

    uint32_t written = 0;
    bool done = false;
    for (unsigned n = 0; n < kPollLimit; ++n) {
        const uint32_t status = seRd(SE_GENI_M_IRQ_STATUS);
        if (!status) {
            IODelay(10);
            continue;
        }
        *lastIrq = status;
        seWr(SE_GENI_M_IRQ_CLEAR, status);
        if (status & kI2cErrors) break;
        if (status & GENI_M_TX_FIFO_WATERMARK) {
            // 4 bytes per FIFO word, byte 0 in bits[7:0] (packing above).
            while (written < length) {
                uint32_t word = 0;
                for (unsigned j = 0; j < 4 && written < length; ++j)
                    word |= static_cast<uint32_t>(data[written++]) << (8 * j);
                seWr(SE_GENI_TX_FIFOn, word);
            }
            seWr(SE_GENI_TX_WATERMARK_REG, 0);
        }
        if (status & GENI_M_CMD_DONE) {
            done = true;
            break;
        }
    }
    return done;
}

void drainRx(uint8_t *buffer, uint32_t length, uint32_t *copied)
{
    uint32_t words = seRd(SE_GENI_RX_FIFO_STATUS) & GENI_RX_WC_MASK;
    while (words && *copied < length) {
        --words;
        const uint32_t word = seRd(SE_GENI_RX_FIFOn);
        for (unsigned j = 0; j < 4 && *copied < length; ++j)
            buffer[(*copied)++] = static_cast<uint8_t>(word >> (8 * j));
    }
}

// One polled I2C read. `copied` reports how many bytes reached `buffer`.
bool i2cRead(uint32_t address, uint8_t *buffer, uint32_t length, uint32_t *copied,
             uint32_t *lastIrq)
{
    seWr(SE_I2C_RX_TRANS_LEN, length);
    seWr(SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    seWr(SE_GENI_M_CMD0, (GENI_I2C_READ << GENI_M_OPCODE_SHIFT) | addressParam(address));

    uint32_t got = 0;
    bool done = false;
    for (unsigned n = 0; n < kPollLimit; ++n) {
        const uint32_t status = seRd(SE_GENI_M_IRQ_STATUS);
        if (!status) {
            IODelay(10);
            continue;
        }
        *lastIrq = status;
        seWr(SE_GENI_M_IRQ_CLEAR, status);
        if (status & kI2cErrors) break;
        if (status & (GENI_M_RX_FIFO_WATERMARK | GENI_M_RX_FIFO_LAST)) drainRx(buffer, length, &got);
        if (status & GENI_M_CMD_DONE) {
            if (got < length) drainRx(buffer, length, &got);
            done = true;
            break;
        }
    }
    *copied = got;
    return done;
}

void printDescriptor(const uint8_t *bytes, uint32_t count)
{
    static const char digits[] = "0123456789abcdef";
    char text[kDescriptorBytes * 3];
    unsigned used = 0;
    for (uint32_t i = 0; i < count; ++i) {
        if (i) text[used++] = ' ';
        text[used++] = digits[bytes[i] >> 4];
        text[used++] = digits[bytes[i] & 15];
    }
    text[used] = '\0';
    IOLog("Yoga I2C: desc[0..%u]=%s\n", count - 1, text);
}

// Stage E: register address 0x20 (little endian), then 30 descriptor bytes.
bool stageTransfer()
{
    uint8_t descriptor[kDescriptorBytes] = {0};
    const uint8_t request[2] = {static_cast<uint8_t>(kHidDescReg & 0xffu),
                                static_cast<uint8_t>((kHidDescReg >> 8) & 0xffu)};
    uint32_t lastIrq = 0;
    const uint32_t requestBytes = static_cast<uint32_t>(sizeof(request));
    const bool wrote = i2cWrite(kTouchpadAddr, request, requestBytes, &lastIrq);
    IOLog("Yoga I2C: txn write addr=%x len=%u done=%u m_irq=%08x\n", kTouchpadAddr,
          requestBytes, wrote ? 1u : 0u, lastIrq);
    if (!wrote) {
        recover(lastIrq);
        return false;
    }

    uint32_t got = 0;
    lastIrq = 0;
    const bool read = i2cRead(kTouchpadAddr, descriptor, kDescriptorBytes, &got, &lastIrq);
    IOLog("Yoga I2C: txn read  addr=%x len=%u got=%u m_irq=%08x\n", kTouchpadAddr,
          kDescriptorBytes, got, lastIrq);
    if (got) printDescriptor(descriptor, got);
    if (!read) {
        recover(lastIrq);
        return false;
    }
    if (got != kDescriptorBytes) return true;

    const uint32_t hidLength = descriptor[0] | (static_cast<uint32_t>(descriptor[1]) << 8);
    if (hidLength != kDescriptorBytes) return true;
    const auto field = [&descriptor](unsigned at) {
        return static_cast<uint32_t>(descriptor[at]) |
               (static_cast<uint32_t>(descriptor[at + 1]) << 8);
    };
    IOLog("Yoga I2C: hid len=%u bcd=%04x report_len=%u report_reg=%#x input_reg=%#x "
          "max_in=%u out_reg=%#x max_out=%u cmd_reg=%#x\n",
          hidLength, field(2), field(4), field(6), field(8), field(10), field(12),
          field(14), field(16));
    return true;
}

bool runProbe()
{
    const bool seMapped = acquire(se, kSeBase, kSeSize);
    const bool wrapMapped = acquire(wrap, kWrapBase, kWrapSize);
    const bool tlmmMapped = acquire(tlmm, kTlmmBase, kTlmmSize);
    IOLog("Yoga I2C: map se=%u wrap=%u tlmm=%u\n", seMapped ? 1u : 0u, wrapMapped ? 1u : 0u,
          tlmmMapped ? 1u : 0u);
    bool completed = false;
    if (!seMapped || !wrapMapped || !tlmmMapped) {
        IOLog("Yoga I2C: map-missing se=%u wrap=%u tlmm=%u\n", seMapped ? 1u : 0u,
              wrapMapped ? 1u : 0u, tlmmMapped ? 1u : 0u);
    } else {
        completed = stageIdentity() && stagePins() && stageInit() && stageClock() && stageTransfer();
    }
    drop(se);
    drop(wrap);
    drop(tlmm);
    return completed;
}
}

// Called once from native_legacy_display_late_probe(), after the Ethernet probe.
extern "C" void yoga_i2c_probe(void)
{
    static bool ran;
    if (ran) return;
    ran = true;
    (void)runProbe();
}
