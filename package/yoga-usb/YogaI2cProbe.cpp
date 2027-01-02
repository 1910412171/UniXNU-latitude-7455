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
#include <kern/thread.h>
#include <string.h>

namespace {
// ---- board addresses (Linux x1-dell-thena.dtsi / hamoa.dtsi) ----
constexpr uint64_t kSeBase = 0x00B80000;    // i2c0 SE0 in QUPv3 wrapper 0
constexpr uint32_t kSeSize = 0x4000;
constexpr uint64_t kWrapBase = 0x00BC0000;  // qupv3_0 wrapper
constexpr uint32_t kWrapSize = 0x2000;
constexpr uint64_t kTlmmBase = 0x0F100000;  // gpio0/gpio1 pin control blocks
constexpr uint32_t kTlmmSize = 0x44000;     // up to gpio67: 67*0x1000 + 0x1000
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

// ---- I1: report descriptors, input reports and the second device ----
constexpr uint32_t kMaxReportDesc = 1024;
constexpr uint32_t kMaxInput = 64;
constexpr uint32_t kRowBytes = 16;
constexpr uint32_t kKeyboardAddr = 0x5;    // keyboard@5, hid-descr-addr = 0x20
constexpr uint32_t kKeyboardDescReg = 0x20;
constexpr uint8_t kSetPowerOpcode = 0x08;  // HID SET_POWER, payload {0x00, 0x08}
constexpr uint8_t kResetOpcode = 0x01;     // HID RESET, payload {0x00, 0x01}
constexpr uint32_t kLastBody = 16;         // last input report body we remember
constexpr unsigned kPollMs = 15;           // keyboard polling interval
constexpr unsigned kWindowTicks = 2000;    // ~30 s statistics window
constexpr uint32_t kWindowLines = 60;      // change lines per window
constexpr uint32_t kIntGpio = 67;          // keyboard IRQ, level-low (thena dtsi)
constexpr uint32_t kPadIntGpio = 3;        // touchpad IRQ, level-low, control

struct Region {
    IOMemoryMap *mapping;
    volatile uint32_t *registers;
};

Region se = {nullptr, nullptr};
Region wrap = {nullptr, nullptr};
Region tlmm = {nullptr, nullptr};
unsigned txDepth;      // TX FIFO depth in 32-bit words
uint32_t sclCounters;  // snapshot from the identity stage

// I2C-HID descriptor fields, little endian at offsets 0/2/4/6/8/10/12/14/16/18/20/22/24.
struct HidDesc {
    uint16_t len, bcd, reportLen, reportReg, inputReg, maxIn;
    uint16_t outReg, maxOut, cmdReg, dataReg, vid, pid, ver;
    bool valid;
};

HidDesc gTouchpad;  // filled by the I0 tail (stageTransfer)
HidDesc gKeyboard;  // filled by stageKeyboardDescriptor
// Both report descriptors and the input report live here, never on the stack.
uint8_t gReportDesc[kMaxReportDesc];
uint8_t gInputBuf[kMaxInput];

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

// Read-only diagnostic (I2b): TLMM has a 0x1000 stride per gpio, the IN_OUT
// register sits at +0x4 and bit 0 is the live input level. Never writes TLMM.
uint32_t gpioLevel(uint32_t num) { return tlmmRd(num * 0x1000 + 0x4) & 1u; }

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
    // I2e self check: raw IN_OUT of both interrupt pads, bit0 is the live level.
    // Printed once so a wrong pad address shows up as a nonsense value instead
    // of a plausible-looking zero in the window counters.
    IOLog("Yoga I2C: gpio raw67=%08x raw3=%08x\n", tlmmRd(kIntGpio * 0x1000 + 0x4),
          tlmmRd(kPadIntGpio * 0x1000 + 0x4));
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

// ---- I1 helpers: register framing, hex rows, descriptor parsing ----

// One write carrying the 2-byte little-endian register address plus an optional
// payload. The register and the payload must never be split into two transfers.
bool writeRegister(uint32_t address, uint16_t reg, const uint8_t *payload, uint32_t payloadBytes,
                   uint32_t *lastIrq)
{
    uint8_t frame[2 + 8];
    if (payloadBytes > 8) return false;
    frame[0] = static_cast<uint8_t>(reg & 0xffu);
    frame[1] = static_cast<uint8_t>((reg >> 8) & 0xffu);
    for (uint32_t i = 0; i < payloadBytes; ++i) frame[2 + i] = payload[i];
    return i2cWrite(address, frame, 2 + payloadBytes, lastIrq);
}

// Register address first, then the read it selects: the I0 transaction shape.
bool readRegister(uint32_t address, uint16_t reg, uint8_t *buffer, uint32_t length,
                  uint32_t *got, uint32_t *lastIrq)
{
    if (!writeRegister(address, reg, nullptr, 0, lastIrq)) {
        recover(*lastIrq);
        return false;
    }
    return i2cRead(address, buffer, length, got, lastIrq);
}

// 16 bytes per line: `tag[0000]=05 01 09 02 ...`, lowercase, no trailing space.
void dumpRows(const char *tag, const uint8_t *bytes, uint32_t count)
{
    static const char digits[] = "0123456789abcdef";
    char row[kRowBytes * 3];
    for (uint32_t at = 0; at < count; at += kRowBytes) {
        const uint32_t span = (count - at < kRowBytes) ? count - at : kRowBytes;
        unsigned used = 0;
        for (uint32_t i = 0; i < span; ++i) {
            if (i) row[used++] = ' ';
            row[used++] = digits[bytes[at + i] >> 4];
            row[used++] = digits[bytes[at + i] & 15u];
        }
        row[used] = '\0';
        IOLog("Yoga I2C: %s[%04x]=%s\n", tag, at, row);
    }
}

// 30-byte HID descriptor: length, version, report descriptor register and the
// input/output/command/data registers, then the vendor, product and version ids.
bool parseHidDesc(const uint8_t *bytes, uint32_t got, HidDesc *out)
{
    out->valid = false;
    if (!bytes || got < kDescriptorBytes) return false;
    const uint32_t length = bytes[0] | (static_cast<uint32_t>(bytes[1]) << 8);
    if (length != kDescriptorBytes) return false;
    const auto field = [bytes](unsigned at) {
        return static_cast<uint16_t>(bytes[at] | (static_cast<uint32_t>(bytes[at + 1]) << 8));
    };
    out->len = static_cast<uint16_t>(length);
    out->bcd = field(2);
    out->reportLen = field(4);
    out->reportReg = field(6);
    out->inputReg = field(8);
    out->maxIn = field(10);
    out->outReg = field(12);
    out->maxOut = field(14);
    out->cmdReg = field(16);
    out->dataReg = field(18);
    out->vid = field(20);
    out->pid = field(22);
    out->ver = field(24);
    out->valid = true;
    return true;
}

// T2 front: keyboard HID descriptor at 0x5 register 0x20. Failure here must not
// affect the touchpad steps, so this stage only reports.
void stageKeyboardDescriptor()
{
    uint8_t descriptor[kDescriptorBytes] = {0};
    const uint8_t request[2] = {static_cast<uint8_t>(kKeyboardDescReg & 0xffu),
                                static_cast<uint8_t>((kKeyboardDescReg >> 8) & 0xffu)};
    uint32_t lastIrq = 0;
    const bool wrote = i2cWrite(kKeyboardAddr, request, 2, &lastIrq);
    IOLog("Yoga I2C: kbd write addr=%x reg=%#x len=2 done=%u m_irq=%08x\n", kKeyboardAddr,
          kKeyboardDescReg, wrote ? 1u : 0u, lastIrq);
    if (!wrote) {
        recover(lastIrq);
        return;
    }
    uint32_t got = 0;
    lastIrq = 0;
    const bool read = i2cRead(kKeyboardAddr, descriptor, kDescriptorBytes, &got, &lastIrq);
    IOLog("Yoga I2C: kbd read  addr=%x len=%u got=%u done=%u m_irq=%08x\n", kKeyboardAddr,
          kDescriptorBytes, got, read ? 1u : 0u, lastIrq);
    if (!read) recover(lastIrq);
    if (!parseHidDesc(descriptor, got, &gKeyboard)) {
        IOLog("Yoga I2C: skip kbd-hid len=%u\n", got);
        return;
    }
    IOLog("Yoga I2C: kbd hid len=%u bcd=%04x report_len=%u report_reg=%#x input_reg=%#x "
          "max_in=%u out_reg=%#x max_out=%u cmd_reg=%#x data_reg=%#x vid=%04x pid=%04x ver=%04x\n",
          static_cast<uint32_t>(gKeyboard.len), static_cast<uint32_t>(gKeyboard.bcd),
          static_cast<uint32_t>(gKeyboard.reportLen), static_cast<uint32_t>(gKeyboard.reportReg),
          static_cast<uint32_t>(gKeyboard.inputReg), static_cast<uint32_t>(gKeyboard.maxIn),
          static_cast<uint32_t>(gKeyboard.outReg), static_cast<uint32_t>(gKeyboard.maxOut),
          static_cast<uint32_t>(gKeyboard.cmdReg), static_cast<uint32_t>(gKeyboard.dataReg),
          static_cast<uint32_t>(gKeyboard.vid), static_cast<uint32_t>(gKeyboard.pid),
          static_cast<uint32_t>(gKeyboard.ver));
}

// T1 and T2 back: the touchpad's report descriptor, then the keyboard's, whose
// length and register come from the descriptor parsed above. gReportDesc is
// reused, so each one is dumped before the next read starts.
void stageReportDescriptors()
{
    if (gTouchpad.valid && gTouchpad.reportLen &&
        static_cast<uint32_t>(gTouchpad.reportLen) <= kMaxReportDesc) {
        uint32_t got = 0;
        uint32_t lastIrq = 0;
        const bool done = readRegister(kTouchpadAddr, gTouchpad.reportReg, gReportDesc,
                                       gTouchpad.reportLen, &got, &lastIrq);
        IOLog("Yoga I2C: rdesc len=%u got=%u done=%u m_irq=%08x\n",
              static_cast<uint32_t>(gTouchpad.reportLen), got, done ? 1u : 0u, lastIrq);
        if (got) dumpRows("rdesc", gReportDesc, got);
    } else {
        IOLog("Yoga I2C: skip rdesc len=%u\n", static_cast<uint32_t>(gTouchpad.reportLen));
    }

    if (gKeyboard.valid && gKeyboard.reportLen &&
        static_cast<uint32_t>(gKeyboard.reportLen) <= kMaxReportDesc) {
        uint32_t got = 0;
        uint32_t lastIrq = 0;
        const bool done = readRegister(kKeyboardAddr, gKeyboard.reportReg, gReportDesc,
                                       gKeyboard.reportLen, &got, &lastIrq);
        IOLog("Yoga I2C: kdesc len=%u got=%u done=%u m_irq=%08x\n",
              static_cast<uint32_t>(gKeyboard.reportLen), got, done ? 1u : 0u, lastIrq);
        if (got) dumpRows("kdesc", gReportDesc, got);
    } else {
        IOLog("Yoga I2C: skip kdesc len=%u\n", static_cast<uint32_t>(gKeyboard.reportLen));
    }
}

// SET_POWER(ON): command register, payload {report id/type 0, opcode 0x08}, then
// the 60 ms settle Linux uses. A NACK is retried exactly once.
void powerOn(uint32_t address, const HidDesc &desc, const char *tag)
{
    if (!desc.valid || !desc.cmdReg) {
        IOLog("Yoga I2C: skip %s len=%u\n", tag, static_cast<uint32_t>(desc.cmdReg));
        return;
    }
    const uint8_t payload[2] = {0x00, kSetPowerOpcode};
    const uint32_t payloadBytes = static_cast<uint32_t>(sizeof(payload));
    const uint32_t frameBytes = 2 + payloadBytes;
    uint32_t lastIrq = 0;
    bool done = writeRegister(address, desc.cmdReg, payload, payloadBytes, &lastIrq);
    IOLog("Yoga I2C: wreg addr=%x reg=%#x len=%u done=%u m_irq=%08x\n", address,
          static_cast<uint32_t>(desc.cmdReg), frameBytes, done ? 1u : 0u, lastIrq);
    bool retried = false;
    if (!done && (lastIrq & GENI_M_GP_IRQ_1)) {
        IODelay(1000);
        lastIrq = 0;
        done = writeRegister(address, desc.cmdReg, payload, payloadBytes, &lastIrq);
        retried = true;
    }
    for (unsigned i = 0; i < 60; ++i) IODelay(1000);
    IOLog("Yoga I2C: %s addr=%x state=0 done=%u m_irq=%08x%s\n", tag, address, done ? 1u : 0u,
          lastIrq, retried ? " try=1" : "");
}

// SET_POWER(SLEEP) with report id 1, so the following SET_POWER(ON) and RESET
// start from a defined state. Same skeleton as powerOn().
void sleepDevice(uint32_t address, const HidDesc &desc, const char *tag)
{
    if (!desc.valid || !desc.cmdReg) {
        IOLog("Yoga I2C: skip %s sleep\n", tag);
        return;
    }
    const uint8_t payload[2] = {0x01, kSetPowerOpcode};
    const uint32_t payloadBytes = static_cast<uint32_t>(sizeof(payload));
    const uint32_t frameBytes = 2 + payloadBytes;
    uint32_t lastIrq = 0;
    bool done = writeRegister(address, desc.cmdReg, payload, payloadBytes, &lastIrq);
    IOLog("Yoga I2C: wreg addr=%x reg=%#x len=%u done=%u m_irq=%08x\n", address,
          static_cast<uint32_t>(desc.cmdReg), frameBytes, done ? 1u : 0u, lastIrq);
    bool retried = false;
    if (!done && (lastIrq & GENI_M_GP_IRQ_1)) {
        IODelay(1000);
        lastIrq = 0;
        done = writeRegister(address, desc.cmdReg, payload, payloadBytes, &lastIrq);
        retried = true;
    }
    for (unsigned i = 0; i < 60; ++i) IODelay(1000);
    IOLog("Yoga I2C: %s sleep done=%u m_irq=%08x%s\n", tag, done ? 1u : 0u, lastIrq,
          retried ? " try=1" : "");
}

// i2c-hid RESET: command register, payload {report id/type 0, opcode 0x01}.
// Linux does this right after SET_POWER(ON) and before reading report
// descriptors; without it devices stay in a state where they never buffer
// input reports (and never raise the interrupt), which is exactly what the
// I2b hardware run showed. Then wait ~100 ms like i2c_hid_reset does, sampling
// the interrupt pad every millisecond to see whether the device acknowledges.
void resetDevice(uint32_t address, const HidDesc &desc, const char *tag, uint32_t gpioNum)
{
    if (!desc.valid || !desc.cmdReg) {
        IOLog("Yoga I2C: skip %s reset\n", tag);
        return;
    }
    const uint8_t payload[2] = {0x00, kResetOpcode};
    const uint32_t payloadBytes = static_cast<uint32_t>(sizeof(payload));
    const uint32_t frameBytes = 2 + payloadBytes;
    uint32_t lastIrq = 0;
    bool done = writeRegister(address, desc.cmdReg, payload, payloadBytes, &lastIrq);
    IOLog("Yoga I2C: rcmd addr=%x reg=%#x len=%u done=%u m_irq=%08x\n", address,
          static_cast<uint32_t>(desc.cmdReg), frameBytes, done ? 1u : 0u, lastIrq);
    bool retried = false;
    if (!done && (lastIrq & GENI_M_GP_IRQ_1)) {
        IODelay(1000);
        lastIrq = 0;
        done = writeRegister(address, desc.cmdReg, payload, payloadBytes, &lastIrq);
        retried = true;
    }
    unsigned ackLow = 0;
    for (unsigned i = 0; i < 100; ++i) {  // 100 ms settle (Linux)
        if (!gpioLevel(gpioNum)) ++ackLow;
        IODelay(1000);
    }
    IOLog("Yoga I2C: %s reset done=%u m_irq=%08x ack_low=%u/100%s\n", tag, done ? 1u : 0u, lastIrq,
          ackLow, retried ? " try=1" : "");
}

// One bare input read (no register prefix). The first two bytes are the little
// endian length of what follows. A stalled or NACKed read is a normal outcome on
// an idle device: report it, recover, never retry.
void readInput(uint32_t address, const HidDesc &desc, const char *tag)
{
    if (!desc.valid || !desc.maxIn || static_cast<uint32_t>(desc.maxIn) > kMaxInput) {
        IOLog("Yoga I2C: skip %s len=%u\n", tag, static_cast<uint32_t>(desc.maxIn));
        return;
    }
    const uint32_t length = desc.maxIn;
    uint32_t got = 0;
    uint32_t lastIrq = 0;
    const bool done = i2cRead(address, gInputBuf, length, &got, &lastIrq);
    const uint32_t plen = got >= 2 ? (gInputBuf[0] | (static_cast<uint32_t>(gInputBuf[1]) << 8)) : 0;
    uint32_t body = plen > 2 ? plen - 2 : 0;
    if (body > 16) body = 16;
    if (body > got) body = got;
    if (got >= 2 && body > got - 2) body = got - 2;
    static const char digits[] = "0123456789abcdef";
    char text[16 * 3];
    unsigned used = 0;
    for (uint32_t i = 0; i < body; ++i) {
        if (i) text[used++] = ' ';
        text[used++] = digits[gInputBuf[2 + i] >> 4];
        text[used++] = digits[gInputBuf[2 + i] & 15u];
    }
    text[used] = '\0';
    IOLog("Yoga I2C: %s addr=%x len=%u got=%u done=%u m_irq=%08x plen=%u data=%s\n", tag, address,
          length, got, done ? 1u : 0u, lastIrq, plen, text);
    if (!done) recover(lastIrq);
}

// T3 and T4: power both devices, then read one input report from each.
void stagePowerAndInput()
{
    // sleep -> power on -> reset -> read, for both devices, so RESET lands on a
    // state the device has already acknowledged twice.
    sleepDevice(kTouchpadAddr, gTouchpad, "tp");
    sleepDevice(kKeyboardAddr, gKeyboard, "kbd");
    powerOn(kTouchpadAddr, gTouchpad, "power");
    powerOn(kKeyboardAddr, gKeyboard, "kbd power");
    resetDevice(kTouchpadAddr, gTouchpad, "tp", kPadIntGpio);
    resetDevice(kKeyboardAddr, gKeyboard, "kbd", kIntGpio);
    // I2e: Linux finish_hwreset sends SET_POWER(ON) after RESET for QTEC; ELAN
    // carries NO_WAKEUP_AFTER_RESET, so the touchpad is deliberately skipped.
    powerOn(kKeyboardAddr, gKeyboard, "kbd wake");
    readInput(kTouchpadAddr, gTouchpad, "input");
    readInput(kKeyboardAddr, gKeyboard, "kbd input");
    // I2e: QTEC quirk RE_POWER_ON, one more SET_POWER(ON) at the end.
    powerOn(kKeyboardAddr, gKeyboard, "kbd repower");
}

// ---- I2: the keyboard polling thread ----

// One input report body, already stripped of its two length bytes. ID 1 is the
// boot keyboard (modifier bitmap plus six USB HID usage page 0x07 key codes),
// ID 2 the consumer control flags (mute/volume/play/brightness).
void logReport(uint8_t id, const uint8_t *body, uint32_t len)
{
    if (id == 1 && len >= 9) {
        IOLog("Yoga Kbd: report id=1 mods=%02x keys=%02x %02x %02x %02x %02x %02x\n",
              static_cast<unsigned>(body[1]), static_cast<unsigned>(body[3]),
              static_cast<unsigned>(body[4]), static_cast<unsigned>(body[5]),
              static_cast<unsigned>(body[6]), static_cast<unsigned>(body[7]),
              static_cast<unsigned>(body[8]));
    } else if (id == 2 && len >= 3) {
        const uint32_t flags = body[1] | (static_cast<uint32_t>(body[2]) << 8);
        IOLog("Yoga Kbd: report id=2 flags=%04x\n", flags);
    } else {
        static const char digits[] = "0123456789abcdef";
        char text[12 * 3];
        const uint32_t shown = len < 12 ? len : 12;
        unsigned used = 0;
        for (uint32_t i = 0; i < shown; ++i) {
            if (i) text[used++] = ' ';
            text[used++] = digits[body[i] >> 4];
            text[used++] = digits[body[i] & 15u];
        }
        text[used] = '\0';
        IOLog("Yoga Kbd: report id=%u len=%u data=%s\n", static_cast<unsigned>(id), len, text);
    }
}

// Same three shapes as logReport(), prefixed so the bare-read path and the
// register-read path stay distinguishable in the log; logReport() itself is
// untouched.
void logBareReport(uint8_t id, const uint8_t *body, uint32_t len)
{
    if (id == 1 && len >= 9) {
        IOLog("Yoga Kbd: bare report id=1 mods=%02x keys=%02x %02x %02x %02x %02x %02x\n",
              static_cast<unsigned>(body[1]), static_cast<unsigned>(body[3]),
              static_cast<unsigned>(body[4]), static_cast<unsigned>(body[5]),
              static_cast<unsigned>(body[6]), static_cast<unsigned>(body[7]),
              static_cast<unsigned>(body[8]));
    } else if (id == 2 && len >= 3) {
        const uint32_t flags = body[1] | (static_cast<uint32_t>(body[2]) << 8);
        IOLog("Yoga Kbd: bare report id=2 flags=%04x\n", flags);
    } else {
        static const char digits[] = "0123456789abcdef";
        char text[12 * 3];
        const uint32_t shown = len < 12 ? len : 12;
        unsigned used = 0;
        for (uint32_t i = 0; i < shown; ++i) {
            if (i) text[used++] = ' ';
            text[used++] = digits[body[i] >> 4];
            text[used++] = digits[body[i] & 15u];
        }
        text[used] = '\0';
        IOLog("Yoga Kbd: bare report id=%u len=%u data=%s\n", static_cast<unsigned>(id), len, text);
    }
}

// GET_REPORT(input, report 1): write the four byte command to cmd_reg, then bare
// recv. byte0 = report_type(1=input)<<4 | report_id(1) = 0x11, byte1 = opcode
// 0x02, bytes 2-3 = data register little endian (0x6000 here), which is where
// the device puts the requested report. No retry, no recover: this is a probe.
void getReport(const HidDesc &desc)
{
    static const char digits[] = "0123456789abcdef";
    uint8_t reply[16] = {0};
    uint32_t got = 0;
    uint32_t lastIrq = 0;
    bool done = false;
    uint32_t plen = 0;
    if (desc.valid && desc.cmdReg) {
        const uint8_t payload[4] = {0x11, 0x02, static_cast<uint8_t>(desc.dataReg & 0xffu),
                                    static_cast<uint8_t>((desc.dataReg >> 8) & 0xffu)};
        if (writeRegister(kKeyboardAddr, desc.cmdReg, payload,
                          static_cast<uint32_t>(sizeof(payload)), &lastIrq)) {
            lastIrq = 0;
            done = i2cRead(kKeyboardAddr, reply, 11, &got, &lastIrq);
        }
    }
    if (got >= 2) plen = reply[0] | (static_cast<uint32_t>(reply[1]) << 8);
    char text[32];
    uint32_t body = got > 2 ? got - 2 : 0;
    if (body > 9) body = 9;
    unsigned used = 0;
    for (uint32_t i = 0; i < body; ++i) {
        if (i) text[used++] = ' ';
        text[used++] = digits[reply[2 + i] >> 4];
        text[used++] = digits[reply[2 + i] & 15u];
    }
    text[used] = '\0';
    IOLog("Yoga Kbd: getrep done=%u got=%u plen=%u data=%s\n", done ? 1u : 0u, got, plen, text);
}

// Never returns: one bare read of the input register every 15 ms, decoded only
// when the report body changes. Idle reads answer plen=0 and log nothing, and a
// failed read backs off instead of touching the bus again right away.
void keyboardWorker(void *, wait_result_t)
{
    const uint32_t length = static_cast<uint32_t>(gKeyboard.maxIn);
    uint64_t polls = 0, reports = 0, changes = 0, errors = 0, ticks = 0;
    uint64_t kbdLowTicks = 0, padLowTicks = 0, kbdFalling = 0;
    uint64_t bareSeen = 0;
    uint32_t lastKbdLevel = 1;
    uint32_t logged = 0, suppressed = 0;
    uint8_t lastBody[kLastBody] = {0};
    uint32_t lastLen = 0;
    uint8_t lastId = 0;
    uint8_t lastBareBody[kLastBody] = {0};
    uint32_t lastBareLen = 0;
    uint8_t lastBareId = 0;
    for (;;) {
        IOSleep(kPollMs);
        ++ticks;
        if ((ticks % 400) == 0) {
            IOLog("Yoga Kbd: alive ticks=%llu errors=%llu\n",
                  static_cast<unsigned long long>(ticks), static_cast<unsigned long long>(errors));
        }
        uint32_t got = 0;
        uint32_t lastIrq = 0;
        // I2d: the bare read never carried a report, so poll the input register
        // explicitly. Same buffer, same two-byte length prefix as before.
        const bool done =
            readRegister(kKeyboardAddr, gKeyboard.inputReg, gInputBuf, length, &got, &lastIrq);
        // I2b diagnostics: sample both interrupt pads on every tick, read only.
        const uint32_t kbdLevel = gpioLevel(kIntGpio);
        const uint32_t padLevel = gpioLevel(kPadIntGpio);
        if (!kbdLevel) ++kbdLowTicks;
        if (!padLevel) ++padLowTicks;
        if (lastKbdLevel && !kbdLevel) ++kbdFalling;
        lastKbdLevel = kbdLevel;
        if (!done || got < length) {
            ++errors;
            if (errors <= 5 || (errors % 200) == 0) {
                IOLog("Yoga Kbd: poll error=%llu done=%u got=%u m_irq=%08x\n",
                      static_cast<unsigned long long>(errors), done ? 1u : 0u, got, lastIrq);
            }
            IOSleep(50);
            continue;
        }
        ++polls;
        const uint32_t plen = gInputBuf[0] | (static_cast<uint32_t>(gInputBuf[1]) << 8);
        if (!plen) {
            // Idle: nothing to report.
        } else if (plen < 3 || plen > length) {
            if (errors == 0 || (polls % 200) == 0) IOLog("Yoga Kbd: odd plen=%u\n", plen);
        } else {
            ++reports;
            const uint8_t *body = gInputBuf + 2;
            const uint32_t bodyLen = plen - 2;
            const uint8_t id = body[0];
            bool same = (id == lastId) && (bodyLen == lastLen) && (bodyLen <= kLastBody);
            if (same) same = memcmp(body, lastBody, bodyLen) == 0;
            if (!same) {
                ++changes;
                const uint32_t keep = bodyLen <= kLastBody ? bodyLen : kLastBody;
                memcpy(lastBody, body, keep);
                lastLen = bodyLen;
                lastId = id;
                if (logged < kWindowLines) {
                    ++logged;
                    logReport(id, body, bodyLen);
                } else {
                    ++suppressed;
                }
            }
        }
        // I2f: Linux delivers input reports with a bare i2c_master_recv
        // (i2c_hid_get_input), while a register read is only a state snapshot,
        // so poll both. Own stack buffer: the two decoders must not share one.
        {
            uint8_t bareBuf[16];
            uint32_t bareGot = 0;
            uint32_t bareIrq = 0;
            const bool bareDone = i2cRead(kKeyboardAddr, bareBuf, length, &bareGot, &bareIrq);
            if (!bareDone || bareGot < 2) {
                ++errors;
                if (errors <= 5 || (errors % 200) == 0) {
                    IOLog("Yoga Kbd: bare error=%llu done=%u got=%u m_irq=%08x\n",
                          static_cast<unsigned long long>(errors), bareDone ? 1u : 0u, bareGot,
                          bareIrq);
                }
                IOSleep(50);
            } else {
                const uint32_t barePlen = bareBuf[0] | (static_cast<uint32_t>(bareBuf[1]) << 8);
                if (barePlen) {
                    ++bareSeen;
                    if (barePlen < 3 || barePlen > bareGot) {
                        if (errors == 0 || (ticks % 200) == 0)
                            IOLog("Yoga Kbd: bare odd plen=%u\n", barePlen);
                        ++errors;
                    } else {
                        const uint8_t *bbody = bareBuf + 2;
                        const uint32_t blen = barePlen - 2;
                        const uint8_t bid = bbody[0];
                        bool same = (bid == lastBareId) && (blen == lastBareLen) &&
                                    (blen <= kLastBody);
                        if (same) same = memcmp(bbody, lastBareBody, blen) == 0;
                        if (!same) {
                            const uint32_t keep = blen <= kLastBody ? blen : kLastBody;
                            memcpy(lastBareBody, bbody, keep);
                            lastBareLen = blen;
                            lastBareId = bid;
                            if (logged < kWindowLines) {
                                ++logged;
                                logBareReport(bid, bbody, blen);
                            } else {
                                ++suppressed;
                            }
                        }
                    }
                }
            }
        }
        if ((ticks % 100) == 0) getReport(gKeyboard);
        if ((ticks % kWindowTicks) == 0) {
            // I2b: two register reads at the window edge, after the poll loop has
            // already drained the bare input buffer for this tick.
            {
                uint32_t got = 0;
                uint32_t lastIrq = 0;
                const bool done = readRegister(kKeyboardAddr, gKeyboard.inputReg, gInputBuf,
                                               length, &got, &lastIrq);
                const uint32_t plen =
                    got >= 2 ? (gInputBuf[0] | (static_cast<uint32_t>(gInputBuf[1]) << 8)) : 0;
                // I2c: dump the payload so the register content is visible.
                static const char digits[] = "0123456789abcdef";
                char text[11 * 3];
                uint32_t body = got > 2 ? got - 2 : 0;
                if (body > 11) body = 11;
                unsigned used = 0;
                for (uint32_t i = 0; i < body; ++i) {
                    if (i) text[used++] = ' ';
                    text[used++] = digits[gInputBuf[2 + i] >> 4];
                    text[used++] = digits[gInputBuf[2 + i] & 15u];
                }
                text[used] = '\0';
                IOLog("Yoga Kbd: regread in reg=%04x done=%u got=%u plen=%u m_irq=%08x data=%s\n",
                      static_cast<unsigned>(gKeyboard.inputReg & 0xffffu), done ? 1u : 0u, got,
                      plen, lastIrq, text);
            }
            {
                uint32_t got = 0;
                uint32_t lastIrq = 0;
                const bool done = readRegister(kKeyboardAddr, gKeyboard.dataReg, gInputBuf,
                                               length, &got, &lastIrq);
                const uint32_t plen =
                    got >= 2 ? (gInputBuf[0] | (static_cast<uint32_t>(gInputBuf[1]) << 8)) : 0;
                IOLog("Yoga Kbd: regread data reg=%04x done=%u got=%u plen=%u m_irq=%08x\n",
                      static_cast<unsigned>(gKeyboard.dataReg & 0xffffu), done ? 1u : 0u, got,
                      plen, lastIrq);
            }
            IOLog("Yoga Kbd: poll ticks=%llu polls=%llu reports=%llu changes=%llu errors=%llu "
                  "suppressed=%u gpio67 low=%llu fall=%llu pad low=%llu bare=%llu\n",
                  static_cast<unsigned long long>(ticks), static_cast<unsigned long long>(polls),
                  static_cast<unsigned long long>(reports),
                  static_cast<unsigned long long>(changes),
                  static_cast<unsigned long long>(errors), suppressed,
                  static_cast<unsigned long long>(kbdLowTicks),
                  static_cast<unsigned long long>(kbdFalling),
                  static_cast<unsigned long long>(padLowTicks),
                  static_cast<unsigned long long>(bareSeen));
            logged = 0;
            suppressed = 0;
            kbdLowTicks = 0;
            padLowTicks = 0;
            kbdFalling = 0;
            bareSeen = 0;
        }
    }
}

// Starts the polling thread. True means the register mappings must stay alive.
bool startKeyboardWorker()
{
    if (!gKeyboard.valid || gKeyboard.maxIn < 3 ||
        static_cast<uint32_t>(gKeyboard.maxIn) > kMaxInput) return false;
    thread_t thread = nullptr;
    if (kernel_thread_start(keyboardWorker, nullptr, &thread) != KERN_SUCCESS) {
        IOLog("Yoga Kbd: poll thread failed\n");
        return false;
    }
    thread_deallocate(thread);
    IOLog("Yoga Kbd: poll started max_in=%u interval_ms=%u\n",
          static_cast<uint32_t>(gKeyboard.maxIn), kPollMs);
    return true;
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
          "max_in=%u out_reg=%#x max_out=%u cmd_reg=%#x data_reg=%#x vid=%04x pid=%04x ver=%04x\n",
          hidLength, field(2), field(4), field(6), field(8), field(10), field(12),
          field(14), field(16), field(18), field(20), field(22), field(24));
    // I1 keeps these fields for the report descriptor and power stages.
    parseHidDesc(descriptor, got, &gTouchpad);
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
    bool keep = false;  // the polling thread keeps using the SE, so no drop()
    if (!seMapped || !wrapMapped || !tlmmMapped) {
        IOLog("Yoga I2C: map-missing se=%u wrap=%u tlmm=%u\n", seMapped ? 1u : 0u,
              wrapMapped ? 1u : 0u, tlmmMapped ? 1u : 0u);
    } else {
        completed = stageIdentity() && stagePins() && stageInit() && stageClock() && stageTransfer();
        if (completed) {
            stageKeyboardDescriptor();  // T2 front: keyboard descriptor at 0x5
            stageReportDescriptors();   // T1 + T2 back: both report descriptors
            stagePowerAndInput();       // T3 + T4: SET_POWER(ON) and one input report
            keep = startKeyboardWorker();
        }
    }
    if (!keep) {
        drop(se);
        drop(wrap);
        drop(tlmm);
    }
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
