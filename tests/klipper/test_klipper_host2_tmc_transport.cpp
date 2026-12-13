// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_host2_tmc_transport.cpp
 * @brief KLIPPY-062 — host2 TMC transport parity: the UART single-wire
 *        framing (10-bit serial frames, sync nibble, address, register,
 *        CRC8) and the SPI chain datagram (write flag, 40-bit frame,
 *        CRC8), driven through the real loopback MCU so the assertions
 *        are on the bytes the firmware would actually shift out.
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "host2_mcu_fixture.hpp"

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/TmcComm.hpp"
#include "tether/klipper/host/TmcField.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

// ---------------------------------------------------------------------------
// Independent wire-format helpers (upstream tmcuart.py / logextract.py)
// ---------------------------------------------------------------------------

/// Upstream _calc_crc8 (CRC8-ATM, LSB-first).
uint8_t crc8(const std::vector<uint8_t>& data)
{
    uint8_t crc = 0;
    for (uint8_t b : data) {
        for (int i = 0; i < 8; ++i) {
            if (((crc >> 7) ^ (b & 0x01)) != 0)
                crc = static_cast<uint8_t>((crc << 1) ^ 0x07);
            else
                crc = static_cast<uint8_t>(crc << 1);
            b = static_cast<uint8_t>(b >> 1);
        }
    }
    return crc;
}

/// Upstream _add_serial_bits: 10-bit frames (start bit 0, 8 data bits
/// LSB-first, stop bit set), packed little-endian into bytes.
std::vector<uint8_t> frameBits(const std::vector<uint8_t>& data)
{
    std::vector<uint8_t> out;
    uint64_t acc = 0;
    int nbits = 0;
    for (uint8_t d : data) {
        acc |= (static_cast<uint64_t>(d) << 1 | 0x200) << nbits;
        nbits += 10;
        while (nbits >= 8) {
            out.push_back(static_cast<uint8_t>(acc & 0xff));
            acc >>= 8;
            nbits -= 8;
        }
    }
    if (nbits > 0)
        out.push_back(static_cast<uint8_t>(acc & 0xff));
    return out;
}

/// Inverse of frameBits: recover the payload and verify start/stop bits.
std::optional<std::vector<uint8_t>> unframeBits(const std::string& data)
{
    std::vector<uint8_t> out;
    uint64_t acc = 0;
    int nbits = 0;
    for (uint8_t b : data) {
        acc |= static_cast<uint64_t>(b) << nbits;
        nbits += 8;
        while (nbits >= 10) {
            const uint64_t frame = acc & 0x3ff;
            acc >>= 10;
            nbits -= 10;
            if ((frame & 1) != 0 || (frame & 0x200) == 0)
                return std::nullopt;
            out.push_back(static_cast<uint8_t>((frame >> 1) & 0xff));
        }
    }
    return out;
}

std::vector<uint8_t> readPayload(uint8_t sync, uint8_t addr, uint8_t reg)
{
    std::vector<uint8_t> msg = {sync, addr, reg};
    msg.push_back(crc8(msg));
    return msg;
}

std::vector<uint8_t> writePayload(uint8_t sync, uint8_t addr, uint8_t reg,
                                  uint32_t val)
{
    std::vector<uint8_t> msg = {sync, addr, reg,
                                static_cast<uint8_t>(val >> 24),
                                static_cast<uint8_t>(val >> 16),
                                static_cast<uint8_t>(val >> 8),
                                static_cast<uint8_t>(val)};
    msg.push_back(crc8(msg));
    return msg;
}

/// Bytes-valued ParamValue (the wire's %*s type).
protocol::ParamValue bytesParam(const std::string& data)
{
    protocol::ParamValue p;
    p.bytes.assign(data.begin(), data.end());
    p.isInteger = false;
    return p;
}

/// Await a Task<T> from a test (Task exposes no value accessor).
template<typename T>
Task<void> awaitInto(Task<T> task, std::optional<T>& out)
{
    out = co_await std::move(task);
}

// ---------------------------------------------------------------------------
// Firmware-side TMC SPI model
// ---------------------------------------------------------------------------

/// Models a TMC driver's SPI shift register: every 40-bit frame is
/// {addr|w, b3, b2, b1, b0}; a write (bit 7 of the address byte) updates
/// a per-group register file, a read returns it. The TMC returns its
/// response ONE TRANSACTION LATE — the bytes clocked out during a
/// transfer belong to the previous transfer's frames.  This is why
/// upstream reg_read sends the same command twice (the first primes the
/// response pipeline) and reg_write follows the write frame with a
/// dummy read whose response carries the write result.
///
/// Each 5-byte group of the datagram is an independent "chip"; the
/// host slices the response at (chain_len - chain_pos) * 5, so group
/// indexing here is positional, not semantic.
struct TmcSpiEmu {
    void attach(device::KlipperDevice& dev)
    {
        dev.onCommand("spi_send oid=%c data=%*s",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2)
                              process(dev, p, false);
                      });
        dev.onCommand("spi_transfer oid=%c data=%*s",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2)
                              process(dev, p, true);
                      });
    }

    /// Every wire datagram, for frame assertions (in arrival order,
    /// tagged by whether it was a send or a transfer).
    struct Frame {
        bool transfer;
        std::vector<uint8_t> data;
    };
    std::vector<Frame> frames;

    /// Preset a register value: group = datagram frame index
    /// (chain_len - chain_pos), addr = 7-bit register address.  Applies
    /// to every SPI oid — the tests run a single SPI object.
    void setReg(int group, int addr, uint32_t value)
    {
        preset[group][addr] = value;
    }

    /// Status byte reported by each group (TMC status: SG_RESULT etc).
    void setStatus(int group, uint8_t status) { statusByte[group] = status; }

private:
    void process(device::KlipperDevice& dev,
                 const std::vector<protocol::ParamValue>& p, bool respond)
    {
        const int oid = static_cast<int>(p[0].integer);
        const std::vector<uint8_t>& data = p[1].bytes;
        frames.push_back({respond, data});

        // The response owed to THIS transfer was computed from the
        // previous transaction's frames.
        std::vector<uint8_t> resp = pending[oid];
        if (resp.size() != data.size())
            resp.assign(data.size(), 0);

        // Decode this transaction's frames and compute the response
        // the NEXT transfer will return.
        std::vector<uint8_t> next(data.size(), 0);
        const size_t groups = data.size() / 5;
        for (size_t g = 0; g < groups; ++g) {
            const uint8_t* f = data.data() + g * 5;
            const int grp = static_cast<int>(g);
            const uint8_t st = statusFor(grp);
            uint8_t* r = next.data() + g * 5;
            r[0] = st;
            const int addr = f[0] & 0x7f;
            uint32_t val;
            if (f[0] & 0x80) {
                // Write: store big-endian value, echo it back.
                val = (static_cast<uint32_t>(f[1]) << 24) |
                      (static_cast<uint32_t>(f[2]) << 16) |
                      (static_cast<uint32_t>(f[3]) << 8) |
                      static_cast<uint32_t>(f[4]);
                file[key(oid, grp)][addr] = val;
            } else {
                val = regValue(oid, grp, addr);
            }
            r[1] = static_cast<uint8_t>(val >> 24);
            r[2] = static_cast<uint8_t>(val >> 16);
            r[3] = static_cast<uint8_t>(val >> 8);
            r[4] = static_cast<uint8_t>(val);
        }
        pending[oid] = std::move(next);

        if (respond) {
            dev.sendResponse("spi_transfer_response oid=%c response=%*s",
                             {p[0], bytesParam(std::string(
                                          reinterpret_cast<const char*>(
                                              resp.data()),
                                          resp.size()))});
        }
    }

    /// Written values win over presets; presets win over zero.
    uint32_t regValue(int oid, int group, int addr) const
    {
        auto fit = file.find(key(oid, group));
        if (fit != file.end()) {
            auto ait = fit->second.find(addr);
            if (ait != fit->second.end())
                return ait->second;
        }
        auto git = preset.find(group);
        if (git == preset.end())
            return 0;
        auto ait = git->second.find(addr);
        return ait == git->second.end() ? 0 : ait->second;
    }

    uint8_t statusFor(int group) const
    {
        auto it = statusByte.find(group);
        return it == statusByte.end() ? 0 : it->second;
    }

    static int key(int oid, int group) { return oid * 1024 + group; }

    std::map<int, std::map<int, uint32_t>> file;    // key(oid,group) -> regs
    std::map<int, std::map<int, uint32_t>> preset;  // group -> addr -> val
    std::map<int, uint8_t> statusByte;              // group -> status
    std::map<int, std::vector<uint8_t>> pending;    // oid -> owed response
};

std::string minimalConfig()
{
    return "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
           "[toolhead]\n"
           "kinematics = cartesian\n"
           "max_velocity = 200\n"
           "max_accel = 2000\n\n"
           "[tmc2209 stepper_x]\n"
           "uart_pin = mcu:PC0\n"
           "uart_address = 0\n"
           "run_current = 0.8\n\n"
           "[tmc2130 stepper_x]\n"
           "cs_pin = mcu:PC1\n"
           "spi_software_sclk_pin = mcu:PC2\n"
           "spi_software_mosi_pin = mcu:PC3\n"
           "spi_software_miso_pin = mcu:PC4\n"
           "run_current = 0.8\n";
}

struct TmcFixture {
    TmcFixture() : f(minimalConfig())
    {
        // Firmware side of tmcuart_send: record the bytes the host wrote
        // and answer read requests with the queued reply.
        f.dev_->onCommand(
            "tmcuart_send oid=%c write=%*s read=%c",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 3)
                    return;
                written.assign(p[1].bytes.begin(), p[1].bytes.end());
                // Host write frames are 8 payload bytes with sync 0xf5
                // and the register's bit 7 set (upstream _write_reg).
                if (auto req = unframeBits(written);
                    req && req->size() == 8 && (*req)[0] == 0xf5 &&
                    ((*req)[2] & 0x80) != 0)
                    lastWrite = written;
                if (p[2].integer == 0 || !replyValid)
                    return;
                // Answer IFCNT with an incrementing counter so the write
                // handshake (read IFCNT, write, read IFCNT) succeeds.
                uint8_t reg = 0;
                if (auto req = unframeBits(written); req && req->size() >= 3)
                    reg = (*req)[2];
                if (reg == kIfcntReg) {
                    ifcnt = static_cast<uint32_t>((ifcnt + 1) & 0xff);
                    const auto framed = frameBits(
                        writePayload(0x05, 0xff, kIfcntReg, ifcnt));
                    f.dev_->sendResponse(
                        "tmcuart_response oid=%c read=%*s",
                        {p[0], bytesParam(std::string(
                                   reinterpret_cast<const char*>(framed.data()),
                                   framed.size()))});
                    return;
                }
                f.dev_->sendResponse("tmcuart_response oid=%c read=%*s",
                                     {p[0], bytesParam(reply)});
            });
        spi.attach(*f.dev_);
    }

    ConfigWrapper config(const std::string& section)
    {
        return ConfigWrapper(f.printer.get(), &f.fileconfig_, f.tracking_,
                             section);
    }

    /// Build the UART transport, then finalize the MCU config (a
    /// transport must register its config commands before finalize).
    std::unique_ptr<McuTmcUart> makeUart(
        TmcFieldHelper& fields,
        const std::map<std::string, uint32_t>& nameToReg)
    {
        ConfigWrapper cfg = config("tmc2209 stepper_x");
        auto uart = std::make_unique<McuTmcUart>(cfg, nameToReg, fields, 0,
                                                 12000000.);
        finalize();
        return uart;
    }

    std::unique_ptr<McuTmcSpiChain> makeChain(int chainLen = 1)
    {
        ConfigWrapper cfg = config("tmc2130 stepper_x");
        auto chain =
            std::make_unique<McuTmcSpiChain>(cfg, chainLen);
        finalize();
        return chain;
    }

    void finalize()
    {
        if (finalized_)
            return;
        f.connectPrinter();
        finalized_ = true;
    }

    static constexpr uint8_t kIfcntReg = 0x02;
    uint32_t ifcnt = 0;
    bool finalized_ = false;
    std::string written;   ///< last frame from the host (framed)
    std::string lastWrite; ///< last *write* frame (sync nibble 0x05)
    std::string reply;   ///< encoded read reply (framed)
    bool replyValid = false;
    HomingFixture f;
    TmcSpiEmu spi;
};

} // namespace

// ---------------------------------------------------------------------------
// UART single-wire framing
// ---------------------------------------------------------------------------

TEST(TmcUartTransport, WriteFrameCarriesSyncAddrRegValueAndCrc)
{
    TmcFixture fx;
    TmcFieldHelper fields({{"DRV_STATUS", {{"sg_result", 0x3ff}}}});
    const std::map<std::string, uint32_t> nameToReg = {
        {"GCONF", 0x00}, {"IFCNT", TmcFixture::kIfcntReg},
        {"DRV_STATUS", 0x6f}};
    auto uart = fx.makeUart(fields, nameToReg);
    // The write handshake reads IFCNT before and after the write, so the
    // fixture must answer reads.
    fx.replyValid = true;

    auto task = uart->setRegister("GCONF", 0x0000000c, std::nullopt);
    fx.f.runUntil([&] { return !fx.lastWrite.empty(); }, 20000);

    // 8 payload bytes -> 10 framed bytes on the wire.
    ASSERT_EQ(fx.lastWrite.size(), 10u) << "unexpected write frame length";
    auto payload = unframeBits(fx.lastWrite);
    ASSERT_TRUE(payload.has_value()) << "malformed start/stop bits";
    // Sync 0xf5, slave address 0, GCONF with the write bit set, value,
    // CRC8 (upstream _encode_write via MCU_TMC_uart._write_reg).
    EXPECT_EQ(*payload, writePayload(0xf5, 0x00, 0x80, 0x0000000c));
    task.detach();
}

TEST(TmcUartTransport, ReadRequestUsesReadSyncNibble)
{
    TmcFixture fx;
    TmcFieldHelper fields({{"DRV_STATUS", {{"sg_result", 0x3ff}}}});
    const std::map<std::string, uint32_t> nameToReg = {{"DRV_STATUS", 0x6f}};
    auto uart = fx.makeUart(fields, nameToReg);

    std::optional<TmcRegRaw> got;
    auto wrapper = awaitInto(uart->getRegisterRaw("DRV_STATUS"), got);
    fx.f.runUntil([&] { return !fx.written.empty(); }, 20000);

    // 4 payload bytes -> 5 framed bytes.
    ASSERT_EQ(fx.written.size(), 5u) << "unexpected read request length";
    auto payload = unframeBits(fx.written);
    ASSERT_TRUE(payload.has_value());
    // Sync 0xf5 (resync + read), address 0, register 0x6f, CRC8.
    EXPECT_EQ(*payload, readPayload(0xf5, 0x00, 0x6f));
    wrapper.detach();
}

TEST(TmcUartTransport, ReadReplyIsDecodedAfterCrcCheck)
{
    TmcFixture fx;
    TmcFieldHelper fields({{"DRV_STATUS", {{"sg_result", 0x3ff}}}});
    const std::map<std::string, uint32_t> nameToReg = {{"DRV_STATUS", 0x6f}};
    auto uart = fx.makeUart(fields, nameToReg);

    // A chip read response is a write-format frame with sync 0x05 and
    // address 0xff (upstream _decode_read / _decode_reg).
    const auto framed =
        frameBits(writePayload(0x05, 0xff, 0x6f, 0x00010203));
    fx.reply = std::string(reinterpret_cast<const char*>(framed.data()),
                           framed.size());
    fx.replyValid = true;
    // Sanity: the framing round-trips.
    ASSERT_EQ(unframeBits(fx.reply),
              writePayload(0x05, 0xff, 0x6f, 0x00010203));

    std::optional<TmcRegRaw> got;
    auto wrapper = awaitInto(uart->getRegisterRaw("DRV_STATUS"), got);
    fx.f.pumpUntil([&] { return got.has_value(); }, 40000);
    ASSERT_TRUE(got.has_value()) << "register read did not complete";
    EXPECT_EQ(got->data, 0x00010203u);
    wrapper.detach();
}

TEST(TmcUartTransport, CorruptReplyIsRejected)
{
    TmcFixture fx;
    TmcFieldHelper fields({{"DRV_STATUS", {{"sg_result", 0x3ff}}}});
    const std::map<std::string, uint32_t> nameToReg = {{"DRV_STATUS", 0x6f}};
    auto uart = fx.makeUart(fields, nameToReg);

    // Same reply with a corrupted CRC byte: upstream retries instead of
    // accepting a bogus register value.
    auto payload = writePayload(0x05, 0xff, 0x6f, 0x00010203);
    payload.back() = static_cast<uint8_t>(payload.back() ^ 0x01);
    const auto framed = frameBits(payload);
    fx.reply = std::string(reinterpret_cast<const char*>(framed.data()),
                           framed.size());
    fx.replyValid = true;

    std::optional<TmcRegRaw> got;
    auto wrapper = awaitInto(uart->getRegisterRaw("DRV_STATUS"), got);
    for (int i = 0; i < 8000 && !got.has_value(); ++i)
        fx.f.pump();
    EXPECT_FALSE(got.has_value())
        << "a corrupt UART reply must not satisfy the read";
    wrapper.detach();
}

// ---------------------------------------------------------------------------
// SPI chain datagrams
// ---------------------------------------------------------------------------

TEST(TmcSpiTransport, ReadReturnsRegisterAfterPrimingTransaction)
{
    TmcFixture fx;
    fx.spi.setReg(0, 0x6f, 0x00010203); // DRV_STATUS @ chain group 0
    fx.spi.setStatus(0, 0x05);
    auto chain = fx.makeChain(1);

    std::optional<TmcRegRaw> got;
    auto wrapper = awaitInto(chain->regRead(0x6f, 1), got);
    fx.f.pumpUntil([&] { return got.has_value(); }, 40000);
    ASSERT_TRUE(got.has_value()) << "SPI register read did not complete";
    EXPECT_EQ(got->data, 0x00010203u);
    EXPECT_EQ(got->spiStatus, 0x05);
    wrapper.detach();

    // Upstream sends the read frame twice: spi_send primes the
    // one-transaction-late response pipeline, spi_transfer returns it.
    ASSERT_GE(fx.spi.frames.size(), 2u);
    const auto& prime = fx.spi.frames[fx.spi.frames.size() - 2];
    const auto& xfer = fx.spi.frames.back();
    EXPECT_FALSE(prime.transfer);
    EXPECT_TRUE(xfer.transfer);
    const std::vector<uint8_t> readFrame = {0x6f, 0x00, 0x00, 0x00, 0x00};
    EXPECT_EQ(prime.data, readFrame);
    EXPECT_EQ(xfer.data, readFrame);
}

TEST(TmcSpiTransport, WriteStoresRegisterAndVerifiesOnWire)
{
    TmcFixture fx;
    auto chain = fx.makeChain(1);

    // regWrite = spi_send(write frame) + spi_transfer(dummy read);
    // the dummy read's response carries the write result.
    std::optional<uint32_t> written;
    {
        auto task = awaitInto(chain->regWrite(0x00, 0x0000000c, 1,
                                              std::nullopt),
                              written);
        fx.f.runUntil([&] { return written.has_value(); }, 40000);
        ASSERT_TRUE(written.has_value()) << "SPI register write stuck";
        EXPECT_EQ(*written, 0x0000000cu);
        task.detach();
    }

    // The write frame on the wire: GCONF|0x80 then big-endian value.
    bool sawWriteFrame = false;
    for (const auto& fr : fx.spi.frames) {
        if (!fr.transfer && fr.data.size() == 5 &&
            fr.data[0] == 0x80 && fr.data[4] == 0x0c)
            sawWriteFrame = true;
    }
    EXPECT_TRUE(sawWriteFrame) << "no write datagram observed";

    // The write must persist: a subsequent read returns the value.
    fx.spi.frames.clear();
    std::optional<TmcRegRaw> got;
    auto wrapper = awaitInto(chain->regRead(0x00, 1), got);
    fx.f.pumpUntil([&] { return got.has_value(); }, 40000);
    ASSERT_TRUE(got.has_value());
    EXPECT_EQ(got->data, 0x0000000cu);
    wrapper.detach();
}

TEST(TmcSpiTransport, DaisyChainPositionsAddressIndependentChips)
{
    TmcFixture fx;
    // chainLen=2: position 2's frame leads the datagram (group 0),
    // position 1's frame trails it (group 1) — see buildCmd.
    fx.spi.setReg(0, 0x00, 0xaaaa0001); // GCONF of chain_pos 2
    fx.spi.setReg(1, 0x00, 0xbbbb0002); // GCONF of chain_pos 1
    auto chain = fx.makeChain(2);

    std::optional<TmcRegRaw> pos1, pos2;
    auto w1 = awaitInto(chain->regRead(0x00, 1), pos1);
    auto w2 = awaitInto(chain->regRead(0x00, 2), pos2);
    fx.f.pumpUntil([&] { return pos1.has_value() && pos2.has_value(); },
                   40000);
    ASSERT_TRUE(pos1.has_value() && pos2.has_value());
    EXPECT_EQ(pos1->data, 0xbbbb0002u);
    EXPECT_EQ(pos2->data, 0xaaaa0001u);
    w1.detach();
    w2.detach();

    // The datagrams must carry the padding layout upstream uses:
    // pos1 -> [5 zero pad][frame], pos2 -> [frame][5 zero pad].
    const std::vector<uint8_t> frame1 = {0x00, 0, 0, 0, 0};
    std::vector<uint8_t> expectPos1(5, 0);
    expectPos1.insert(expectPos1.end(), frame1.begin(), frame1.end());
    std::vector<uint8_t> expectPos2 = frame1;
    expectPos2.insert(expectPos2.end(), 5, 0);
    int pos1Sends = 0, pos2Sends = 0;
    for (const auto& fr : fx.spi.frames) {
        if (fr.transfer)
            continue;
        if (fr.data == expectPos1)
            ++pos1Sends;
        if (fr.data == expectPos2)
            ++pos2Sends;
    }
    EXPECT_GE(pos1Sends, 1);
    EXPECT_GE(pos2Sends, 1);
}

TEST(TmcSpiTransport, ChainWriteTouchesOnlyItsPosition)
{
    TmcFixture fx;
    fx.spi.setReg(0, 0x00, 0x11111111);
    fx.spi.setReg(1, 0x00, 0x22222222);
    auto chain = fx.makeChain(2);

    // Write GCONF at chain_pos 1 only; pos 2's chip must be untouched.
    std::optional<uint32_t> written;
    auto task = awaitInto(chain->regWrite(0x00, 0xdeadbeef, 1,
                                          std::nullopt),
                          written);
    fx.f.runUntil([&] { return written.has_value(); }, 40000);
    ASSERT_TRUE(written.has_value());
    EXPECT_EQ(*written, 0xdeadbeefu);
    task.detach();

    std::optional<TmcRegRaw> pos1, pos2;
    auto w1 = awaitInto(chain->regRead(0x00, 1), pos1);
    auto w2 = awaitInto(chain->regRead(0x00, 2), pos2);
    fx.f.pumpUntil([&] { return pos1.has_value() && pos2.has_value(); },
                   40000);
    ASSERT_TRUE(pos1.has_value() && pos2.has_value());
    EXPECT_EQ(pos1->data, 0xdeadbeefu);
    EXPECT_EQ(pos2->data, 0x11111111u);
    w1.detach();
    w2.detach();
}
