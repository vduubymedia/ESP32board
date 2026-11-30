#include "bounded_modbus.h"
#include "control_engine.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <vector>

namespace {

using namespace ws;

constexpr uint16_t startCoil = 16384;
constexpr uint16_t stopCoil = 16385;
constexpr uint16_t cycleOnCoil = 16393;

struct CoilWrite {
    uint16_t address;
    bool on;
    uint32_t at;
};

struct CoilFault {
    size_t writeNumber;
    uint8_t error;
    bool apply;
    uint16_t latency;
};

struct FakeBus final : ControlBus {
    uint32_t now = 1000;
    std::vector<CoilWrite> writes;
    std::vector<CoilFault> coilFaults;
    std::array<bool, 2> coils{};
    std::array<uint16_t, 5> settings{};
    uint8_t settingsWriteError = 0;
    uint8_t settingsReadError = 0;
    bool applyPartialSettings = false;
    bool liveCycleOn = false;
    bool failOffReadback = false;
    bool assertStopAfterReadyRead = false;
    bool bothOn = false;
    bool badTransaction = false;
    unsigned settingsWrites = 0;
    unsigned settingsReads = 0;

    uint32_t nowMs() const override { return now; }

    uint8_t writeCoil(uint16_t address, bool on, uint16_t timeoutMs) override {
        writes.push_back({address, on, now});
        if ((address != startCoil && address != stopCoil) || !timeoutMs || timeoutMs > 75) {
            badTransaction = true;
            return 0xE1;
        }
        bool apply = true;
        uint8_t error = 0;
        uint16_t elapsed = 3;
        for (const auto& fault : coilFaults) {
            if (fault.writeNumber == writes.size()) {
                apply = fault.apply;
                error = fault.error;
                elapsed = fault.latency;
            }
        }
        if (apply) coils[address - startCoil] = on;
        bothOn = bothOn || (coils[0] && coils[1]);
        now += elapsed < timeoutMs ? elapsed : timeoutMs;
        return error;
    }

    uint8_t readCoils(uint16_t address, uint16_t quantity, uint16_t& bits, uint16_t timeoutMs) override {
        if (address == cycleOnCoil && quantity == 1 && timeoutMs && timeoutMs <= 75) {
            bits = liveCycleOn ? 1 : 0;
            now += 3;
            return 0;
        }
        if ((address != startCoil && address != stopCoil) || !quantity ||
            address + quantity > stopCoil + 1 || !timeoutMs || timeoutMs > 75) {
            badTransaction = true;
            return 0xE1;
        }
        bits = 0;
        for (uint16_t i = 0; i < quantity; ++i) {
            if (coils[address - startCoil + i]) bits |= 1u << i;
        }
        if (assertStopAfterReadyRead && address == startCoil && quantity == 2) coils[1] = true;
        now += 3;
        if (failOffReadback && writes.size() >= 2 && quantity == 1) return 0xE2;
        return 0;
    }

    uint8_t writeSettings(const uint16_t* values, uint16_t timeoutMs) override {
        ++settingsWrites;
        if (!timeoutMs || timeoutMs > 75) badTransaction = true;
        const size_t count = applyPartialSettings ? 2 : settings.size();
        for (size_t i = 0; i < count; ++i) settings[i] = values[i];
        now += 3;
        return settingsWriteError;
    }

    uint8_t readSettings(uint16_t* values, uint16_t timeoutMs) override {
        ++settingsReads;
        if (!timeoutMs || timeoutMs > 75) badTransaction = true;
        for (size_t i = 0; i < settings.size(); ++i) values[i] = settings[i];
        now += 3;
        return settingsReadError;
    }
};

struct WireFixture final : RtuIo, ControlBus {
    enum class OnOutcome { CancelBeforeSend, PartialWrite, LostReply, ReservedException };

    explicit WireFixture(OnOutcome outcome) : onOutcome(outcome) {}

    OnOutcome onOutcome;
    uint32_t now = 1000;
    size_t cursor = 0;
    unsigned onAttempts = 0;
    std::array<bool, 2> coils{};
    std::vector<uint8_t> reply;
    std::vector<CoilWrite> writes;
    RtuMaster node{*this};
    ControlEngine engine{*this};

    uint32_t nowMs() const override { return now; }
    void waitOneMs() override { ++now; }
    int available() override { return static_cast<int>(reply.size() - cursor); }
    int read() override { return available() ? reply[cursor++] : -1; }

    void respond(std::initializer_list<uint8_t> bytes) {
        reply = bytes;
        uint16_t crc = 0xFFFF;
        for (const auto byte : reply) {
            crc ^= byte;
            for (unsigned bit = 0; bit < 8; ++bit) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
        }
        reply.push_back(static_cast<uint8_t>(crc));
        reply.push_back(static_cast<uint8_t>(crc >> 8));
    }

    size_t write(const uint8_t* bytes, size_t length) override {
        reply.clear();
        cursor = 0;
        if (length != 8) return 0;
        const uint16_t address = (uint16_t(bytes[2]) << 8) | bytes[3];
        if (address != startCoil && address != stopCoil) return 0;
        const size_t index = address - startCoil;
        if (bytes[1] == 1) {
            const auto bits = static_cast<uint8_t>(coils[index] | ((index == 0 && bytes[5] == 2 && coils[1]) << 1));
            respond({1, 1, 1, bits});
        } else if (bytes[1] == 5) {
            const bool on = bytes[4] != 0;
            if (on) {
                ++onAttempts;
                if (onOutcome == OnOutcome::CancelBeforeSend) {
                    // Simulate an independent local assertion during the RTU quiet gap.
                    coils[index] = true;
                    return kRtuWriteCancelled;
                }
                if (onOutcome == OnOutcome::PartialWrite) return length - 1;
            }
            writes.push_back({address, on, now});
            coils[index] = on;
            if (on && onOutcome == OnOutcome::ReservedException) respond({1, 0x85, 0xD0});
            else if (!on || onOutcome != OnOutcome::LostReply) reply.assign(bytes, bytes + length);
        } else {
            return 0;
        }
        return length;
    }

    uint8_t writeCoil(uint16_t address, bool on, uint16_t timeoutMs) override {
        return node.writeSingleCoil(address, on, timeoutMs);
    }

    uint8_t readCoils(uint16_t address, uint16_t quantity, uint16_t& bits, uint16_t timeoutMs) override {
        const uint8_t error = node.readCoils(address, quantity, timeoutMs);
        if (!error) bits = node.getResponseBuffer(0);
        return error;
    }

    uint8_t writeSettings(const uint16_t*, uint16_t) override { return 0xE1; }
    uint8_t readSettings(uint16_t*, uint16_t) override { return 0xE1; }

    Context context() const { return {now, 7, true, true, false}; }

    void run() {
        for (unsigned tick = 0; tick < 400; ++tick) {
            engine.tick(context());
            ++now;
        }
    }
};

struct Fixture {
    FakeBus bus;
    ControlEngine engine{bus};

    Context context(uint32_t session = 7, bool authorized = true, bool fresh = true, bool cycleOn = false) {
        return {bus.now, session, authorized, fresh, cycleOn};
    }

    Request request(Kind kind, uint32_t session = 7) {
        return {kind, session, bus.now, {5, 65, 12, 300, 600}};
    }

    void run(unsigned ticks = 350, uint32_t session = 7, bool authorized = true) {
        for (unsigned i = 0; i < ticks; ++i) {
            engine.tick(context(session, authorized));
            ++bus.now;
        }
    }
};

#define CHECK(condition) do { \
    if (!(condition)) { \
        std::fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #condition); \
        return false; \
    } \
} while (false)

bool successfulPulseClearsWithinOriginalDeadline() {
    Fixture f;
    f.bus.coilFaults.push_back({1, 0, true, 75});
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
    f.run(10);
    CHECK(f.bus.coils[0]);
    Result result{};
    CHECK(!f.engine.pollResult(result));
    f.run();
    CHECK(f.bus.writes.size() == 2);
    CHECK(f.bus.writes[0].address == startCoil && f.bus.writes[0].on);
    CHECK(f.bus.writes[1].address == startCoil && !f.bus.writes[1].on);
    CHECK(f.bus.writes[1].at - f.bus.writes[0].at <= 150);
    CHECK(f.bus.writes[1].at - f.bus.writes[0].at >= 145);
    CHECK(!f.bus.coils[0] && !f.bus.bothOn && !f.bus.badTransaction);
    CHECK(f.engine.pollResult(result));
    CHECK(result.ok && result.kind == Kind::Start && result.session == 7);
    CHECK(!f.engine.pollResult(result));
    return true;
}

bool startLeavesPreexistingPlcCoilsUntouched() {
    for (unsigned coil = 0; coil < 2; ++coil) {
        Fixture f;
        f.bus.coils[coil] = true;
        CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
        f.run();
        CHECK(f.bus.writes.empty() && f.bus.coils[coil]);
        Result result{};
        CHECK(f.engine.pollResult(result) && result.kind == Kind::Start && !result.ok);
        CHECK(!f.engine.faulted());
    }
    return true;
}

bool startNeverClearsStopAssertedAfterItsRead() {
    Fixture f;
    f.bus.assertStopAfterReadyRead = true;
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
    f.engine.tick(f.context());
    CHECK(f.bus.writes.empty() && f.bus.coils[1]);
    f.run();
    CHECK(f.bus.coils[1]);
    for (const auto& write : f.bus.writes) CHECK(write.address != stopCoil);
    CHECK(!f.bus.coils[0]);
    return true;
}

bool lostOnReplyStillClearsAndNeverRepeatsOn() {
    Fixture f;
    f.bus.coilFaults.push_back({1, 0xE2, true, 75});
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
    f.run();
    CHECK(f.bus.writes.size() == 2);
    CHECK(f.bus.writes[0].on && !f.bus.writes[1].on);
    CHECK(f.bus.writes[1].at - f.bus.writes[0].at <= 80);
    CHECK(!f.bus.coils[0] && !f.engine.faulted());
    Result result{};
    CHECK(f.engine.pollResult(result));
    CHECK(!result.ok && result.error == 0xE2 && result.session == 7);
    return true;
}

bool uartCancellationPreservesLocallyAssertedCoil() {
    for (const Kind kind : {Kind::Start, Kind::Stop}) {
        WireFixture f(WireFixture::OnOutcome::CancelBeforeSend);
        const uint16_t target = kind == Kind::Start ? startCoil : stopCoil;
        CHECK(f.engine.submit({kind, 7, f.now, {}}, f.context()) == Admission::Accepted);
        f.run();
        CHECK(f.onAttempts == 1 && f.coils[target - startCoil]);
        for (const auto& write : f.writes) CHECK(write.address != target);
        CHECK(f.node.readSynchronized() && !f.engine.faulted());
        Result result{};
        CHECK(f.engine.pollResult(result) && result.kind == kind && !result.ok &&
              result.error == kWriteCancelledBeforeTransmission);
    }
    return true;
}

bool uartUncertaintyStillAttemptsCleanup() {
    for (const auto outcome : {WireFixture::OnOutcome::PartialWrite, WireFixture::OnOutcome::LostReply,
                               WireFixture::OnOutcome::ReservedException}) {
        WireFixture f(outcome);
        CHECK(f.engine.submit({Kind::Stop, 7, f.now, {}}, f.context()) == Admission::Accepted);
        f.run();
        CHECK(f.onAttempts == 1 && !f.coils[1]);
        bool attemptedOff = false;
        for (const auto& write : f.writes) attemptedOff |= write.address == stopCoil && !write.on;
        CHECK(attemptedOff);
        Result result{};
        CHECK(f.engine.pollResult(result) && !result.ok && result.error != kWriteCancelledBeforeTransmission);
    }
    return true;
}

bool unprovedOffRetriesOnlyOffAndLatchesFault() {
    Fixture f;
    f.bus.coilFaults.push_back({2, 0, false, 3});
    f.bus.coilFaults.push_back({3, 0xE2, false, 75});
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
    f.run();
    CHECK(f.bus.writes.size() == 3);
    CHECK(!f.bus.writes[1].on && !f.bus.writes[2].on);
    CHECK(f.bus.coils[0] && f.engine.faulted());
    Result result{};
    CHECK(f.engine.pollResult(result) && !result.ok);
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Faulted);
    f.bus.coilFaults.push_back({4, 0, false, 3});
    CHECK(f.engine.submit(f.request(Kind::Stop), f.context()) == Admission::Accepted);
    f.run();
    CHECK(f.bus.writes.size() == 4 && f.bus.writes.back().address == startCoil && !f.bus.writes.back().on);
    CHECK(f.bus.coils[0] && !f.bus.coils[1] && !f.bus.bothOn && f.engine.faulted());
    CHECK(f.engine.pollResult(result) && result.kind == Kind::Stop && !result.ok);
    return true;
}

bool offSuccessNeedsAValidEchoAndIndependentReadback() {
    Fixture noEcho;
    noEcho.bus.coilFaults.push_back({2, 0xE2, true, 75});
    noEcho.bus.coilFaults.push_back({3, 0xE2, true, 75});
    CHECK(noEcho.engine.submit(noEcho.request(Kind::Start), noEcho.context()) == Admission::Accepted);
    noEcho.run();
    CHECK(noEcho.bus.writes.size() == 3 && !noEcho.bus.coils[0]);
    Result result{};
    CHECK(noEcho.engine.pollResult(result) && !result.ok && result.error == 0xE2);
    CHECK(!noEcho.engine.faulted());

    Fixture noReadback;
    noReadback.bus.failOffReadback = true;
    CHECK(noReadback.engine.submit(noReadback.request(Kind::Start), noReadback.context()) == Admission::Accepted);
    noReadback.run();
    CHECK(noReadback.bus.writes.size() == 3 && !noReadback.bus.coils[0]);
    CHECK(noReadback.engine.pollResult(result) && !result.ok && result.error == 0xE2);
    CHECK(noReadback.engine.faulted());
    return true;
}

bool stopSupersedesQueuedStart() {
    Fixture f;
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
    CHECK(f.engine.submit(f.request(Kind::Stop), f.context()) == Admission::Accepted);
    f.run();
    CHECK(f.bus.writes.size() == 3);
    CHECK(f.bus.writes[1].address == stopCoil && f.bus.writes[1].on);
    CHECK(!f.bus.coils[1] && !f.bus.bothOn);
    Result result{};
    CHECK(f.engine.pollResult(result) && result.kind == Kind::Start && !result.ok);
    CHECK(f.engine.pollResult(result) && result.kind == Kind::Stop && result.ok);
    return true;
}

bool stopClearsActiveStartBeforeStopCoilCanTurnOn() {
    Fixture f;
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
    f.run(10);
    CHECK(f.bus.coils[0]);
    CHECK(f.engine.submit(f.request(Kind::Stop), f.context()) == Admission::Accepted);
    f.run();
    CHECK(!f.bus.coils[0] && !f.bus.coils[1] && !f.bus.bothOn);
    CHECK(f.bus.writes.size() == 5);
    CHECK(f.bus.writes[1].address == startCoil && !f.bus.writes[1].on);
    CHECK(f.bus.writes[1].at - f.bus.writes[0].at < 150);
    CHECK(f.bus.writes[3].address == stopCoil && f.bus.writes[3].on);
    Result result{};
    CHECK(f.engine.pollResult(result) && result.kind == Kind::Start && !result.ok);
    CHECK(f.engine.pollResult(result) && result.kind == Kind::Stop && result.ok);
    return true;
}

bool retiredSessionCancelsQueuedWorkAndCleansAnActiveCoil() {
    Fixture queued;
    CHECK(queued.engine.submit(queued.request(Kind::Start), queued.context()) == Admission::Accepted);
    queued.run(20, 8);
    CHECK(queued.bus.writes.empty());
    Result result{};
    CHECK(queued.engine.pollResult(result) && !result.ok && result.session == 7);

    Fixture pulsing;
    CHECK(pulsing.engine.submit(pulsing.request(Kind::Start), pulsing.context()) == Admission::Accepted);
    pulsing.run(10);
    CHECK(pulsing.bus.coils[0]);
    pulsing.run(20, 8);
    CHECK(!pulsing.bus.coils[0] && pulsing.bus.writes.size() == 2);
    CHECK(pulsing.engine.pollResult(result) && !result.ok && result.session == 7);
    return true;
}

bool staleOrUnauthorizedRequestsNeverWrite() {
    Fixture f;
    CHECK(f.engine.submit(f.request(Kind::Start), f.context(7, false)) == Admission::Unauthorized);
    CHECK(f.engine.submit(f.request(Kind::Start), f.context(8)) == Admission::Unauthorized);
    CHECK(f.engine.submit(f.request(Kind::Start), f.context(7, true, false)) == Admission::PlcUnavailable);
    auto stale = f.request(Kind::Start);
    f.bus.now += 500;
    CHECK(f.engine.submit(stale, f.context()) == Admission::Expired);
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
    f.bus.now += 500;
    f.run(20);
    CHECK(f.bus.writes.empty());
    Result result{};
    CHECK(f.engine.pollResult(result) && !result.ok);
    return true;
}

bool aNewSessionStopIsNotBlockedByAnOldQueuedStop() {
    Fixture f;
    CHECK(f.engine.submit(f.request(Kind::Stop), f.context()) == Admission::Accepted);
    CHECK(f.engine.submit(f.request(Kind::Stop, 8), f.context(8)) == Admission::Accepted);
    f.run(350, 8);
    CHECK(f.bus.writes.size() == 3 && !f.bus.coils[1]);
    Result result{};
    CHECK(f.engine.pollResult(result) && !result.ok && result.session == 7);
    CHECK(f.engine.pollResult(result) && result.ok && result.session == 8);
    return true;
}

bool repeatedFramesCannotDoublePulse() {
    Fixture f;
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Busy);
    f.run(10);
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Busy);
    f.run(180);
    Result result{};
    CHECK(f.engine.pollResult(result) && result.ok);
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Busy);
    f.run(160);
    CHECK(f.bus.writes.size() == 2);
    CHECK(f.engine.submit(f.request(Kind::Start), f.context()) == Admission::Accepted);
    f.run();
    CHECK(f.bus.writes.size() == 4);
    return true;
}

bool pulseDeadlineSurvivesClockRollover() {
    Fixture f;
    f.bus.now = UINT32_MAX - 40;
    CHECK(f.engine.submit(f.request(Kind::Stop), f.context()) == Admission::Accepted);
    f.run();
    CHECK(f.bus.writes.size() == 3);
    CHECK(f.bus.writes[1].at > f.bus.writes[2].at);
    CHECK(f.bus.writes[2].at - f.bus.writes[1].at == 150);
    CHECK(!f.bus.coils[1]);
    return true;
}

bool settingsValidateAndVerifyAllFiveRegisters() {
    Fixture f;
    auto settings = f.request(Kind::Settings);
    settings.settings[2] = 101;
    CHECK(f.engine.submit(settings, f.context()) == Admission::InvalidSettings);
    settings = f.request(Kind::Settings);
    settings.settings[4] = 5001;
    CHECK(f.engine.submit(settings, f.context()) == Admission::InvalidSettings);
    settings = f.request(Kind::Settings);
    CHECK(f.engine.submit(settings, f.context(7, true, true, true)) == Admission::CycleActive);
    CHECK(f.engine.submit(settings, f.context()) == Admission::Accepted);
    f.engine.tick(f.context(7, true, true, true));
    CHECK(f.bus.settingsWrites == 0);
    Result result{};
    CHECK(f.engine.pollResult(result) && !result.ok);
    CHECK(f.engine.submit(settings, f.context()) == Admission::Accepted);
    f.run();
    const std::array<uint16_t, 5> expected{5, 65, 12, 300, 600};
    CHECK(f.bus.settingsWrites == 1 && f.bus.settingsReads == 1 && f.bus.settings == expected);
    CHECK(f.engine.pollResult(result) && result.kind == Kind::Settings && result.ok);
    return true;
}

bool partialSettingsAreReadBackAndNeverReportedAsSuccess() {
    Fixture f;
    f.bus.applyPartialSettings = true;
    CHECK(f.engine.submit(f.request(Kind::Settings), f.context()) == Admission::Accepted);
    f.run();
    const std::array<uint16_t, 5> expected{5, 65, 0, 0, 0};
    CHECK(f.bus.settingsWrites == 1 && f.bus.settingsReads == 1 && f.bus.settings == expected);
    Result result{};
    CHECK(f.engine.pollResult(result) && !result.ok && result.error != 0);
    return true;
}

bool settingsRecheckLiveCycleAndDoNotRetryAnUnconfirmedWrite() {
    Fixture activeCycle;
    CHECK(activeCycle.engine.submit(activeCycle.request(Kind::Settings), activeCycle.context()) == Admission::Accepted);
    activeCycle.bus.liveCycleOn = true;
    activeCycle.run();
    CHECK(activeCycle.bus.settingsWrites == 0);
    Result result{};
    CHECK(activeCycle.engine.pollResult(result) && !result.ok);

    Fixture noReply;
    noReply.bus.settingsWriteError = 0xE2;
    CHECK(noReply.engine.submit(noReply.request(Kind::Settings), noReply.context()) == Admission::Accepted);
    noReply.run();
    const std::array<uint16_t, 5> expected{5, 65, 12, 300, 600};
    CHECK(noReply.bus.settingsWrites == 1 && noReply.bus.settingsReads == 1 && noReply.bus.settings == expected);
    CHECK(noReply.engine.pollResult(result) && !result.ok && result.error == 0xE2);
    return true;
}

bool stopPreemptsSettingsBeforeTheRegisterWrite() {
    Fixture f;
    CHECK(f.engine.submit(f.request(Kind::Settings), f.context()) == Admission::Accepted);
    f.engine.tick(f.context());
    CHECK(f.bus.settingsWrites == 0);
    CHECK(f.engine.submit(f.request(Kind::Stop), f.context()) == Admission::Accepted);
    f.run();
    CHECK(f.bus.settingsWrites == 0 && f.bus.writes.size() == 3);
    Result result{};
    CHECK(f.engine.pollResult(result) && result.kind == Kind::Settings && !result.ok);
    CHECK(f.engine.pollResult(result) && result.kind == Kind::Stop && result.ok);
    return true;
}

}  // namespace

int main() {
    using Test = bool (*)();
    const Test tests[] = {
        successfulPulseClearsWithinOriginalDeadline, startLeavesPreexistingPlcCoilsUntouched,
        startNeverClearsStopAssertedAfterItsRead, lostOnReplyStillClearsAndNeverRepeatsOn,
        uartCancellationPreservesLocallyAssertedCoil, uartUncertaintyStillAttemptsCleanup,
        unprovedOffRetriesOnlyOffAndLatchesFault, offSuccessNeedsAValidEchoAndIndependentReadback,
        stopSupersedesQueuedStart,
        stopClearsActiveStartBeforeStopCoilCanTurnOn, retiredSessionCancelsQueuedWorkAndCleansAnActiveCoil,
        staleOrUnauthorizedRequestsNeverWrite, aNewSessionStopIsNotBlockedByAnOldQueuedStop,
        repeatedFramesCannotDoublePulse, pulseDeadlineSurvivesClockRollover,
        settingsValidateAndVerifyAllFiveRegisters, partialSettingsAreReadBackAndNeverReportedAsSuccess,
        settingsRecheckLiveCycleAndDoNotRetryAnUnconfirmedWrite, stopPreemptsSettingsBeforeTheRegisterWrite,
    };
    unsigned passed = 0;
    for (const auto test : tests) {
        if (test()) ++passed;
    }
    const auto total = static_cast<unsigned>(sizeof(tests) / sizeof(tests[0]));
    std::printf("control engine: %u/%u passed\n", passed, total);
    return passed == total ? 0 : 1;
}
