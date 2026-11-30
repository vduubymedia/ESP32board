#pragma once

#include "control_bus_status.h"
#include <stdint.h>

namespace ws {

enum class Kind : uint8_t { Start, Stop, Settings };
enum class Admission : uint8_t {
    Accepted, Unauthorized, Expired, Busy, Faulted, PlcUnavailable, CycleActive, InvalidSettings
};

struct Request {
    Kind kind;
    uint32_t session;
    uint32_t receivedMs;
    uint16_t settings[5];
};

struct Context {
    uint32_t nowMs;
    uint32_t session;
    bool authorized;
    bool plcFresh;
    bool cycleOn;
};

struct Result {
    Kind kind;
    uint32_t session;
    bool ok;
    uint8_t error;
    const char* stage;
};

class ControlBus {
public:
    virtual ~ControlBus() = default;
    virtual uint32_t nowMs() const = 0;
    virtual uint8_t writeCoil(uint16_t address, bool on, uint16_t timeoutMs) = 0;
    virtual uint8_t readCoils(uint16_t address, uint16_t quantity, uint16_t& bits, uint16_t timeoutMs) = 0;
    virtual uint8_t writeSettings(const uint16_t* values, uint16_t timeoutMs) = 0;
    virtual uint8_t readSettings(uint16_t* values, uint16_t timeoutMs) = 0;
    virtual void useRequest(uint32_t, uint32_t) {}
};

class ControlEngine {
public:
    explicit ControlEngine(ControlBus& bus) : bus_(bus) {}

    Admission submit(const Request& request, const Context& context) {
        const Admission gate = validate(request, context);
        if (gate != Admission::Accepted) return gate;
        retirePending(context);
        const bool stop = request.kind == Kind::Stop;
        const unsigned reserved = resultCount_ + hasPending_ + (phase_ != Phase::Idle);
        // Keep room to report a Stop even if the caller has not drained earlier results.
        if (reserved >= resultCapacity - (stop ? 0u : 1u)) return Admission::Busy;
        if (stop) {
            if ((phase_ != Phase::Idle && current_.kind == Kind::Stop) ||
                (hasPending_ && pending_.kind == Kind::Stop)) return Admission::Busy;
        } else if (active()) {
            return Admission::Busy;
        }
        if (request.kind != Kind::Settings && lastPulseSession_ == request.session &&
            lastPulseKind_ == request.kind &&
            context.nowMs - lastPulseMs_ < repeatIntervalMs) return Admission::Busy;

        if (hasPending_) report(pending_, false, errorInterrupted, "superseded");
        pending_ = request;
        hasPending_ = true;
        return Admission::Accepted;
    }

    void tick(const Context& context, bool busAvailable = true) {
        retirePending(context);
        // Telemetry may own the UART while a request waits. Its original lease
        // still expires above; no control exchange or replay occurs while busy.
        if (!busAvailable) return;
        const bool stopPending = hasPending_ && pending_.kind == Kind::Stop;
        if (phase_ == Phase::Hold) {
            if (!owns(current_, context) || stopPending) {
                finishPulse(errorInterrupted, stopPending ? "superseded" : "session_retired");
            } else if (bus_.nowMs() - lastPulseMs_ >= pulseMs) {
                finishPulse(0, "ok");
            }
            return;
        }
        if (phase_ == Phase::VerifyOff) {
            verifyOff();
            return;
        }
        if (phase_ == Phase::VerifySettings) {
            verifySettings();
            return;
        }
        if (phase_ != Phase::Idle) {
            const Admission gate = validate(current_, context);
            if (gate != Admission::Accepted) {
                reject(current_, gate);
                phase_ = Phase::Idle;
            } else if (stopPending) {
                complete(false, errorInterrupted, "superseded");
            } else if (phase_ == Phase::VerifyReady) {
                verifyReady();
                return;
            } else if (phase_ == Phase::WriteSettings) {
                bus_.useRequest(current_.session, current_.receivedMs);
                writeError_ = bus_.writeSettings(current_.settings, busTimeoutMs);
                phase_ = Phase::VerifySettings;
                return;
            } else {
                turnOn();
                return;
            }
        }
        if (!hasPending_) return;
        current_ = pending_;
        hasPending_ = false;
        if (current_.kind == Kind::Settings) {
            checkSettingsCycle();
        } else if (current_.kind == Kind::Start) {
            // C2 is the PLC's Stop interlock. A Start request must never clear it.
            verifyReady();
        } else {
            writeError_ = bus_.writeCoil(startCoil, false, busTimeoutMs);
            phase_ = Phase::VerifyReady;
        }
    }

    bool pollResult(Result& result) {
        if (!resultCount_) return false;
        result = results_[resultHead_];
        resultHead_ = (resultHead_ + 1) % resultCapacity;
        --resultCount_;
        return true;
    }

    bool active() const { return hasPending_ || phase_ != Phase::Idle; }
    bool executing() const { return phase_ != Phase::Idle; }
    bool faulted() const { return faulted_; }

private:
    enum class Phase : uint8_t { Idle, VerifyReady, TurnOn, Hold, VerifyOff, WriteSettings, VerifySettings };
    enum : uint16_t {
        startCoil = 16384, stopCoil = 16385, cycleOnCoil = 16393, busTimeoutMs = 75,
        pulseMs = 150, requestLifetimeMs = 500, repeatIntervalMs = 300,
        resultCapacity = 4,
    };
    static constexpr uint8_t errorRejected = 0xF0;
    static constexpr uint8_t errorInterrupted = 0xF2;
    static constexpr uint8_t errorNotClear = 0xF3;
    static constexpr uint8_t errorSettingMismatch = 0xF4;

    static bool owns(const Request& request, const Context& context) {
        return context.authorized && request.session != 0 && request.session == context.session;
    }

    Admission validate(const Request& request, const Context& context) const {
        if (!owns(request, context)) return Admission::Unauthorized;
        if (context.nowMs - request.receivedMs >= requestLifetimeMs) return Admission::Expired;
        if (request.kind == Kind::Stop) return Admission::Accepted;
        if (request.kind != Kind::Start && request.kind != Kind::Settings) return Admission::Unauthorized;
        if (faulted_) return Admission::Faulted;
        if (!context.plcFresh) return Admission::PlcUnavailable;
        if (context.cycleOn) return Admission::CycleActive;
        if (request.kind == Kind::Settings) {
            for (unsigned i = 0; i < 5; ++i) {
                if (request.settings[i] > (i < 3 ? 100 : 5000)) return Admission::InvalidSettings;
            }
        }
        return Admission::Accepted;
    }

    void retirePending(const Context& context) {
        if (!hasPending_) return;
        const Admission gate = validate(pending_, context);
        if (gate != Admission::Accepted) {
            reject(pending_, gate);
            hasPending_ = false;
        }
    }

    void reject(const Request& request, Admission gate) {
        const char* stage = "rejected";
        switch (gate) {
            case Admission::Unauthorized: stage = "session_retired"; break;
            case Admission::Expired: stage = "expired"; break;
            case Admission::Faulted: stage = "coil_fault"; break;
            case Admission::PlcUnavailable: stage = "stale_plc"; break;
            case Admission::CycleActive: stage = "cycle_active"; break;
            default: break;
        }
        report(request, false, errorRejected, stage);
    }

    uint16_t pulseCoil() const { return current_.kind == Kind::Start ? startCoil : stopCoil; }

    void verifyReady() {
        uint16_t bits = 0;
        const uint8_t readError = bus_.readCoils(startCoil, 2, bits, busTimeoutMs);
        if (readError || (bits & 3)) {
            // A read-only Start check can encounter a normal, locally asserted interlock.
            if (current_.kind == Kind::Stop) faulted_ = true;
            complete(false, readError ? readError : errorNotClear, "preflight_not_clear");
        } else if (current_.kind == Kind::Stop && writeError_) {
            complete(false, writeError_, "opposite_off_unconfirmed");
        } else {
            phase_ = Phase::TurnOn;
        }
    }

    void turnOn() {
        const uint32_t attemptedAt = bus_.nowMs();
        bus_.useRequest(current_.session, current_.receivedMs);
        const uint8_t error = bus_.writeCoil(pulseCoil(), true, busTimeoutMs);
        if (error == kWriteCancelledBeforeTransmission) {
            // This request never took ownership of the coil. Leave local assertions alone.
            complete(false, error, "session_retired");
            return;
        }
        lastPulseMs_ = attemptedAt;
        lastPulseSession_ = current_.session;
        lastPulseKind_ = current_.kind;
        if (error) {
            // A lost response does not prove that the PLC did not receive ON.
            finishPulse(error, "on_unconfirmed");
        } else {
            phase_ = Phase::Hold;
        }
    }

    void finishPulse(uint8_t error, const char* stage) {
        pulseError_ = error;
        pulseStage_ = stage;
        offAttempts_ = 1;
        writeError_ = bus_.writeCoil(pulseCoil(), false, busTimeoutMs);
        phase_ = Phase::VerifyOff;
    }

    void verifyOff() {
        uint16_t bits = 0;
        const uint8_t readError = bus_.readCoils(pulseCoil(), 1, bits, busTimeoutMs);
        const bool clear = !readError && !(bits & 1);
        if ((!clear || writeError_) && offAttempts_ == 1) {
            ++offAttempts_;
            writeError_ = bus_.writeCoil(pulseCoil(), false, busTimeoutMs);
            return;
        }
        if (!clear) {
            faulted_ = true;
            complete(false, readError ? readError : errorNotClear, "off_unverified");
        } else if (writeError_) {
            complete(false, writeError_, "off_unconfirmed");
        } else {
            complete(pulseError_ == 0, pulseError_, pulseStage_);
        }
    }

    void verifySettings() {
        uint16_t settings[5]{};
        const uint8_t readError = bus_.readSettings(settings, busTimeoutMs);
        if (writeError_ || readError) {
            complete(false, writeError_ ? writeError_ : readError, "settings_unconfirmed");
            return;
        }
        for (unsigned i = 0; i < 5; ++i) {
            if (settings[i] != current_.settings[i]) {
                complete(false, errorSettingMismatch, "settings_mismatch");
                return;
            }
        }
        complete(true, 0, "ok");
    }

    void checkSettingsCycle() {
        uint16_t bits = 0;
        const uint8_t error = bus_.readCoils(cycleOnCoil, 1, bits, busTimeoutMs);
        if (error || (bits & 1)) {
            complete(false, error ? error : errorRejected, error ? "settings_cycle_unknown" : "cycle_active");
        } else {
            phase_ = Phase::WriteSettings;
        }
    }

    void complete(bool ok, uint8_t error, const char* stage) {
        report(current_, ok, error, stage);
        phase_ = Phase::Idle;
    }

    void report(const Request& request, bool ok, uint8_t error, const char* stage) {
        results_[(resultHead_ + resultCount_) % resultCapacity] = {request.kind, request.session, ok, error, stage};
        ++resultCount_;
    }

    ControlBus& bus_;
    Request pending_{};
    Request current_{};
    bool hasPending_ = false;
    bool faulted_ = false;
    Phase phase_ = Phase::Idle;
    uint8_t writeError_ = 0;
    uint8_t pulseError_ = 0;
    uint8_t offAttempts_ = 0;
    const char* pulseStage_ = nullptr;
    uint32_t lastPulseMs_ = 0;
    uint32_t lastPulseSession_ = 0;
    Kind lastPulseKind_ = Kind::Start;
    Result results_[resultCapacity]{};
    unsigned resultHead_ = 0;
    unsigned resultCount_ = 0;
};

}  // namespace ws
