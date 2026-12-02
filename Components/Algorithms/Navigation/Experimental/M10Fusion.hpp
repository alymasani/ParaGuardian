/**
 ******************************************************************************
 * @file    M10Fusion.hpp
 * @brief   Milestone 10 (EXPERIMENTAL): the common sensor-event type and the
 *          common timing front end shared by the experimental estimators
 *          (Candidate C LKF, Candidates D/E ESKF).
 *
 * WHY A COMMON FRONT END: the milestone requires that every candidate sees an
 * identical, timestamped event stream and the SAME timing policy, so that
 * improvements from better delayed-measurement handling are not mistaken for
 * improvements from the filter mathematics. The policy is a run-time choice:
 *
 *   TagAtDelivery      the measurement is time-tagged when it is DELIVERED to
 *                      the MCU (what production does today for GNSS: the
 *                      NEO-M9N solution is stamped when it is parsed). Latency
 *                      is silently ignored. Baseline / status quo.
 *   AcqAtFilterTime    tagged at ACQUISITION time; a sample older than the
 *                      filter time is applied AT the filter time unchanged
 *                      (the documented M9 behaviour, extended to 300 ms).
 *   AcqExtrapolate     tagged at acquisition; a late sample is extrapolated
 *                      to the filter time with the current estimate
 *                      (z + dz/dt * lateness) and its variance is inflated by
 *                      the state uncertainty over the lateness. APPROXIMATION:
 *                      the correlation between the extrapolation and the
 *                      state is ignored (documented in M10_ESTIMATOR_MATHEMATICS.md).
 *   AcqReplay          tagged at acquisition; the filter is RESTORED to the
 *                      newest snapshot not newer than the sample, and every
 *                      logged event (inputs and measurements) after it is
 *                      re-applied in time order together with the late sample.
 *                      Exact for a linear filter (bounded horizon).
 *
 * For every policy: duplicates (same source sequence) are dropped; a sample
 * not newer than the previous one of the same source is OutOfOrder; samples
 * whose tag is after the delivery time are FutureTimestamp; samples older than
 * maxLateMs (or the replay horizon) are TooLate. All counted per source.
 * Times are uint32 MCU milliseconds, compared wrap-safely.
 *
 * FILTER CONCEPT (duck-typed, checked at compile time by use):
 *   bool  initialized() const;
 *   uint32_t timeMs() const;
 *   void  predictTo(uint32_t t);
 *   ApplyResult apply(const FusionEvent& e, float late_s, LatePolicy p);
 * The filter must be trivially copyable (snapshots are plain copies).
 *
 * No heap. Memory = log capacity * sizeof(FusionEvent) + snapshots * sizeof(Filter).
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_M10_FUSION_HPP
#define PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_M10_FUSION_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "Processing/TimeBase.hpp"

namespace pg {
namespace m10 {

enum class EvType : uint8_t {
    Imu = 0,     ///< v = gyro (rad/s, FRD, bias-calibrated by preprocessing), w = specific force (m/s^2, FRD)
    VertAccel,   ///< v[0] = gravity-compensated vertical acceleration (m/s^2, up) from the Madgwick estimator
    Baro,        ///< v[0] = barometric altitude relative to the preprocessing reference (m, up)
    GnssPos,     ///< v = ENU position (m) relative to the local origin, v[2] = MSL height; w = hAcc, hAcc, vAcc
    GnssVel,     ///< v = ENU velocity (m/s, up positive); w[0] = sAcc
    Mag,         ///< v = magnetic field (uT, FRD, iron-calibrated by preprocessing)
    Count
};
constexpr size_t kEvTypes = static_cast<size_t>(EvType::Count);

struct FusionEvent {
    EvType type;
    bool valid;
    bool saturated;   ///< IMU only: a channel was at full scale
    uint32_t tAcq;    ///< acquisition time (MCU ms)
    uint32_t tDel;    ///< delivery time (MCU ms) = the time the event reached the estimator task
    uint32_t seq;     ///< per-source sequence number (duplicate detection)
    float v[3];
    float w[3];
};
static_assert(std::is_trivially_copyable<FusionEvent>::value, "events are copied into fixed buffers");

enum class LatePolicy : uint8_t { TagAtDelivery = 0, AcqAtFilterTime, AcqExtrapolate, AcqReplay };

inline const char* latePolicyName(LatePolicy p)
{
    switch (p) {
        case LatePolicy::TagAtDelivery: return "deliv";
        case LatePolicy::AcqAtFilterTime: return "atTf";
        case LatePolicy::AcqExtrapolate: return "extrap";
        case LatePolicy::AcqReplay: return "replay";
    }
    return "?";
}

enum class ApplyOutcome : uint8_t {
    Input = 0,        ///< an input (IMU / vertical acceleration) was stored
    Accepted,
    AcceptedRecovery, ///< accepted after a persistent-rejection re-anchoring
    RejectedGate,
    RejectedInvalid,
    NotUsed,          ///< valid but not used (disabled source, not initialised, alignment pending)
    Initialized,      ///< the event initialised the filter
    NumericalFault,
};

struct ApplyResult {
    ApplyOutcome outcome;
    float nis;         ///< innovation^2 / S of the (first) scalar update, NaN if none
    float innov;       ///< normalised innovation nu / sqrt(S) of the first scalar, NaN if none
};

struct SourceCounters {
    uint32_t received;
    uint32_t accepted;
    uint32_t rejectedGate;
    uint32_t rejectedInvalid;
    uint32_t duplicates;
    uint32_t outOfOrder;
    uint32_t future;
    uint32_t tooLate;
    uint32_t late;         ///< accepted although older than the filter time
    uint32_t replays;
    uint32_t notUsed;
    uint32_t recoveries;
};

/**
 * Common front end. Template parameters: the filter, the log capacity and the
 * number of snapshots (replay only).
 */
template <class Filter, size_t kLog = 192, size_t kSnap = 10>
class FusionFrontEnd {
    static_assert(std::is_trivially_copyable<Filter>::value, "filter must be snapshot-copyable");

public:
    struct Config {
        LatePolicy policy = LatePolicy::AcqAtFilterTime;
        uint32_t maxLateMs = 300u;         ///< oldest sample accepted by the non-replay policies
        uint32_t snapshotPeriodMs = 50u;   ///< replay: one snapshot per period
    };

    FusionFrontEnd(const Filter& f, const Config& c) : f_(f), cfg_(c) {}

    Filter& filter() { return f_; }
    const Filter& filter() const { return f_; }
    const SourceCounters& counters(EvType t) const { return cnt_[static_cast<size_t>(t)]; }
    const Config& config() const { return cfg_; }

    /// Processes one delivered event. Returns the outcome of the event itself (NaN NIS if none).
    ApplyResult process(const FusionEvent& e)
    {
        const size_t s = static_cast<size_t>(e.type);
        SourceCounters& c = cnt_[s];
        ++c.received;
        ApplyResult r{ApplyOutcome::NotUsed, NAN, NAN};
        const uint32_t tag = cfg_.policy == LatePolicy::TagAtDelivery ? e.tDel : e.tAcq;
        if (seen_[s] && e.seq == lastSeq_[s]) {
            ++c.duplicates;
            return r;
        }
        if (timebase::diffMs(tag, e.tDel) > 0) {
            ++c.future;
            return r;
        }
        if (seen_[s] && timebase::diffMs(tag, lastTag_[s]) <= 0) {
            ++c.outOfOrder;
            return r;
        }
        seen_[s] = true;
        lastSeq_[s] = e.seq;
        lastTag_[s] = tag;

        FusionEvent ev = e;
        ev.tAcq = tag;   // from here on tAcq is "the tag used by this policy"

        if (!f_.initialized()) {
            r = f_.apply(ev, 0.0f, cfg_.policy);
            account(c, r, false);
            logEvent(ev);
            snapshotIfDue();
            return r;
        }
        const int32_t lateMs = timebase::diffMs(f_.timeMs(), tag);
        if (lateMs <= 0) {   // on time
            f_.predictTo(tag);
            r = f_.apply(ev, 0.0f, cfg_.policy);
            account(c, r, false);
            logEvent(ev);
            snapshotIfDue();
            return r;
        }
        // late sample
        if (cfg_.policy == LatePolicy::AcqReplay) {
            r = replay(ev);
            if (r.outcome == ApplyOutcome::NotUsed && tooOld_) {
                ++c.tooLate;
                tooOld_ = false;
                return r;
            }
            ++c.replays;
            account(c, r, true);
            return r;
        }
        if (static_cast<uint32_t>(lateMs) > cfg_.maxLateMs) {
            ++c.tooLate;
            return r;
        }
        r = f_.apply(ev, static_cast<float>(lateMs) * 1e-3f, cfg_.policy);
        account(c, r, true);
        logEvent(ev);
        return r;
    }

    /// Predicts to "now" for output during outages (does not consume events).
    void advance(uint32_t now)
    {
        if (f_.initialized() && timebase::diffMs(now, f_.timeMs()) > 0) f_.predictTo(now);
    }

    static constexpr size_t replayMemoryBytes() { return kLog * sizeof(Logged) + kSnap * sizeof(Snap); }

private:
    struct Snap {
        Filter f;
        uint32_t t;
        uint32_t n;   ///< log counter when taken
        bool used;
    };
    struct Logged {
        FusionEvent e;
        uint32_t n;   ///< processing-order counter
    };

    void account(SourceCounters& c, const ApplyResult& r, bool late)
    {
        switch (r.outcome) {
            case ApplyOutcome::Accepted:
            case ApplyOutcome::Initialized:
            case ApplyOutcome::Input:
                ++c.accepted;
                if (late) ++c.late;
                break;
            case ApplyOutcome::AcceptedRecovery:
                ++c.accepted;
                ++c.recoveries;
                if (late) ++c.late;
                break;
            case ApplyOutcome::RejectedGate: ++c.rejectedGate; break;
            case ApplyOutcome::RejectedInvalid: ++c.rejectedInvalid; break;
            default: ++c.notUsed; break;
        }
    }

    void logEvent(const FusionEvent& e)
    {
        if (cfg_.policy != LatePolicy::AcqReplay) return;
        if (logCount_ == kLog) {   // full: drop the oldest (older than any usable snapshot in practice)
            logStart_ = (logStart_ + 1u) % kLog;
            --logCount_;
        }
        log_[(logStart_ + logCount_) % kLog] = Logged{e, ++counter_};
        ++logCount_;
    }

    void snapshotIfDue()
    {
        if (cfg_.policy != LatePolicy::AcqReplay || !f_.initialized()) return;
        const uint32_t t = f_.timeMs();
        if (haveSnap_ && timebase::diffMs(t, lastSnapT_) < static_cast<int32_t>(cfg_.snapshotPeriodMs)) return;
        snap_[snapHead_] = Snap{f_, t, counter_, true};
        snapHead_ = (snapHead_ + 1u) % kSnap;
        lastSnapT_ = t;
        haveSnap_ = true;
    }

    Logged& at(size_t k) { return log_[(logStart_ + k) % kLog]; }

    /**
     * Exact replay. The log holds events in processing order, which is tag order (an on-time event
     * is never older than the filter time; replays rebuild the order). Each snapshot records the log
     * counter at the moment it was taken, so events processed after it (even with an equal tag) are
     * identified exactly. Works in place: no temporary event array (bounded stack).
     */
    ApplyResult replay(const FusionEvent& late)
    {
        int best = -1;
        // a snapshot is usable only if every event processed after it is still in the log
        const uint32_t oldestN = logCount_ > 0u ? at(0).n : counter_ + 1u;
        for (size_t i = 0; i < kSnap; ++i) {
            if (!snap_[i].used || timebase::diffMs(snap_[i].t, late.tAcq) > 0) continue;
            if (snap_[i].n + 1u < oldestN) continue;   // history after this snapshot was dropped
            if (best < 0 || timebase::diffMs(snap_[i].t, snap_[best].t) > 0) best = static_cast<int>(i);
        }
        if (best < 0) {
            tooOld_ = true;
            return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
        }
        const Snap sb = snap_[best];
        size_t k0 = logCount_;
        for (size_t k = 0; k < logCount_; ++k)
            if (at(k).n > sb.n) {
                k0 = k;
                break;
            }
        size_t kp = logCount_;
        for (size_t k = k0; k < logCount_; ++k)
            if (timebase::diffMs(at(k).e.tAcq, late.tAcq) > 0) {
                kp = k;
                break;
            }
        // insert the late event at kp (ring shift); if full, drop the oldest entry first
        if (logCount_ == kLog) {
            if (k0 == 0u || kp == 0u) {   // cannot drop history we are about to replay
                tooOld_ = true;
                return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
            }
            logStart_ = (logStart_ + 1u) % kLog;
            --logCount_;
            --k0;
            --kp;
        }
        for (size_t k = logCount_; k > kp; --k) at(k) = at(k - 1);
        at(kp) = Logged{late, 0u};
        ++logCount_;
        // invalidate snapshots newer than the restored one: they describe the uncorrected history
        for (size_t i = 0; i < kSnap; ++i)
            if (snap_[i].used && snap_[i].n > sb.n) snap_[i].used = false;
        f_ = sb.f;
        lastSnapT_ = sb.t;
        counter_ = sb.n;
        ApplyResult mine{ApplyOutcome::NotUsed, NAN, NAN};
        for (size_t k = k0; k < logCount_; ++k) {
            Logged& L = at(k);
            L.n = ++counter_;
            if (timebase::diffMs(L.e.tAcq, f_.timeMs()) > 0) f_.predictTo(L.e.tAcq);
            const ApplyResult r = f_.apply(L.e, 0.0f, LatePolicy::AcqReplay);
            if (k == kp) mine = r;
            snapshotIfDue();
        }
        return mine;
    }

    Filter f_;
    Config cfg_;
    SourceCounters cnt_[kEvTypes]{};
    bool seen_[kEvTypes]{};
    uint32_t lastSeq_[kEvTypes]{};
    uint32_t lastTag_[kEvTypes]{};
    // replay
    Logged log_[kLog]{};
    size_t logStart_ = 0u;
    size_t logCount_ = 0u;
    uint32_t counter_ = 0u;
    Snap snap_[kSnap]{};
    size_t snapHead_ = 0u;
    uint32_t lastSnapT_ = 0u;
    bool haveSnap_ = false;
    bool tooOld_ = false;
};

}  // namespace m10
}  // namespace pg

#endif  // PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_M10_FUSION_HPP
