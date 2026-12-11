#include "HighMotionProcessor.h"
#include <math.h>
#include <algorithm>

namespace highmotion {
constexpr unsigned Processor::TAPS;
constexpr unsigned Processor::AXES;
constexpr unsigned Processor::IMU_CAPACITY;
constexpr unsigned Processor::PPG_CAPACITY;
constexpr unsigned Processor::IBI_CAPACITY;
namespace {
float clamp(float x, float lo, float hi) { return std::max(lo, std::min(x, hi)); }
float alpha(float dt, float seconds) { return dt / (std::max(seconds, 0.001f) + dt); }
bool after(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) >= 0; }
// Insertion sort for the small interval arrays used here (<= IBI_CAPACITY).
// std::sort on these short arrays trips a GCC -Warray-bounds false positive.
void sortSmall(float *v, unsigned n) {
    for (unsigned i = 1; i < n; ++i)
        for (unsigned j = i; j > 0 && v[j] < v[j - 1]; --j) std::swap(v[j], v[j - 1]);
}
}
const char *reasonName(Reason r) {
    static const char *names[] = {"NONE", "INACTIVE", "WARMUP", "ALIGNMENT", "TIMING",
        "NUMERIC", "AMPLITUDE", "MORPHOLOGY", "MOTION_COUPLING", "INTERVAL",
        "ACQUIRING", "STALE", "QUEUE_FULL"};
    unsigned i = static_cast<unsigned>(r);
    return i < sizeof(names)/sizeof(names[0]) ? names[i] : "UNKNOWN";
}
const char *beatCodeName(BeatCode code) {
    static const char *names[] = {"ACCEPT", "ACCEPT_OCTAVE", "ACCEPT_CONFIRMED",
        "ACCEPT_RESTORED", "REJ_AMPLITUDE", "REJ_MOTION", "REJ_SHORT",
        "REJ_PENDING", "REJ_LONG", "ACQUIRE", "SEEDED"};
    unsigned i = static_cast<unsigned>(code);
    return i < sizeof(names)/sizeof(names[0]) ? names[i] : "UNKNOWN";
}
const char *outputSourceName(OutputSource source) {
    switch (source) {
    case OutputSource::LMS: return "LMS";
    case OutputSource::HIGH_MOTION: return "HIGH_MOTION";
    case OutputSource::HIGH_MOTION_STALE: return "HIGH_MOTION_STALE";
    case OutputSource::HM_FLOOR: return "HM_FLOOR";
    case OutputSource::RHYTHM: return "RHYTHM";
    case OutputSource::NO_PULSE: return "NO_PULSE";
    default: return "INVALID";
    }
}
float highMotionFloor(float frozenFloorHr, float secondsInHigh,
                      float decayDelayS, float decayBpmPerMin) {   // [HM-FLOOR]
    if (!isfinite(frozenFloorHr) || frozenFloorHr < 40.0f || frozenFloorHr > 200.0f)
        return NAN;
    const float decayMin = secondsInHigh > decayDelayS
        ? (secondsInHigh - decayDelayS) / 60.0f : 0.0f;
    const float floorHr = frozenFloorHr - decayBpmPerMin * decayMin;
    return floorHr >= 40.0f ? floorHr : NAN;
}
OutputSelection selectOutputValue(float original, float independent,
                                  bool independentValid, bool highMotion,
                                  float minimum, float maximum) {
    if (highMotion) {
        if (independentValid && isfinite(independent) &&
            independent >= minimum && independent <= maximum)
            return {independent, OutputSource::HIGH_MOTION};
        return {NAN, OutputSource::INVALID};
    }
    if (isfinite(original) && original >= minimum && original <= maximum)
        return {original, OutputSource::LMS};
    return {NAN, OutputSource::INVALID};
}
OutputSelection selectHighMotionValue(
    float latest,
    bool latestValid,
    float lastHighMotion,
    bool hasLastHighMotion,
    float minimum,
    float maximum
) {
    // Only publish a fresh, valid HIGH-motion estimate.
    if (latestValid &&
        isfinite(latest) &&
        latest >= minimum &&
        latest <= maximum) {

        return {latest, OutputSource::HIGH_MOTION};
    }

    // If a noisy beat is rejected, hold the last HIGH-processor value so the
    // display does not jump to LMS or go blank during a brief artifact gap.
    if (hasLastHighMotion && isfinite(lastHighMotion) &&
        lastHighMotion >= minimum && lastHighMotion <= maximum)
        return {lastHighMotion, OutputSource::HIGH_MOTION_STALE};
    return {NAN, OutputSource::INVALID};
}
float trackRecentIbiUs(const float *recentIntervalsUs, unsigned sampleCount,
                       float trackedIbiUs, float intervalTolerance) {
    if (!recentIntervalsUs || sampleCount == 0) return NAN;

    float recent[3];
    const unsigned count = std::min(sampleCount, 3u);
    unsigned validCount = 0;
    for (unsigned i = 0; i < count; ++i) {
        const float interval = recentIntervalsUs[i];
        if (isfinite(interval) && interval > 0.0f)
            recent[validCount++] = interval;
    }
    if (validCount == 0) return NAN;

    sortSmall(recent, validCount);
    const float median = (validCount % 2u)
        ? recent[validCount / 2u]
        : 0.5f * (recent[validCount / 2u - 1u] + recent[validCount / 2u]);

    if (!isfinite(trackedIbiUs) || trackedIbiUs <= 0.0f ||
        fabsf(median - trackedIbiUs) / trackedIbiUs <= intervalTolerance)
        return median;

    // A substantial cadence change needs support from at least two recent
    // intervals. This rejects a lone false crest without slowing a real
    // change for more than one additional beat.
    unsigned supportingIntervals = 0;
    for (unsigned i = 0; i < validCount; ++i) {
        if (fabsf(recent[i] - median) / median <= intervalTolerance)
            ++supportingIntervals;
    }
    return supportingIntervals >= 2u ? median : trackedIbiUs;
}
Processor::Processor(const Config &config) : config_(config), periodUs_(config.initialSamplePeriodUs) {}
void Processor::resetSignal(uint32_t nowUs) {
    for (unsigned a = 0; a < AXES; ++a) {
        referenceDc_[a] = refPower_[a] = crossPower_[a] = 0;
        for (unsigned t = 0; t < TAPS; ++t) weights_[a][t] = refs_[a][t] = 0;
    }
    initialized_ = haveBeat_ = false;
    haveSampleClock_ = false;
    ibiHead_ = ibiCount_ = 0;
    pendingCandidateTime_ = 0;
    pendingIntervalUs_ = 0.0f;
    havePendingInterval_ = false;
    pendingCount_ = 0;
    activeRefUs_ = 0.0f; lastAcceptedUs_ = 0.0f; agreeRun_ = 0;
    rawPower_ = cleanPower_ = predictedPower_ = dc_ = cleanDc_ = low_ = amplitude_ = 0;
    beatHr_ = trackedIbiUs_ = 0;
    anchorHr_ = prevIntervalUs_ = 0;
    pulsePower_ = peak_ = 0;
    for (unsigned i = 0; i < W1; ++i) w1Buffer_[i] = 0.0f;
    for (unsigned i = 0; i < W2; ++i) w2Buffer_[i] = 0.0f;
    w1Index_ = w2Index_ = 0;
    w1Sum_ = w2Sum_ = zMean_ = 0.0f;
    pulseRegionActive_ = false;
    pulseRegionStartUs_ = 0;
    pulseRegionLastAboveUs_ = 0;
    regionArea_ = regionMomentUs_ = 0;
    lastEstimateUs_ = 0;
    started_ = nowUs;
    result_.ready = result_.valid = result_.aligned = result_.adapting = false;
    result_.hr = result_.ibiMs = result_.confidence = result_.coefficientNorm = 0;
    result_.rawIbiMs = result_.correctedIbiMs = result_.trackedIbiMs =
    result_.beatAgeMs = 0;
}
void Processor::setActive(bool highMotion, bool contact, uint32_t nowUs) {
    // Keep the independent shadow filter warm across classifier transitions.
    // Contact loss still discards all physiological history immediately.
    if (contact != contact_) {
        resetSignal(nowUs);
        ppgCount_ = ppgHead_ = 0;
        contact_ = contact;
        haveSampleClock_ = false;
        result_.reason = contact ? Reason::WARMUP : Reason::INACTIVE;
    }
    const bool wasActive = result_.active;
    result_.active = highMotion && contact;
    if (!wasActive && result_.active) {
        // Entering HIGH: start from the last validated LMS rhythm (if recent)
        // so the first HIGH estimates cannot jump to a half/double rate.
        if (refIbiUs_ > 0.0f && nowUs - refTimeUs_ <= config_.referenceMaxAgeUs)
            seedRhythm(refIbiUs_);
        else
            activeRefUs_ = 0.0f;
    }
}
void Processor::noteTrustedReference(float ibiMs, bool valid, uint32_t nowUs) {
    if (!valid || !isfinite(ibiMs) || ibiMs < 300.0f || ibiMs > 2000.0f) return;
    refIbiUs_ = ibiMs * 1000.0f;
    refTimeUs_ = nowUs;
}
void Processor::seedRhythm(float ibiUs) {
    if (!(ibiUs > 0.0f)) return;
    for (unsigned i = 0; i < IBI_CAPACITY; ++i) ibis_[i] = ibiUs;
    ibiCount_ = IBI_CAPACITY; ibiHead_ = 0;
    // Keep a running HIGH estimate as the smoothing anchor; the LMS seed
    // only fills the interval history. Otherwise HR jumps at HIGH entry
    // (Test 15:11: 110.8 -> 157.9 bpm from a polluted LMS IBI).
    trackedIbiUs_ = ibiUs; beatHr_ = 60000000.0f / ibiUs;
    if (anchorHr_ <= 0.0f) anchorHr_ = beatHr_;
    prevIntervalUs_ = 0;
    activeRefUs_ = ibiUs; lastAcceptedUs_ = ibiUs; agreeRun_ = 0;
    havePendingInterval_ = false; pendingCount_ = 0;
    pushEvent(lastSample_, BeatCode::SEEDED, ibiUs, ibiUs, 0.0f, 0.0f);
}
void Processor::pushEvent(uint32_t time, BeatCode code, float rawUs, float usedUs,
                          float amplitude, float confidence) {
    if (eventCount_ == EVENT_CAPACITY) { ++eventsDropped_; return; }
    BeatEvent &e = events_[(eventHead_ + eventCount_) % EVENT_CAPACITY];
    e.timeUs = time; e.code = code;
    e.rawIntervalMs = rawUs * 0.001f; e.usedIntervalMs = usedUs * 0.001f;
    e.amplitude = amplitude; e.confidence = confidence;
    e.hr = result_.valid ? result_.hr : 0.0f;
    e.refIbiMs = activeRefUs_ * 0.001f;
    ++eventCount_;
}
bool Processor::popEvent(BeatEvent &out) {
    if (!eventCount_) return false;
    out = events_[eventHead_];
    eventHead_ = (eventHead_ + 1) % EVENT_CAPACITY;
    --eventCount_;
    return true;
}
float Processor::octaveNormalize(float intervalUs, bool *fixed) const {
    if (fixed) *fixed = false;
    const float ref = trackedIbiUs_ > 0.0f ? trackedIbiUs_ : activeRefUs_;
    if (!config_.octaveGuard || ref <= 0.0f) return intervalUs;
    const float ratio = intervalUs / ref;
    // Only a clear ~2x / ~3x spacing is treated as missed beat(s). The narrow
    // windows keep this self-correcting: if HR drifts high, ordinary intervals
    // fall outside them and pull HR back down instead of being halved.
    float divisor = 1.0f;
    if (ratio >= config_.octaveRatioMin && ratio <= config_.octaveRatioMax) divisor = 2.0f;
    else if (ratio >= config_.tripleRatioMin && ratio <= config_.tripleRatioMax) divisor = 3.0f;
    if (intervalUs / divisor < static_cast<float>(config_.minIbiUs)) divisor = 1.0f;
    if (divisor > 1.0f && fixed) *fixed = true;
    return intervalUs / divisor;
}
void Processor::beginBatch(uint32_t receivedUs, unsigned count) {
    batchTime_ = receivedUs - config_.ppgLatencyUs;
    batchCount_ = count;
    batchIndex_ = 0;
    if (!rateStarted_) { rateStarted_ = true; rateStart_ = receivedUs; }
    uint32_t elapsed = receivedUs - rateStart_;
    // Count received samples independently, including outside HIGH motion.
    if (elapsed >= 2000000 && rateSamples_) {
        float measured = static_cast<float>(elapsed) / rateSamples_;
        if (measured >= 2500 && measured <= 20000) periodUs_ = measured;
        rateSamples_ = 0;
        rateStart_ = receivedUs;
    }
    rateSamples_ += count;
    // The FIFO reception timestamp is still useful for oversized batches.
    // Do not discard an entire processing history merely because a batch
    // contains more samples than the preferred batch size.
    batchReliable_ = count > 0 && isfinite(periodUs_) &&
        periodUs_ >= 2500 && periodUs_ <= 20000;
    result_.samplePeriodUs = periodUs_;
}
void Processor::pushPpg(float raw) {
    unsigned index = batchIndex_++;
    if (!contact_ || index >= batchCount_) return;
    if (ppgCount_ == PPG_CAPACITY) {
        resetSignal(batchTime_);
        ppgCount_ = ppgHead_ = 0;
        reject(Reason::QUEUE_FULL);
        return;
    }
    // Anchor the newest FIFO sample to receipt; sensor latency is unknown.
    uint32_t time = batchTime_ - static_cast<uint32_t>((batchCount_ - index - 1) * periodUs_);
    bool reliable = batchReliable_;
    if (haveSampleClock_ && reliable) {
        uint32_t predicted = sampleClock_ + static_cast<uint32_t>(periodUs_);
        int32_t phaseError = static_cast<int32_t>(time - predicted);
        if (fabsf(static_cast<float>(phaseError)) <= config_.timestampJitterUs) {
            float correction = clamp(static_cast<float>(phaseError),
                -periodUs_ * config_.timestampCorrectionFraction,
                 periodUs_ * config_.timestampCorrectionFraction);
            time = predicted + static_cast<int32_t>(correction);
        } else {
            // A delayed FIFO receipt can shift the timestamp by >20ms.
            // Keep real elapsed time where it advances, but do not send the
            // following samples backwards. Recovery happens in process().
            if (!after(time, predicted)) time = predicted;
        }
    }
    sampleClock_ = time;
    haveSampleClock_ = reliable;
    ppg_[(ppgHead_ + ppgCount_) % PPG_CAPACITY] = {time, raw, reliable};
    ++ppgCount_;
}
void Processor::pushImu(uint32_t readMidpointUs, float ax, float ay, float az, bool valid) {
    Imu sample = {readMidpointUs - config_.imuLatencyUs, {ax, ay, az},
        valid && isfinite(ax) && isfinite(ay) && isfinite(az)};
    if (imuCount_) {
        const auto &last = imu_[(imuHead_ + imuCount_ - 1) % IMU_CAPACITY];
        if (!after(sample.time, last.time) || sample.time == last.time) return;
    }
    if (imuCount_ == IMU_CAPACITY) { imuHead_ = (imuHead_ + 1) % IMU_CAPACITY; --imuCount_; }
    imu_[(imuHead_ + imuCount_) % IMU_CAPACITY] = sample;
    ++imuCount_;
}
bool Processor::interpolate(uint32_t time, float *axis) const {
    for (unsigned i = 1; i < imuCount_; ++i) {
        const auto &left = imu_[(imuHead_ + i - 1) % IMU_CAPACITY];
        const auto &right = imu_[(imuHead_ + i) % IMU_CAPACITY];
        if (!after(time, left.time) || !after(right.time, time)) continue;
        uint32_t gap = right.time - left.time;
        if (!left.valid || !right.valid || !gap || gap > config_.maxImuGapUs) return false;
        float fraction = static_cast<float>(time - left.time) / gap;
        for (unsigned a = 0; a < AXES; ++a) axis[a] = left.axis[a] + fraction * (right.axis[a] - left.axis[a]);
        return true;
    }
    return false;
}
void Processor::reject(Reason reason, bool invalidate) {
    ++result_.rejected;

    switch (reason) {
        case Reason::AMPLITUDE:
            ++result_.amplitudeRejects;
            break;

        case Reason::MORPHOLOGY:
            ++result_.morphologyRejects;
            break;

        case Reason::INTERVAL:
            ++result_.intervalRejects;
            break;

        case Reason::MOTION_COUPLING:
            ++result_.motionRejects;
            break;

        case Reason::TIMING:
        case Reason::ALIGNMENT:
            ++result_.timingRejects;
            break;

        default:
            break;
    }

    if (invalidate || !result_.valid)
        result_.reason = reason;

    result_.lastRejection = reason;

    if (invalidate)
        result_.valid = false;
}
void Processor::poll(uint32_t nowUs) {
    while (ppgCount_) {
        const Ppg sample = ppg_[ppgHead_];
        float axis[AXES];
        const bool aligned = sample.reliable && interpolate(sample.time, axis);
        const bool expired = after(nowUs, sample.time) &&
                             nowUs - sample.time > config_.alignmentWaitUs;
        if (!aligned && !expired && sample.reliable) break;
        ppgHead_ = (ppgHead_ + 1) % PPG_CAPACITY;
        --ppgCount_;
        if (!aligned) {
            // Use the nearest available valid accelerometer sample if no
            // bracketing pair arrived in time. Sample-and-hold is less exact
            // than interpolation, but avoids repeatedly destroying an
            // established beat history during ordinary FIFO/IMU jitter.
            bool found = false;
            uint32_t closestDelta = 0xFFFFFFFFu;
            for (unsigned i = 0; i < imuCount_; ++i) {
                const Imu &imu = imu_[(imuHead_ + i) % IMU_CAPACITY];
                if (!imu.valid) continue;
                const uint32_t delta = after(sample.time, imu.time)
                    ? sample.time - imu.time : imu.time - sample.time;
                if (!found || delta < closestDelta) {
                    closestDelta = delta;
                    for (unsigned a = 0; a < AXES; ++a) axis[a] = imu.axis[a];
                    found = true;
                }
            }
            if (!found) {
                // No usable motion reference: subtract no new artifact.
                // Keep PPG and heartbeat timing alive until IMU resumes.
                for (unsigned a = 0; a < AXES; ++a) axis[a] = referenceDc_[a];
            }
        }
        process(sample, axis);
        result_.aligned = aligned;
    }
    // Display the latest beat-derived HR between pulses, with the existing 10s limit.
    if (contact_ && result_.valid &&
        nowUs - lastEstimateUs_ > config_.staleUs) {
        result_.valid = result_.ready = false;
        result_.hr = result_.ibiMs = result_.confidence = 0;
        // Do not show the old value, but preserve rhythm as a reacquisition
        // prior. A single short crest after a gap must not seed 158 BPM.
        result_.reason = Reason::STALE;
    }
    // If no qualified candidate has appeared for a long time, restart just
    // the beat-acquisition history; do not discard the adapted NLMS filter.
    if (contact_ && haveBeat_ && nowUs - lastBeat_ > config_.staleUs) {
        haveBeat_ = false;
        havePendingInterval_ = false;
        // Keep the previously established median for the next acquisition.
        // Only a physical contact change resets that history.
        if (!result_.valid) result_.reason = Reason::STALE;
    }
}
void Processor::process(const Ppg &sample, const float *axis) {
    if (!isfinite(sample.raw)) { resetSignal(sample.time); reject(Reason::NUMERIC); return; }
    if (initialized_ && (!after(sample.time, lastSample_) || sample.time == lastSample_)) {
        // Duplicate/out-of-order timestamps are not new optical information.
        // Ignore that sample without erasing the established heartbeat.
        return;
    }
    if (initialized_ && sample.time - lastSample_ > config_.maxPpgGapUs) {
        // A FIFO delay is a gap, not proof that every past heartbeat and
        // every adapted NLMS coefficient was wrong. Restart only an open
        // pulse region; keep the running rhythm and adaptive filter.
        pulseRegionActive_ = false;
    }
    if (!initialized_) {
        dc_ = sample.raw;
        for (unsigned a = 0; a < AXES; ++a) referenceDc_[a] = axis[a];
        lastSample_ = sample.time;
        initialized_ = true;
        result_.aligned = true;
        return;
    }
    // Bound the IIR update for a delayed sample; the actual timestamp is
    // retained for IBI calculation rather than compressing the time axis.
    const float dt = std::min(0.05f, (sample.time - lastSample_) * 1e-6f);
    lastSample_ = sample.time;
    dc_ += alpha(dt, config_.ppgDcSeconds) * (sample.raw - dc_);
    float raw = sample.raw - dc_, predicted = 0, energy = 0;
    for (unsigned a = 0; a < AXES; ++a) {
        referenceDc_[a] += alpha(dt, config_.referenceDcSeconds) * (axis[a] - referenceDc_[a]);
        for (unsigned t = TAPS - 1; t > 0; --t) refs_[a][t] = refs_[a][t-1];
        refs_[a][0] = (axis[a] - referenceDc_[a]) * config_.referenceScale;
        for (unsigned t = 0; t < TAPS; ++t) {
            energy += refs_[a][t] * refs_[a][t];
            predicted += weights_[a][t] * refs_[a][t];
        }
    }
    // Permit full-size motion-artifact removal; the old 0.8 x RMS cap
    // routinely left most large movement transients in the optical signal.
    const float predictionLimit = config_.predictionRmsLimit *
        sqrtf(std::max(1.0f, std::max(rawPower_, 0.1f * raw * raw)));
    predicted = clamp(predicted, -predictionLimit, predictionLimit);
    float clean = raw - predicted;
    if (!isfinite(clean) || !isfinite(energy)) { resetSignal(sample.time); reject(Reason::NUMERIC); return; }
    result_.adapting = energy > config_.motionEnergyFloor;
    float norm = 0;
    // Normalize cancellation adaptation to elapsed sample time.
    const float rateScale = clamp(dt / 0.010f, 0.25f, 1.5f);
    for (unsigned a = 0; a < AXES; ++a) for (unsigned t = 0; t < TAPS; ++t) {
        float step = result_.adapting ? rateScale * config_.learningRate *
            clamp(clean, -config_.maxAdaptError, config_.maxAdaptError) *
            refs_[a][t] / std::max(config_.normalization + energy, 0.001f) : 0;
        weights_[a][t] = clamp(weights_[a][t] * std::max(0.0f, 1 - config_.leakagePerSecond * dt) +
            clamp(step, -config_.maxCoefficientStep, config_.maxCoefficientStep),
            -config_.coefficientBound, config_.coefficientBound);
        norm += weights_[a][t] * weights_[a][t];
    }
    result_.coefficientNorm = sqrtf(norm);
    float aPower = alpha(dt, 1.0f);
    rawPower_ += aPower * (raw * raw - rawPower_);
    cleanPower_ += aPower * (clean * clean - cleanPower_);
    predictedPower_ += aPower * (predicted * predicted - predictedPower_);
    for (unsigned a = 0; a < AXES; ++a) {
        refPower_[a] += aPower * (refs_[a][0] * refs_[a][0] - refPower_[a]);
        crossPower_[a] += aPower * (clean * refs_[a][0] - crossPower_[a]);
    }
    // Two-stage optical baseline removal (PPG DC and post-NLMS high-pass)
    // followed by low-pass smoothing (~3.5 Hz at default settings).
    // Attenuates slow strap shifts and high-frequency spikes before timing.
    cleanDc_ += alpha(dt, config_.residualDcSeconds) * (clean - cleanDc_);
    const float opticalPulse = -(clean - cleanDc_);
    low_ += alpha(dt, config_.lowPassSeconds) * (opticalPulse - low_);
    pulsePower_ += aPower * (low_ * low_ - pulsePower_);
    if (!isfinite(low_) || !isfinite(cleanPower_) || !isfinite(norm)) {
        resetSignal(sample.time); reject(Reason::NUMERIC); return;
    }
    result_.aligned = true;

    // Independent Elgendi-style pulse-region detector at the observed
    // ~100 Hz PPG processing rate; this does NOT touch original LMS state.
    const float positivePulse = std::max(0.0f, low_); // already inverted
    const float z = positivePulse * positivePulse;
    w1Sum_ += z - w1Buffer_[w1Index_];
    w1Buffer_[w1Index_] = z;
    w1Index_ = (w1Index_ + 1) % W1;
    w2Sum_ += z - w2Buffer_[w2Index_];
    w2Buffer_[w2Index_] = z;
    w2Index_ = (w2Index_ + 1) % W2;
    // Clip the long-term energy update so one motion spike cannot raise the
    // Elgendi offset far above real pulse energy for tens of seconds.
    zMean_ += 0.001f * (std::min(z, 4.0f * zMean_ + 1.0f) - zMean_);

    // Fill FIR windows during warmup, but do not emit partial pulse regions.
    if (sample.time - started_ < config_.warmupUs) {
        pulseRegionActive_ = false;
        result_.reason = Reason::WARMUP;
        return;
    }

    const bool aboveThreshold =
        (w1Sum_ / static_cast<float>(W1)) >
        (w2Sum_ / static_cast<float>(W2) + config_.envelopeOffset * zMean_);

    // Keep Elgendi's adjacent-crest segmentation, but do not discard a
    // whole optical section when walking movement keeps the envelope high.
    // IMPORTANT: region closure must not depend on trackedIbiUs_.
    // A false 2x rhythm previously shortened the region deadline, which
    // could turn a continuous motion plateau into repeated false beats.
    if (aboveThreshold) {
        if (!pulseRegionActive_) {
            pulseRegionActive_ = true;
            pulseRegionStartUs_ = sample.time;
            pulseRegionLastAboveUs_ = sample.time;
            peak_ = positivePulse;
            peakTime_ = sample.time;
            regionArea_ = regionMomentUs_ = 0.0f;
        }
        pulseRegionLastAboveUs_ = sample.time;
        regionArea_ += positivePulse;
        regionMomentUs_ += positivePulse *
            static_cast<float>(sample.time - pulseRegionStartUs_);
        if (positivePulse > peak_) {
            peak_ = positivePulse;
            peakTime_ = sample.time;
        }
    }

    if (pulseRegionActive_) {
        const bool closedByEnvelope = !aboveThreshold &&
            sample.time - pulseRegionLastAboveUs_ >= 85000UL;
        const bool timedOut =
            sample.time - pulseRegionStartUs_ >= config_.maxPulseRegionUs;
        if (closedByEnvelope || timedOut) {
            // A region still open after maxPulseRegionUs is closed at its crest
            // (it is not discarded), so a sustained motion envelope cannot
            // starve the beat stream.
            pulseRegionActive_ = false;
            const uint32_t widthUs = pulseRegionLastAboveUs_ - pulseRegionStartUs_;
            if (widthUs >= 20000UL && peak_ >= config_.minPulseAmplitude) {
                const float peakOffset = static_cast<float>(peakTime_ - pulseRegionStartUs_);
                const float centroidOffset = regionArea_ > 0.0f
                    ? regionMomentUs_ / regionArea_ : peakOffset;
                const uint32_t beatTime = pulseRegionStartUs_ + static_cast<uint32_t>(
                    0.80f * peakOffset + 0.20f * centroidOffset + 0.5f);
                candidate(beatTime, peak_, beatTime - pulseRegionStartUs_);
            }
        }
    }
}
// Target interval from the newest rateWindowIntervals intervals, returned as
// the interval equivalent of a mean instantaneous rate (harmonic mean).
// Clear rhythm (consensus): only the newest agreeing intervals are averaged.
// Otherwise all intervals are averaged (see Config: HIGH HR tracking).
float Processor::windowIbiUs(bool *clearRhythm) const {
    if (clearRhythm) *clearRhythm = false;
    const unsigned window = std::max(1u, std::min<unsigned>(config_.rateWindowIntervals, IBI_CAPACITY));
    const unsigned n = std::min(ibiCount_, window);
    if (!n) return 0.0f;
    float newest[IBI_CAPACITY], sorted[IBI_CAPACITY];
    for (unsigned i = 0; i < n; ++i)
        newest[i] = sorted[i] = ibis_[(ibiHead_ + IBI_CAPACITY - 1u - i) % IBI_CAPACITY];
    sortSmall(sorted, n);
    const float median = (n % 2u) ? sorted[n / 2u] : 0.5f * (sorted[n / 2u - 1u] + sorted[n / 2u]);
    const float tolerance = config_.consensusTolerance * median;
    unsigned agreeing = 0;
    for (unsigned i = 0; i < n; ++i)
        if (fabsf(newest[i] - median) <= tolerance) ++agreeing;
    const bool consensus = n >= 3u && agreeing >= config_.consensusFraction * n;
    const unsigned keep = consensus ? std::max<unsigned>(1u, config_.consensusIntervals) : n;
    float rate = 0.0f;
    unsigned used = 0;
    for (unsigned i = 0; i < n && used < keep; ++i) {
        if (consensus && fabsf(newest[i] - median) > tolerance) continue;
        rate += 1.0f / newest[i];
        ++used;
    }
    if (clearRhythm) *clearRhythm = consensus;
    return static_cast<float>(used) / rate;
}
void Processor::candidate(uint32_t time, float amplitude, uint32_t riseUs) {
    result_.candidateAmplitude = amplitude;
    result_.candidateRiseMs = riseUs * 0.001f;
    result_.candidateFloor = config_.minPulseAmplitude;

    float correlation = 0;
    for (unsigned a = 0; a < AXES; ++a)
        correlation = std::max(correlation, fabsf(crossPower_[a]) /
            sqrtf(std::max(1.0f, cleanPower_ * refPower_[a])));
    const float cancellation = sqrtf(predictedPower_ / std::max(1.0f, rawPower_));
    result_.residualCorrelation = correlation;
    result_.cancellationRatio = cancellation;
    result_.referenceIbiMs = activeRefUs_ * 0.001f;
    const float confidence = clamp(1.0f - correlation, 0.0f, 1.0f) *
                             clamp(1.0f - 0.5f * cancellation, 0.0f, 1.0f);
    // Confidence is reported for diagnostics only; it does not reject beats.

    if (!haveBeat_) {
        lastBeat_ = time;
        haveBeat_ = true;
        havePendingInterval_ = false;
        pendingCount_ = 0;
        prevIntervalUs_ = 0.0f;
        if (!result_.valid) result_.reason = Reason::ACQUIRING;
        pushEvent(time, BeatCode::ACQUIRE, 0, 0, amplitude, confidence);
        return;
    }
    const uint32_t interval = time - lastBeat_;
    result_.rawIbiMs = interval * 0.001f;
    if (interval < config_.minIbiUs) {
        // Preserve the existing physical refractory period. A closer crest
        // does not move the timing anchor or affect HR.
        reject(Reason::INTERVAL, false);
        pushEvent(time, BeatCode::REJ_SHORT, interval, 0, amplitude, confidence);
        return;
    }

    // Missed-beat guard. A spacing of ~2x / ~3x the smoothed rhythm (or the
    // LMS reference before the first estimate) is divided down.
    bool octaveFixed = false;
    float rateInterval = octaveNormalize(static_cast<float>(interval), &octaveFixed);
    // Split guard (Config::splitGuardRatio): a crest that came well before
    // one divided beat makes this interval the tail of a split beat.
    if (octaveFixed && prevIntervalUs_ > 0.0f &&
        prevIntervalUs_ < config_.splitGuardRatio * rateInterval) {
        rateInterval = static_cast<float>(interval);
        octaveFixed = false;
    }
    prevIntervalUs_ = static_cast<float>(interval);

    // A gap too long to be one beat re-seeds timing at this crest.
    if (rateInterval > config_.maxIbiUs) {
        lastBeat_ = time;
        reject(Reason::INTERVAL, false);
        pushEvent(time, BeatCode::REJ_LONG, interval, 0, amplitude, confidence);
        return;
    }
    lastBeat_ = time;
    if (octaveFixed) ++result_.octaveCorrections;

    result_.correctedIbiMs = rateInterval * 0.001f;
    ibis_[ibiHead_] = rateInterval;
    ibiHead_ = (ibiHead_ + 1u) % IBI_CAPACITY;
    if (ibiCount_ < IBI_CAPACITY) ++ibiCount_;

    // Consecutive agreeing intervals (diagnostic only).
    if (lastAcceptedUs_ > 0.0f &&
        fabsf(rateInterval - lastAcceptedUs_) / lastAcceptedUs_ <= config_.agreeTolerance) {
        if (agreeRun_ < 250) ++agreeRun_;
    } else {
        agreeRun_ = 0;
    }
    lastAcceptedUs_ = rateInterval;
    result_.agreeRun = agreeRun_;

    // Target from the interval window, then a time-based smoothed and
    // slew-limited step from the last published HIGH HR (the anchor). The
    // anchor survives a stale gap, so the first beat after one is still
    // limited (Test10: 93.5 -> 42.6 bpm after a gap).
    bool clearRhythm = false;
    const float targetHr = 60000000.0f / windowIbiUs(&clearRhythm);
    if (anchorHr_ > 0.0f) {
        const float dt = clamp(static_cast<float>(time - lastEstimateUs_) * 1e-6f, 0.05f, 2.0f);
        float delta = targetHr - anchorHr_;
        const bool acquiring = activeRefUs_ <= 0.0f && ibiCount_ < config_.acquisitionIntervals;
        if (!acquiring) {
            const float tau = clearRhythm ? config_.cleanTauS : config_.hrTauS;
            const float slew = (clearRhythm ? config_.cleanSlewBpmPerS : config_.hrSlewBpmPerS) * dt;
            delta *= 1.0f - expf(-dt / std::max(tau, 0.1f));
            delta = clamp(delta, -slew, slew);
        }
        beatHr_ = anchorHr_ + delta;
    } else {
        beatHr_ = targetHr;
    }
    trackedIbiUs_ = 60000000.0f / beatHr_;
    // Follow the real rhythm: the reference tracks accepted beats (slowly),
    // so a genuine HR change is not later mistaken for an octave error.
    if (activeRefUs_ > 0.0f) activeRefUs_ = 0.7f * activeRefUs_ + 0.3f * rateInterval;
    anchorHr_ = beatHr_;
    ++result_.accepted;
    lastEstimateUs_ = time;
    result_.ready = result_.valid = true;
    result_.hr = beatHr_;
    // Report the period actually used for independent HIGH HR; this is
    // distinct from original LMS IBI published elsewhere by main.cpp.
    result_.ibiMs = trackedIbiUs_ * 0.001f;
    result_.trackedIbiMs = result_.ibiMs;
    result_.beatAgeMs = 0;
    result_.confidence = confidence;
    result_.reason = Reason::NONE;
    result_.referenceIbiMs = activeRefUs_ * 0.001f;
    pushEvent(time,
              octaveFixed ? BeatCode::ACCEPT_OCTAVE : BeatCode::ACCEPT,
              interval, rateInterval, amplitude, confidence);
}
Result Processor::read(uint32_t nowUs) const {
    Result out = result_;
    out.beatAgeMs = haveBeat_ ? static_cast<float>(nowUs - lastBeat_) * 0.001f : NAN;
    if (!out.active) { out.valid = false; out.reason = Reason::INACTIVE; }
    if (out.active && out.valid &&
        nowUs - lastEstimateUs_ > config_.staleUs) {
        out.valid = out.ready = false;
        out.reason = Reason::STALE;
    }
    if (!out.valid) out.hr = out.ibiMs = NAN;
    return out;
}

float Processor::selectHr(
    float lmsHr,
    bool highMotion,
    uint32_t nowUs,
    OutputSource *source
) const {
    if (!highMotion) {
        // (Change 1) Leaving HIGH forgets the held value, so the next HIGH
        // episode can never start from an old reading.
        lastHighHr_ = NAN;
        const OutputSelection selection = selectOutputValue(
            lmsHr, NAN, false, false, 45.0f, 200.0f);
        if (source) *source = selection.source;
        return selection.value;
    }

    const Result out = read(nowUs);
    const bool highValid = out.valid && isfinite(out.hr);
    // (Change 1) A held value expires after holdExpiryUs without a fresh beat.
    const bool holdUsable = isfinite(lastHighHr_) &&
        (nowUs - lastHighHrUs_) <= config_.holdExpiryUs;
    const OutputSelection selection = selectHighMotionValue(
        out.hr, highValid, lastHighHr_, holdUsable, 30.0f, 200.0f);
    if (selection.source == OutputSource::HIGH_MOTION) {
        lastHighHr_ = selection.value;
        lastHighHrUs_ = nowUs;
    } else if (!holdUsable) {
        lastHighHr_ = NAN;
    }
    if (source) *source = selection.source;
    return selection.value;
}

float Processor::selectIbi(float original, bool highMotion, uint32_t nowUs,
                           OutputSource *source) const {
#if HIGH_MOTION_OUTPUT_OVERRIDE
    constexpr float MIN_IBI_MS = 300.0f;
    constexpr float MAX_IBI_MS = 2000.0f;
    if (!highMotion) {
        lastHighIbiMs_ = NAN; // (Change 1) forget the held HIGH value on exit
        // Preserve the existing LMS IBI range and validity behavior in LOW and
        // MODERATE motion; only require a positive finite measured interval.
        if (isfinite(original) && original > 0.0f) {
            if (source) *source = OutputSource::LMS;
            return original;
        }
        if (source) *source = OutputSource::INVALID;
        return NAN;
    }

    const Result out = read(nowUs);
    const bool highValid = highMotion && out.valid && isfinite(out.ibiMs);
    // (Change 1) Same expiry rule as selectHr().
    const bool holdUsable = isfinite(lastHighIbiMs_) &&
        (nowUs - lastHighIbiUs_) <= config_.holdExpiryUs;
    const OutputSelection selection = selectHighMotionValue(
        out.ibiMs, highValid, lastHighIbiMs_, holdUsable,
        MIN_IBI_MS, MAX_IBI_MS);
    if (selection.source == OutputSource::HIGH_MOTION) {
        lastHighIbiMs_ = selection.value;
        lastHighIbiUs_ = nowUs;
    } else if (!holdUsable) {
        lastHighIbiMs_ = NAN;
    }
    if (source) *source = selection.source;
    return selection.value;
#else
    (void)highMotion; (void)nowUs;
    if (isfinite(original) && original > 0.0f) {
        if (source) *source = OutputSource::LMS;
        return original;
    }
    if (source) *source = OutputSource::INVALID;
    return NAN;
#endif
}
void Processor::recordProcessingTime(uint32_t elapsedUs) {
    result_.maxProcessingUs = std::max(result_.maxProcessingUs, elapsedUs);
}
}
