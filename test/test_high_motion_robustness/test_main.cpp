// Synthetic-signal tests for the HIGH-motion robustness changes (1-4).
// PPG = Gaussian systolic pulses at a chosen HR (+ accelerometer-correlated
// motion artifact); LOW motion for 20 s (LMS reference known), then HIGH.
#include <unity.h>
#include <math.h>
#include <stdlib.h>
#include <vector>
#include <HighMotionProcessor.h>
using namespace highmotion;

namespace {
struct Out { int fresh = 0, stale = 0, invalid = 0; float meanAbsErr = 0, minHr = 999, maxHr = 0;
             unsigned octaveEvents = 0; uint32_t octaveCorrections = 0; };

float gauss(float x, float s) { return expf(-0.5f * x * x / (s * s)); }

// hr0 -> hr1 linear ramp between rampStart..rampEnd (s). dropAlternate: every
// second beat after t=20 s is missing (flat). lostAt: PPG goes flat from then.
Out run(bool dropAlternate, float hr0, float hr1, float rampStart, float rampEnd,
        float lostAt = 1e9f, bool giveReference = true) {
    Processor p; srand(1);
    std::vector<float> beats, amp;
    float t = 0.5f; int k = 0;
    auto hrAt = [&](float s) { return s < rampStart ? hr0 : (s > rampEnd ? hr1 :
        hr0 + (hr1 - hr0) * (s - rampStart) / (rampEnd - rampStart)); };
    while (t < 80) { beats.push_back(t); amp.push_back(dropAlternate && t > 20 && (k & 1) ? 0.0f : 1.0f);
                     t += 60.0f / hrAt(t); ++k; }
    Out o; double err = 0; int n = 0;
    const uint32_t base = 1000000;
    for (int i = 0; i < 8000; ++i) {
        const float ts = i * 0.01f; const uint32_t us = base + i * 10000u;
        const bool high = ts >= 20.0f;
        const float ax = 0.3f * sinf(2 * 3.14159f * 1.7f * ts), ay = 0.15f * sinf(2 * 3.14159f * 1.7f * ts + 1);
        const float az = 1.0f + 0.09f * cosf(2 * 3.14159f * 1.7f * ts);
        float raw = 50000.0f + 200.0f * (ax + 0.5f * ay);
        if (ts < lostAt) for (size_t b = 0; b < beats.size(); ++b) {
            const float d = ts - beats[b]; if (fabsf(d) < 0.3f) raw -= amp[b] * 60.0f * gauss(d, 0.035f); }
        raw += (rand() % 100 - 50) * 0.02f;
        if (!high && ts > 15.0f && giveReference) p.noteTrustedReference(60000.0f / hr0, true, us);
        p.setActive(high, true, us);
        p.beginBatch(us, 1); p.pushImu(us, ax, ay, az, true); p.pushPpg(raw); p.poll(us + 1);
        BeatEvent e; while (p.popEvent(e)) if (e.code == BeatCode::ACCEPT_OCTAVE) ++o.octaveEvents;
        if (high && i % 100 == 0 && ts >= 26.0f) {
            OutputSource s; const float hr = p.selectHr(NAN, true, us, &s);
            if (s == OutputSource::HIGH_MOTION) ++o.fresh;
            else if (s == OutputSource::HIGH_MOTION_STALE) ++o.stale; else ++o.invalid;
            if (isfinite(hr)) { err += fabsf(hr - hrAt(ts)); o.minHr = fminf(o.minHr, hr); o.maxHr = fmaxf(o.maxHr, hr); }
            ++n;
        }
    }
    o.meanAbsErr = n ? err / n : 0;
    o.octaveCorrections = p.read(base + 8000u * 10000u).octaveCorrections;
    return o;
}
}

void test_clean_beats_unchanged() {
    const Out o = run(false, 100, 100, 0, 0);
    TEST_ASSERT_TRUE(o.fresh >= 50);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f, o.minHr);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f, o.maxHr);
}
void test_missed_beats_are_not_half_rate() {           // changes 2 + 4
    const Out o = run(true, 100, 100, 0, 0);
    TEST_ASSERT_TRUE_MESSAGE(o.fresh >= 50, "must publish fresh HIGH estimates");
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 100.0f, o.minHr);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 100.0f, o.maxHr);
    TEST_ASSERT_TRUE(o.octaveEvents > 10);
}
void test_without_reference_nothing_is_divided() {     // no fabricated beats
    const Out o = run(true, 100, 100, 0, 0, 1e9f, false);
    TEST_ASSERT_EQUAL_UINT32(0, o.octaveCorrections);
}
void test_held_value_expires() {                       // change 1
    const Out o = run(false, 100, 100, 0, 0, 30.0f);
    TEST_ASSERT_TRUE_MESSAGE(o.stale <= 4, "held value must expire after ~3 s");
    TEST_ASSERT_TRUE(o.invalid >= 40);
}
void test_hold_forgotten_after_leaving_high() {        // change 1
    Processor p; const uint32_t us = 5000000;
    p.setActive(true, true, us);
    OutputSource s; p.selectHr(NAN, false, us, &s);     // leaves HIGH: clears hold
    const float hr = p.selectHr(NAN, true, us + 1000000, &s);
    TEST_ASSERT_FALSE(isfinite(hr));
    TEST_ASSERT_EQUAL((int)OutputSource::INVALID, (int)s);
}
void test_hr_ramp_followed() {                         // change 3
    const Out o = run(false, 88, 123, 30, 42);
    TEST_ASSERT_TRUE(o.meanAbsErr < 2.5f);
    TEST_ASSERT_TRUE(o.maxHr > 118.0f);
}
void setUp() {}
void tearDown() {}
int main() {
    UNITY_BEGIN();
    RUN_TEST(test_clean_beats_unchanged);
    RUN_TEST(test_missed_beats_are_not_half_rate);
    RUN_TEST(test_without_reference_nothing_is_divided);
    RUN_TEST(test_held_value_expires);
    RUN_TEST(test_hold_forgotten_after_leaving_high);
    RUN_TEST(test_hr_ramp_followed);
    return UNITY_END();
}
