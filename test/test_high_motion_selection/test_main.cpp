#include <unity.h>
#include <math.h>
#include <string.h>   // [HM-FLOOR] strcmp
#include <HighMotionProcessor.h>

using highmotion::OutputSource;
using highmotion::OutputSelection;

void test_low_and_moderate_keep_lms_values() {
    const OutputSelection low = highmotion::selectOutputValue(
        72.0f, 150.0f, true, false, 45.0f, 200.0f);
    const OutputSelection moderate = highmotion::selectOutputValue(
        810.0f, 420.0f, true, false, 300.0f, 2000.0f);
    TEST_ASSERT_EQUAL_FLOAT(72.0f, low.value);
    TEST_ASSERT_EQUAL((int)OutputSource::LMS, (int)low.source);
    TEST_ASSERT_EQUAL_FLOAT(810.0f, moderate.value);
    TEST_ASSERT_EQUAL((int)OutputSource::LMS, (int)moderate.source);
}

void test_high_motion_uses_independent_values_despite_disagreement() {
    const OutputSelection hr = highmotion::selectOutputValue(
        70.0f, 150.0f, true, true, 45.0f, 200.0f);
    const OutputSelection ibi = highmotion::selectOutputValue(
        850.0f, 400.0f, true, true, 300.0f, 2000.0f);
    TEST_ASSERT_EQUAL_FLOAT(150.0f, hr.value);
    TEST_ASSERT_EQUAL((int)OutputSource::HIGH_MOTION, (int)hr.source);
    TEST_ASSERT_EQUAL_FLOAT(400.0f, ibi.value);
    TEST_ASSERT_EQUAL((int)OutputSource::HIGH_MOTION, (int)ibi.source);
}

void test_invalid_high_hr_does_not_fall_back_to_lms() {
    const OutputSelection selected = highmotion::selectOutputValue(
        72.0f, NAN, false, true, 45.0f, 200.0f);
    TEST_ASSERT_FALSE(isfinite(selected.value));
    TEST_ASSERT_EQUAL((int)OutputSource::INVALID, (int)selected.source);
}

void test_invalid_high_ibi_is_independent_of_valid_high_hr() {
    const OutputSelection hr = highmotion::selectOutputValue(
        72.0f, 145.0f, true, true, 45.0f, 200.0f);
    const OutputSelection ibi = highmotion::selectOutputValue(
        800.0f, NAN, false, true, 300.0f, 2000.0f);
    TEST_ASSERT_EQUAL_FLOAT(145.0f, hr.value);
    TEST_ASSERT_FALSE(isfinite(ibi.value));
    TEST_ASSERT_EQUAL((int)OutputSource::INVALID, (int)ibi.source);
}

void test_invalid_lms_values_are_reported_unavailable() {
    const OutputSelection selected = highmotion::selectOutputValue(
        NAN, NAN, false, false, 300.0f, 2000.0f);
    TEST_ASSERT_FALSE(isfinite(selected.value));
    TEST_ASSERT_EQUAL((int)OutputSource::INVALID, (int)selected.source);
}

void test_invalid_high_motion_does_not_publish_stale_value() {
    const OutputSelection selected = highmotion::selectHighMotionValue(
        NAN, false, 60.6f, true, 30.0f, 200.0f);

    TEST_ASSERT_FALSE(isfinite(selected.value));

    TEST_ASSERT_EQUAL(
        (int)OutputSource::INVALID,
        (int)selected.source
    );
}

void test_high_motion_is_unavailable_until_it_has_ever_produced_a_value() {
    const OutputSelection selected = highmotion::selectHighMotionValue(
        NAN, false, NAN, false, 30.0f, 200.0f);
    TEST_ASSERT_FALSE(isfinite(selected.value));
    TEST_ASSERT_EQUAL((int)OutputSource::INVALID, (int)selected.source);
}

void test_high_motion_never_selects_the_lms_value() {
    const OutputSelection selected = highmotion::selectHighMotionValue(
        136.1f, true, 60.6f, true, 30.0f, 200.0f);
    TEST_ASSERT_EQUAL_FLOAT(136.1f, selected.value);
    TEST_ASSERT_EQUAL((int)OutputSource::HIGH_MOTION, (int)selected.source);
}

void test_557ms_exercise_interval_is_not_rejected_by_old_rhythm_gate() {
    const float oldTrackedUs = 991000.0f;
    const float firstFastIntervalsUs[] = {557000.0f, 991000.0f, 991000.0f};
    const float firstFastUs = highmotion::trackRecentIbiUs(
        firstFastIntervalsUs, 3, oldTrackedUs, 0.25f);
    TEST_ASSERT_EQUAL_FLOAT(oldTrackedUs, firstFastUs);

    const float confirmedFastIntervalsUs[] = {557000.0f, 557000.0f, 991000.0f};
    const float confirmedFastUs = highmotion::trackRecentIbiUs(
        confirmedFastIntervalsUs, 3, oldTrackedUs, 0.25f);
    TEST_ASSERT_EQUAL_FLOAT(557000.0f, confirmedFastUs);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 107.72f, 60000000.0f / confirmedFastUs);

    const OutputSelection selected = highmotion::selectHighMotionValue(
        60000.0f / (confirmedFastUs / 1000.0f), true, 60.6f, true,
        30.0f, 200.0f);
    TEST_ASSERT_EQUAL_FLOAT(60000.0f / (confirmedFastUs / 1000.0f), selected.value);
    TEST_ASSERT_EQUAL((int)OutputSource::HIGH_MOTION, (int)selected.source);
}

// [HM-FLOOR] decaying pre-motion floor helper
void test_floor_no_decay_first_60s() {
    TEST_ASSERT_EQUAL_FLOAT(100.0f, highmotion::highMotionFloor(100.0f, 30.0f, 60.0f, 2.0f));
}
void test_floor_decays_after_60s() {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 98.0f, highmotion::highMotionFloor(100.0f, 120.0f, 60.0f, 2.0f));
}
void test_floor_invalid_inputs() {
    TEST_ASSERT_FALSE(isfinite(highmotion::highMotionFloor(NAN, 30.0f, 60.0f, 2.0f)));
    TEST_ASSERT_FALSE(isfinite(highmotion::highMotionFloor(30.0f, 30.0f, 60.0f, 2.0f)));
    TEST_ASSERT_FALSE(isfinite(highmotion::highMotionFloor(45.0f, 360.0f, 60.0f, 2.0f)));  // 45 - 10 = 35 < 40
}
void test_floor_source_name() {
    TEST_ASSERT_EQUAL_INT(0, strcmp(highmotion::outputSourceName(OutputSource::HM_FLOOR), "HM_FLOOR"));
}

void setUp() {}
void tearDown() {}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_low_and_moderate_keep_lms_values);
    RUN_TEST(test_high_motion_uses_independent_values_despite_disagreement);
    RUN_TEST(test_invalid_high_hr_does_not_fall_back_to_lms);
    RUN_TEST(test_invalid_high_ibi_is_independent_of_valid_high_hr);
    RUN_TEST(test_invalid_lms_values_are_reported_unavailable);
    RUN_TEST(test_invalid_high_motion_does_not_publish_stale_value);    RUN_TEST(test_high_motion_is_unavailable_until_it_has_ever_produced_a_value);
    RUN_TEST(test_high_motion_never_selects_the_lms_value);
    RUN_TEST(test_557ms_exercise_interval_is_not_rejected_by_old_rhythm_gate);
    RUN_TEST(test_floor_no_decay_first_60s);          // [HM-FLOOR]
    RUN_TEST(test_floor_decays_after_60s);            // [HM-FLOOR]
    RUN_TEST(test_floor_invalid_inputs);              // [HM-FLOOR]
    RUN_TEST(test_floor_source_name);                 // [HM-FLOOR]
    return UNITY_END();
}
