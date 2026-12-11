# HIGH-motion changes

Scope: only the HIGH-motion path. LOW/MODERATE LMS, RMSSD, PDR, P1 and all other code are unchanged.
Code touched: `lib/HighMotionProcessor/*` (the changes) + the reference feed / HR-IBI output selection in `src/main.cpp`.

## 1. Held value expires (`selectHr`, `selectIbi`)
* A held HIGH value is shown for at most `Config::holdExpiryUs` (3 s) after the last fresh beat, then the output is INVALID.
* The held value is cleared when motion leaves HIGH.

## 2. Missed-beat (half-rate) guard (`Processor::candidate`, `octaveNormalize`, `seedRhythm`, `noteTrustedReference`)
* `main.cpp` passes the last validated LMS interval (outside HIGH only) via `noteTrustedReference()`.
* When HIGH starts, the rhythm history is seeded from it (if < 20 s old). While HIGH, the reference follows accepted beats.
* A measured spacing ~2x (1.7-2.3) or ~3x (2.55-3.45) the reference is divided by 2 / 3. Display HR/IBI only - never RMSSD.
* No reference (e.g. HIGH from the start) = nothing is divided.

## 3. Faster HR catch-up (end of `candidate`)
* Step/gain depends on how many consecutive intervals agree (within 10%):
  isolated 5 bpm x 0.28; 2 agree 8 x 0.45; 3+ agree 12 x 0.60 (`Config::hr*`).

## 4. Plausibility gate (`candidate`)
* An interval outside +/-30% of the median of recent intervals (`minIbiRatio/maxIbiRatio` = 0.70/1.30) is held back
  until `cadenceConfirmIntervals` (3) consecutive intervals agree. After a confirmed change the history restarts at the new
  cadence (and stays gated).

## Tests (host, no hardware)
`test/test_high_motion_robustness` (new, 6 tests, synthetic PPG + motion). Note: `test_high_motion_selection` has one
pre-existing failure (`test_invalid_high_motion_does_not_publish_stale_value`) that also fails on the original code.
