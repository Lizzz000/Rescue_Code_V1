# Local OC-SORT changes

The upstream MIT license remains in `LICENSE`.

2026-12-25

- Extract duplicated BYTE / unmatched-observation `execLapjv` rematching in
  `OCSort.cpp` into a local `lapMatch()` helper, keep `last_observation.sum()`
  in `float`, and replace bitwise `|` with logical `||` on track emission.

2026-12-18

- Move pairwise IoU and normalized GIoU into `Overlap.cpp`. Precompute areas
  and write scores in column order with O(N + M) auxiliary space. A pair with
  a zero-area or inverted box now scores zero. Assignment and motion costs
  remain in `Association.cpp`.

2026-12-03:

- Read the active detection rows through an Eigen reference so the adapter can
  reuse per-class storage as frame counts change.
- Classify confidence directly from the input matrix and skip weak rows when
  BYTE association is disabled. Keep the original thresholds and association
  order, and consume the association result without copying its vectors.

2026-11-18:

- On consecutive matched frames, store the new observation once. Occlusion
  replay still receives the complete history through the returning observation.

2026-11-15:

- Return `OCSortTrack` records with fixed-size float box geometry, integer class,
  float confidence and an independent `uint64_t` identity. Keep the process-wide
  identity counter integer throughout. This fixes duplicate IDs above 2^24 and
  signed IDs at the 32-bit boundary without changing association or box filtering.
- Remove the unused `KalmanBoxTracker::history` buffer. It had no readers and
  caused a second box conversion plus a stored dynamic vector on every prediction.
  KalmanFilter observation history used for occlusion replay is retained.
- Register the core regression tests in the package's `BUILD_TESTING` path and
  the standalone `test/host` CMake project. New regressions cover identity boundaries,
  reordering, class isolation and the production value adapter.

Existing local behavior retained: independent instances share the atomic identity
source, empty frames age tracks, observation history is bounded to the required
velocity/gap window, collapsed predictions are discarded consistently, confidence
threshold equality is accepted, and unique IoU matches skip direction cost work.

## Continuous observations and assignment

- Count the initial detection as the first hit. The Jetson adapter skips the per-class warm-up exception.
- Replay only missing observations during Kalman recovery. The current measurement is applied once by update().
- Use the confidence sentinel for the last observation, including boxes with negative coordinates.
- Own LAPJV buffers with vectors and return both assignments for square and extended matrices.
- In `OCSort.cpp` use `maxCoeff() < iou_threshold` in `lapMatch` so the early
  exit agrees with the inclusive match check, including exact IoU 1.
