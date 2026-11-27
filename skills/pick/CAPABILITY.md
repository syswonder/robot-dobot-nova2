# Pick

Use `robonix/skill/pick/pick`, `place`, `home`, `status` and `cancel`. For a pick followed by a place, submit the pick first. Poll its `operation_id` until it is `SUCCEEDED` with `result.holding = CONFIRMED`. Then submit place with a new `request_id` and poll the new operation. An accepted operation only confirms submission.

- `pick` takes `object_description`, `request_id` and `profile_id`. An empty profile selects the configured default. It finishes with a vertical lift and maintains the hold.
- `place` takes `request_id`, `profile_id`, `destination` and `pose_json`. Provide one of `destination` or `pose_json` and pass an empty string for the other. Prefer the exact configured drop-off name when the user provides one.
- `home` takes `request_id` and `pose_name`. An empty pose name selects the default taught home.
- `status` and `cancel` take `operation_id`. An empty ID selects the latest operation.

Use the same request ID when retransmitting identical parameters. Create a new ID for a deliberate new physical operation. Stop the sequence on `FAILED`, `CANCELED` or `OUTCOME_UNKNOWN`.
