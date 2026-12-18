# Policy artifact

`policy.onnx` matches the export from:
`/home/jayesh/Projects/spider_bot_training/logs/rsl_rl/big_bertha_v2/2026-11-22_13-11-38_wider_smoother_fresh_v2/exported/policy.onnx`

SHA-256: `5c75b2126f24f3584a9601f0d289de4f3c4604b78a41f9e692f6efbf4f79350f`.

Verified: ONNX checker passes; float32 `obs` [1, 56] -> `actions` [1, 12].
Observation mean subtraction and scaling are embedded in the graph; do not
normalize inputs again. CPU inference on a zero input returns finite actions
(this is a smoke check, not a locomotion validation).

Saved run parameters specify action scale 0.42, physics dt 0.002 seconds,
and decimation 10: inference at 50 Hz. Exact checkpoint identity, joint/body
order, and remaining deployment settings still need verification.
