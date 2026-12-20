# models

`wtw.bin`: the pretrained gait-conditioned policy from walk-these-ways
(Margolis and Agrawal, "Walk These Ways", CoRL 2022, MIT license, see `WTW-LICENSE`),
checkpoint `gait-conditioned-agility/pretrain-v0`, exported with `tools/export_wtw.py`.
The export equals PyTorch on the original TorchScript files (difference 0.0).
`go1-policy` loads it and runs it with half-float weights (median error 0.04 %).
