# KWS Model Card — Keyword Spotting

## Summary

Binary classifier that runs continuously on-device to detect 
medicine-related commands in the audio stream. Gates the SLU 
model — SLU only activates on a positive KWS detection.

---

## Architecture

### Model Architecture

The Keyword Spotting (KWS) model uses a 1D Convolutional Neural Network (1D CNN).
It processes extracted audio features through two convolution-and-pooling blocks,
followed by dropout regularization, flattening, and a two-class output layer.

The model distinguishes between background noise and the target keyword.

| Layer | Output Shape | Params |
|-------|-------------|--------|
| Input | (98, 40) | 0 |
| Reshape | (98, 40, 1) | 0 |
| Conv1D (16 filters, kernel size 3, ReLU, same padding) | (98, 16) | 1,936 |
| MaxPooling1D (pool size 2) | (49, 16) | 0 |
| Dropout (0.25) | (49, 16) | 0 |
| Conv1D (32 filters, kernel size 3, ReLU, same padding) | (49, 32) | 1,568 |
| MaxPooling1D (pool size 2) | (25, 32) | 0 |
| Dropout (0.25) | (25, 32) | 0 |
| Flatten | (800) | 0 |
| Dense + Softmax (2 classes) | (2) | 1,602 |
| **Total** | | **5,106** |

**Total parameters:** ~773,000  
**Trained in:** Edge Impulse  
**Quantization:** int8 post-training, <2% accuracy drop vs float32

---

## Input

| Parameter | Value |
|-----------|-------|
| Sampling rate | 16 kHz |
| Frame window | 30ms (480 samples) |
| Frame stride | 10ms (160 samples) |
| Mel filterbanks | 40 |
| Raw feature shape | 98x40 |
| Model input shape | 49x40 (pairs averaged) |
| Quantization | int8 |

---

## Output Classes

The KWS model performs binary classification:

| Class | Description |
|-------|-------------|
| 0 | Noise (no target keyword detected) |
| 1 | Keyword (target trigger phrase detected) |

---

## Performance

| Metric | Value |
|--------|-------|
| Accuracy | 96.4% |
| Inference latency | ~30ms @ 240MHz |
| Flash (program storage) | ~0.7MB |
| SRAM (global variables) | ~130KB |
| Quantization accuracy drop | <2% |

---

## Training Data

- ~2,500 total samples
- 1,500 positive (medicine-related command utterances)
- 1,500 negative (ambient noise, silence, ESC-50, Google Speech Commands)
- Augmentation: additive noise (5dB/10dB SNR), time stretch (0.9x/1.1x), pitch shift (+-1 semitone)
- Split: 80% train / 20% test
- Single speaker — primary limitation

---

## Known Limitations

Performance on unseen speakers has not been formally benchmarked 
but degrades noticeably in informal testing. The model was trained 
on a single speaker's voice. Generalisation to regional accents 
and non-native pronunciations is the core unresolved problem.

Full details: [LIMITATIONS_AND_FUTURE_WORK.md](../../LIMITATIONS_AND_FUTURE_WORK.md)
