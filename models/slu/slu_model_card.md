# SLU Model Card — Spoken Language Understanding

## Summary

The Spoken Language Understanding (SLU) model performs on-device intent classification from spoken user responses.

It receives audio features extracted from the same utterance captured by the continuously running Keyword Spotting (KWS) subsystem. It classifies the utterance into one of eight intent categories and passes the predicted intent to the system's control logic.

The model runs locally on the ESP32-S3 using TensorFlow Lite Micro.

---

## Architecture

Model type: 2D Convolutional Neural Network (CNN)

Input representation: Mel Filterbank Energy (MFE) features

Input shape: 49 × 40

Output classes: 8

Output activation: Softmax

Quantization: int8 post-training quantization

---

| Layer | Configuration |
|-----------|-------|
| Input | 49 × 40 × 1 |
| Conv2D | 32 filters, 3 × 3, ReLU |
| MaxPooling2D | 2 x 2 |
| Conv2D | 64 filters, 3 × 3, ReLU |
| MaxPooling2D | 2 x 2 |
| Flatten | Feature vector |
| Dense | 64 units, ReLU |
| Dense | 8 units, Softmax |

---
## Audio Input and Feature Extraction


| Parameter | Value |
|-----------|-------|
| Microphone | INMP441 I²S MEMS |
| Sampling rate | 16 kHz | 
| Sample format | 16-bit mono | 
| Frame length | 30 ms (480 samples) | 
| Frame stride | 10 ms (160 samples) | 
| FFT length | 512 | 
| Mel filterbanks | 40 | 
| Raw feature frames | 98 | 
| Model input | 49 × 40 | 

Adjacent feature frames are averaged to reduce the temporal dimension from 98 to 49 frames.

---

## Intent Classes

| Class | Example Triggers | System Action |
|-------|-----------------|---------------|
| confirm_taken | "yes", "I took it", "good" | Enter sensor verification |
| deny_taken | "no", "I didn't", "forgot" | Reschedule alarm |
| remind_later | "snooze", "remind me in 30 min" | Postpone by extracted delay |
| ask_med_details | "which medicine do I take?" | Read registry via TTS |
| ask_schedule | "when is my next dose?" | Display next dose time |
| ask_time | "what time is it?" | RTC lookup + TTS |
| notify_sos | "help", "I need a doctor" | Bypass sensors, trigger alert |
| irrelevant | out-of-scope queries | Confidence below threshold, do nothing |

**Note on irrelevant class:** This class only handles utterances 
that passed KWS but were too ambiguous to classify into a meaningful 
intent. Truly irrelevant speech never reaches SLU — it is filtered 
upstream by KWS. The irrelevant class is a confidence threshold 
mechanism, not a catch-all.

---

## Performance

| Metric | Value |
|--------|-------|
| Accuracy | 94.1% |
| Inference latency | ~70ms @ 240MHz |
| Flash (program storage) | ~1.1MB |
| SRAM (global variables) | ~200KB |

---

## Training Data

- ~180-190 samples per class
- ~1,440-1,520 total samples across 8 classes
- Same augmentation pipeline as KWS
- Split: 80% train / 10% validation / 10% test
- Single speaker, English only — primary limitation

---

## Known Limitations

Single language and accent. Performance on regional accents, 
non-native pronunciations, and non-English inputs is untested. 
The tokenizer vocabulary was built from a single speaker's 
recordings and may not generalise to different speech patterns.

Full details: [LIMITATIONS_AND_FUTURE_WORK](../../LIMITATIONS_AND_FUTURE_WORK.md)
