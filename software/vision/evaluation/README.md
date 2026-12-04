# Saved training and evaluation evidence

These are existing November 2026 results, not a new training run. `../comparison.json` contains the benchmark protocol and greenhouse/close-up/other-crop comparisons. `../test_metrics.json` is preserved as originally saved; use the run-specific files below when identifying a checkpoint.

| Original run folder | Purpose | Shared checkpoint |
| --- | --- | --- |
| pcr-run | Initial 10-epoch, 320 px frozen-layer baseline | Intermediate base, not bundled |
| pcr-photo-run | Greenhouse refinement, 18 epochs, 416 px | ../cilantro.pt |
| pcr-mixed-run | Greenhouse plus isolated leaf photos, 10 epochs, 320 px | ../cilantro-photo.pt |

The confusing original run names are preserved for traceability. Final checkpoint/run associations were verified by SHA-256 equality. Each run includes its original results.csv, test_metrics.json, and args.yaml. Absolute original-project paths in YAML were replaced with `<original-project>/`; the remaining settings are unchanged. The YAML is historical evidence, not a directly runnable dataset configuration.

The field checkpoint's saved greenhouse test mAP50 is about 0.795. It also flagged 17 of 20 sampled carrot/arugula images. The photo checkpoint detected all eight held-out isolated cilantro leaves at IoU >= 0.5, but this tiny white-background test does not establish reliable outdoor species identification. See the vision README for attribution, training commands, split definitions and limitations.

`compare_photos.py` is the original comparison script with dataset/output paths exposed as arguments:

```sh
python software/vision/evaluation/compare_photos.py software/vision/cilantro-photo.pt --mixed software/vision/data/mixed --other-crops /path/to/extracted/other-crops --size 320
```

The other-crop directory must contain the same 10 carrot and 10 arugula images described in comparison.json to match that historical benchmark. Add `--field --field-data software/vision/data/yolo/data.yaml` for the greenhouse test. Training's train.py also evaluates on the prepared test split. No confusion matrices or plots were saved by these runs (`plots=False`); none are fabricated here. Repeat training may vary across environments.
