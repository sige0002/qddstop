# Contributing

A compact failing case is especially useful. Include the smallest shareable URDF, an input JSON file, software versions, expected behavior and the actual trace or fault code. Remove credentials, serial numbers, private paths and identifying footage. Provide only models and data you can redistribute.

```sh
python -m pip install -e '.[test,audit]'
ruff format --check src tools tests
ruff check src tools tests
python -m pytest
python tools/crosscheck_mujoco.py
python tools/benchmark.py
```

When changing the controller, include a deterministic regression and explain any change to the assumed plant, sampling model or meaning of a limit. Verify new failure modes with synthetic data. Never require an energized arm for a test.

To regenerate the downloadable replay and README animation, install Playwright, Chromium and FFmpeg, then run `python tools/preview.py`. The script also checks local playback, point selection and mobile layout without network access.

The project uses the Apache License 2.0. Keep original attribution when adapting upstream material.
