Jetson competition-field captures, downloaded on 2026-10-10.

These are corrected 640x480 calibration views. They are recognition fixtures,
not new height or mechanical-coordinate calibration data.

- 092834, 092854, 092918: dark black block presence. Do not treat the selected
  outer cylinder outline as a manually verified top-centre ground truth.
- 093118: reflected black cap, visible top centre approximately (344,182).
- 093915, 094007: ground rings/digits and claw shadow, no black block.
- 094941: red block and white floor hexagon, no black block.
- 093432, 093749, 093229: blue, yellow, cyan colour regressions.
- colors.json: the saved HSV configuration used to reproduce recognition.

The black hue floor in that saved configuration is deliberately retained in
the fixture to test compatibility. Hue is not a reliable black/grey boundary.
