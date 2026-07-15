# Conveyor Belt Sorter (Simulation)

A simulated warehouse sortation pipeline built with OpenCV: a webcam-driven
"photo-eye" sensor detects a package arrival, a barcode is decoded, the
package is routed to a bin, and — after a physically-computed travel delay —
an air-jet fires to eject it.

```
Arrival Sensor -> Camera Trigger -> Barcode Read -> Package Tracking
-> Sorting Switch -> Air-Jet Actuator -> Bin
```

This models the pattern found in real conveyor sortation lines: a photo-eye
trips a camera decode event, and downstream actuation happens on a timer
based on belt speed and distance, not immediately.

## How it works

- **Simulated photo-eye** — instead of a physical light beam, a narrow
  vertical region of interest (ROI) is watched for frame-to-frame motion via
  grayscale differencing. A spike in average pixel difference inside that
  strip counts as "beam broken."
- **Debounce** — once triggered, the sensor disarms until it sees several
  consecutive clear frames, so one package can't fire multiple detections
  as it passes through.
- **Barcode decode** — [`pyzbar`](https://github.com/NaturalHistoryMuseum/pyzbar)
  reads any barcode/QR code visible in the frame. Unreadable codes fall
  through to a reject bin instead of crashing the pipeline.
- **Timed ejection queue** — each detected package is timestamped and queued
  FIFO; its "eject" time is `distance_to_bin / belt_speed` seconds later,
  matching how long it would actually take to reach the diverter on a real
  belt.
- **Hardware stubs** — `set_sorting_switch()` and `fire_air_jet()` just print
  to the console. Swap these for real GPIO/PLC calls to drive an actual line.

## Requirements

```
pip install -r requirements.txt
```

Needs a working webcam. On Windows, camera indices `0-4` are probed
automatically via the DirectShow backend.

## Run it

```
python conveyor_sorter.py
```

Point a barcode or QR code at the camera and move it through the highlighted
ROI strip. Press `q` to quit.
