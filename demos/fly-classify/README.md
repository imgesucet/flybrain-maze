# fly-classify

A **mushroom-body** circuit learns a colour in **one shot**, then drives the dog: show it a
colour, it picks an action (sit / stand / walk...). The colour comes from the **XIAO ESP32-S3
camera** (real pixels) or synthetic colours (no hardware). One dashboard shows the live colour
feature, the circuit's decision, and the action sent to the robot.

```
camera colour feature  ->  Kenyon cells (sparse random expansion)  ->  APL (keep top ~5%)  ->  MBON (one-shot learned)  ->  skill
```

## Run it

```bash
# no hardware: synthetic colours, auto-taught
uv run fly-classify --mock --open

# real camera, no robot (watch it sense colour on the dashboard)
uv run fly-classify --camera /dev/cu.usbmodem101 --no-robot --open

# real camera + robot: see red -> dog sits
uv run fly-classify --camera /dev/cu.usbmodem101 --port /dev/cu.usbserial-XXXX \
    --i-have-space --map "red:sit,blue:stand" --open

# the benchmark table (fly circuit vs controls vs baselines)
uv run fly-classify --benchmark
```

Dashboard: http://127.0.0.1:8771/. Teach a colour by pointing the camera at it and clicking
**Teach <colour>** (with `--mock` the colours are taught automatically).

## The camera (dedicated camera functionality)

| Piece | Where |
|---|---|
| **Device firmware** (streams a 12-bin hue histogram over USB serial) | [`firmware/xiao-esp32s3/fly_classify_cam`](../../firmware/xiao-esp32s3/fly_classify_cam/fly_classify_cam.ino) |
| **Host reader** (`CameraStream`, parses the `FV,...` lines) | [`flybrain_edge.xiao`](../../packages/flybrain-edge/src/flybrain_edge/xiao/camera.py) |
| **Feature sources** (camera or synthetic) | [`src/fly_classify/features.py`](src/fly_classify/features.py) |

Flash the firmware with arduino-cli:

```bash
arduino-cli core install esp32:esp32
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3:PSRAM=opi -u -p /dev/cu.usbmodem101 \
    firmware/xiao-esp32s3/fly_classify_cam
```

The firmware computes the colour feature **on the device** (no image transport), which is also
what lets it later run on the XIAO mounted on the dog's head with no laptop (Tier A).

## The circuit and the "does the brain matter?" question

`--classifier` selects the model:

* `mushroom` — the fly circuit: sparse random Kenyon-cell expansion + APL winner-take-all +
  one-shot MBON readout.
* `no-apl` — control: same expansion, APL off (dense code). Tests whether the **sparse code**
  matters.
* `prototype`, `nn` — standard baselines (nearest centroid / 1-NN on the raw feature).

**Honest note.** On low-dimensional colour the fly circuit does **not** beat a simple centroid
baseline (`--benchmark` shows it); colour blobs are the easy case for a dumb classifier. The
mushroom body is a model of the **one-shot learning architecture**, and its KC wiring is
biologically *random*, so this demo is **not** the place to show "FlyWire wiring beats shuffled
wiring" — for that, see `fly-pursuit`, whose measured connectome beats rewired/random 4x.

## Model and benchmark

* Model: `flybrain_models.mushroom` (`MushroomBody`, `PrototypeReadout`, `NearestNeighbour`).
* Benchmark: `flybrain_models.mushroom_benchmark` (difficulty x shots x classifier).
