# Fly tricks: one look, never forget

Teach a Petoi Bittle X a trick for each way you touch it (tilt it, turn it, rock it), **one
example each**, felt by the robot's own IMU (no extra hardware). The same works with hand
gestures over the double IR sensor (`--sense ir`). A mushroom body wired from FlyWire learns every gesture in a single exposure,
with no backprop, and keeps all the old tricks. A standard MLP, trained by backprop the way a
device would learn (on the new example, nothing stored), learns alongside it and forgets.

## How the fly brain does it

| Fly | Here |
|---|---|
| Antennal-lobe glomeruli (55, right hemisphere, FlyWire v783) | 48 gesture features. Touch: yaw, pitch and roll, each split into a positive and a negative channel (like ON and OFF cells), in 8 time bins. IR: left/right proximity and rise rate in 12 time bins. Glomeruli read by most Kenyon cells get the most informative features, as flies over-represent important odours |
| 139 uniglomerular projection neurons -> 2372 Kenyon cells, 139,260 synapses | PN->KC drive = FlyWire synapse counts (`mb_pack.npz`, 36 KB, built by `build_pack.py`) |
| APL, one inhibitory neuron for all KCs (45k synapses onto KCs) | Only the top 5 % of KCs stay on |
| Dopamine teaches one MBON compartment | One MBON per trick; teaching adds the active KC pattern to that trick's weights: 119 additions, nothing else changes |

## Results: touch (`uv run python -m fly_tricks.benchmark --sense touch`)

Seven touches (tilt left/right, nose down/up, turn left/right, rock), 20 simulated people with
their own strength and speed, IMU at 5-18 Hz, 7 tricks taught one after another, tested on 20
fresh touches per trick. Chance = 14 %.

| Model | 1 example per trick | 3 examples | Trick 1, after all 7 taught | Compute to learn 7 tricks | Stores raw data? |
|---|---|---|---|---|---|
| **Fly mushroom body (FlyWire)** | **89 %** | **94 %** | **99 %** | **833 additions** | no |
| MLP, learns on device (backprop) | 15 % | 14 % | 0 % | 14,000,000 multiply-adds | no |
| MLP, stores everything and retrains | 89 % | 92 % | 97 % | 57,000,000 multiply-adds | yes |
| 1-nearest-neighbour | 90 % | 97 % | 88 % | 0 | yes |
| Mushroom body, shuffled PN->KC | 89 % | 94 % | 99 % | 833 | no |
| Mushroom body, random dense projection | 89 % | 95 % | 98 % | 833 (131k MACs to recall) | no |
| Mushroom body without APL | 89 % | 94 % | 94 % | 16,604 | no |

## Results: IR hand gestures (`--sense ir`)

20 simulated people (each with their own speed and depth style), 7 tricks taught one after
another, tested on 20 fresh gestures per trick. Chance = 14 %.

| Model | 1 example per trick | 3 examples | Trick 1, after all 7 taught | Compute to learn 7 tricks | Stores raw data? |
|---|---|---|---|---|---|
| **Fly mushroom body (FlyWire)** | **80 %** | **91 %** | **77 %** | **833 additions** | no |
| MLP, learns on device (backprop) | 24 % | 22 % | 0 % | 14,000,000 multiply-adds | no |
| MLP, stores everything and retrains | 84 % | 94 % | 82 % | 57,000,000 multiply-adds | yes |
| 1-nearest-neighbour | 82 % | 93 % | 79 % | 0 | yes |
| *Controls (rule 1)* | | | | | |
| Mushroom body, shuffled PN->KC | 82 % | 92 % | 79 % | 833 | no |
| Mushroom body, random dense projection | 85 % | 94 % | 82 % | 833 (131k MACs to recall) | no |
| Mushroom body without APL | 85 % | 94 % | 82 % | 16,604 | no |

What this shows, honestly:

* **Better than backprop on the device.** Learning the way a robot must (one new example at a
  time, nothing stored), backprop forgets every earlier trick (0 % on trick 1). The fly circuit
  keeps them, with about 17,000x less learning compute than that MLP.
* **As good as standard deep learning** with all data stored, within a few points, at
  1/68,000 of its learning compute and without keeping any examples.
* **The fly's architecture matters, the exact synapses don't (here).** Shuffling which
  glomeruli each Kenyon cell reads keeps accuracy. This matches the biology: PN->KC wiring is
  close to random, and the mushroom body works *because* it is a sparse random expansion. Our
  sensor features are not odours, so the connectome's odour biases cannot help. Removing APL
  costs 20x more learning work (dense codes) for no accuracy gain on this small set.

## Run it

```bash
uv sync
uv run python -m fly_tricks.build_pack        # once, after `uv run flybrain-data download`
uv run fly-tricks --mock --open               # simulator: buttons make a simulated person
uv run fly-tricks --port /dev/cu.usbmodem1101 --open
uv run flybrain-bittle ble-run -- uv run fly-tricks --ble
uv run fly-tricks --sense ir --port ...       # hand gestures, needs the IR sensor on 39/36
```

Don't touch the robot for the first 2 s (calibration). Touch gently: tilt 15-25 deg, lift or
press the nose 10-20 deg, turn it 30-45 deg on the floor and back, or rock it side to side.

Dashboard: **Teach** a trick, then do the gesture once. **Play**: gestures make the dog do the
trick the fly brain recognises. **Quiz**: the page names a trick, you do its gesture, both
models answer, live accuracy table. Tricks are postures and arm moves only (sit, hi, stretch,
butt up, pee, pick up, head wag); nothing walks.

IR gestures that work well: swipe left-to-right, swipe right-to-left, single tap, double tap,
hold, poke left, poke right (5-12 cm from the sensor).

## Video script (3 minutes)

1. (20 s) The claim: a fly learns a smell in one try and never forgets. We put its mushroom
   body, wired from FlyWire, in a robot dog.
2. (60 s) Teach 4-7 tricks on the robot, one touch each. Point at the "Learned" line:
   fly 0.2 ms vs MLP 10 ms.
3. (45 s) Quiz mode: 10 gestures. Show the live table: fly remembers old tricks, the on-device
   MLP only knows the last one.
4. (45 s) The benchmark table above: baselines, compute, and the controls (shuffled wiring ties:
   the architecture is what matters).
5. (10 s) It runs on the robot's link at 30 Hz; recall is ~11k additions, small enough for the
   ESP32.

## Files

`touch.py` touch simulator and encoder, `gestures.py` IR gesture simulator and encoder, `mb.py` mushroom body, `baselines.py` MLP and
nearest neighbour, `benchmark.py` the table above, `build_pack.py` FlyWire extraction,
`cli.py` the robot demo. Data: FlyWire FAFB v783 (Dorkenwald et al. 2024; Schlegel et al.
2024), CC BY 4.0.
