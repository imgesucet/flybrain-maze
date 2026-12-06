# Submission: a fly brain walks a robot dog to red, and learns tricks without forgetting

## One-line pitch

A 265-neuron circuit from the fruit fly connectome (FlyWire) steers a walking Bittle robot dog
to a red object seen by its camera; scramble the wiring and the dog turns the wrong way.

## Numbers (rule 1: the brain matters; rule 2: vs baselines)

### A. Walk to red: fly pursuit circuit (LC10a -> AOTU019/025 -> DNa02, 265 neurons)

Closed-loop pursuit benchmark of this circuit (kit `pursuit_benchmark.json`, simulated moving
targets, field of view 60 deg). Lower error = better.

| Controller | Mean bearing error | Target within 10 deg |
|---|---|---|
| **Fly connectome** | **9.4 deg** | **79 %** |
| Rewired connectome (shuffled, 5 copies) | 52.6 deg | 24 % |
| Random wiring (3 copies) | 54.0 deg | 19 % |
| Connectome without AOTU019 (lesion) | 25.3 deg | 24 % |
| Proportional steering (hand-designed baseline) | 9.3 deg | 82 % |
| Bang-bang steering (baseline) | 10.3 deg | 77 % |

On our robot (open-loop turn command for red 8 deg to the left, + = toward it):
connectome **+0.71**, rewired **-0.19** (weakly AWAY), random **-1.44** (turns AWAY).

**Measured on the real robot** (Bittle X "D0", XIAO camera, 5 Dec 2026; red card placed in view
at a new spot each time; `uv run python -m fly_pursuit.walk_bench runs/fly-walk-*.csv`):

| Wiring | Time logged | Card placements | Turn decisions toward the red (red > 4 deg off centre) |
|---|---|---|---|
| **Fly connectome** | 231 s | 10 (reached 9, median 3.3 s) | **1137 / 1138 (100 %)** |
| Random wiring | 117 s | 8 | **0 / 280 (0 %)** |
| Rewired (shuffled) connectome | 107 s | 2 | **0 / 475 (0 %)** |

Same robot, camera, gaits and thresholds; only the 265-neuron wiring differs. "Reached" is not
compared across wirings: in the random and rewired runs the card was often put down close
enough to count as reached at once, so steering was not needed.

Honest reading: the real wiring is what makes it work (shuffled/random wiring fails by 5x).
It matches, not beats, a hand-tuned proportional controller, with the same one fitted number,
and every neuron in it is a real fly neuron you can lesion (remove AOTU019 -> 2.7x worse).

### B. Fly tricks: mushroom body (FlyWire, 2372 Kenyon cells) learns in one shot, never forgets

7 tricks taught one after another, 20 simulated people, chance 14 %.

| Model | 1 example/trick | Trick 1 after all 7 taught | Learning compute |
|---|---|---|---|
| **Fly mushroom body** | **89 %** | **99 %** | **833 additions** |
| MLP learning on the device (backprop) | 15 % | **0 %** (forgot) | 14,000,000 MACs |
| MLP storing all data, retraining | 89 % | 97 % | 57,000,000 MACs |
| Mushroom body, shuffled wiring | 89 % | 99 % | 833 |

Beats on-device backprop (no forgetting) at ~17,000x less compute. Here the architecture
(sparse expansion + APL + one-shot plasticity) matters; shuffled PN->KC wiring ties, as in the
real fly, whose PN->KC wiring is close to random.

## Video script (about 2.5 minutes)

1. **(15 s) Hook.** "This dog has no neural network training. Its steering is 265 neurons
   copied from a fruit fly's brain."
2. **(45 s) The dog walks to red.** Show the red card left, right, far: it turns, trots, sits
   when it arrives. Hide the card: it waves and sits. Show the terminal line
   `bearing ... turn ... -> walk_L`.
3. **(30 s) Rule 1 live.** Same run with `--controller random`: the dog turns away from the red.
   Then `--controller rewired`: it drifts away. Say the numbers: "shuffled wiring: 5x worse".
4. **(30 s) Table A on screen.** "It matches a hand-designed controller, and every part is a real
   neuron: remove AOTU019 and it gets 2.7x worse."
5. **(25 s) Table B on screen.** "Its mushroom body learns tricks in one shot; backprop on the
   device forgets the first trick (0 %), the fly keeps it (99 %), at 17,000x less compute."
6. **(5 s) Close.** "Fly brain, tiny machine, runs on the robot."

## Commands for the takes

```bash
# take 2: real fly wiring
uv run flybrain-bittle ble-run -- uv run python -m fly_pursuit.walk --ble BittleD0_BLE --flycam-port /dev/cu.usbmodem2101 --axis x --max-s 600
# take 3: shuffled / random wiring
uv run flybrain-bittle ble-run -- uv run python -m fly_pursuit.walk --ble BittleD0_BLE --flycam-port /dev/cu.usbmodem2101 --axis x --controller random
uv run flybrain-bittle ble-run -- uv run python -m fly_pursuit.walk --ble BittleD0_BLE --flycam-port /dev/cu.usbmodem2101 --axis x --controller rewired
```

Code: https://github.com/imgesucet/flybrain-maze (branch `fly-walk-and-tricks`).
Data: FlyWire FAFB v783 (Dorkenwald et al. 2024; Schlegel et al. 2024), CC BY 4.0.
