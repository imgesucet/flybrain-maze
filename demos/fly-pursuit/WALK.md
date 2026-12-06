# Fly walk to red (whole body) + FlyCam

The fly pursuit circuit (265 FlyWire neurons, LC10a -> AOTU019/025 -> DNa02) steers the
**walking** dog toward a red object seen by the XIAO camera (FlyCam firmware: `FV` colour bins +
`POS,x,y,coverage,red_x,red_y,red_coverage`), and the dog walks up to it.

| Camera sees | Dog does |
|---|---|
| no red for 2.5 s | stops, waves "hi", then sits and waits |
| red far to one side (>12 deg) | turns in place (vtL / vtR) |
| red a bit to one side (4-12 deg) | trots forward-left / right (trL / trR) |
| red ahead, small | trots forward (trF) |
| red fills 12 % of the view (or is low in it) | sits ("arrived"); gets up when the red moves away |

The left/right decision is the circuit's own turn command (thresholds = its output for a target
at 4 and 12 deg), so every controller is judged by its own wiring.

## Run

Camera on its USB cable (most reliable), robot over Bluetooth, **always name your robot**:

```bash
uv run flybrain-bittle ble-run -- uv run python -m fly_pursuit.walk \
    --ble BittleD0_BLE --flycam-port /dev/cu.usbmodem2101 --axis x --max-s 600
```

Options: `--controller connectome|rewired|random|proportional|bang-bang` (rule 1),
`--slow` (walk instead of trot), `--spin-deg 18` (turn in place less eagerly), `--close 120`
(red per mille = arrived), `--axis y` if the camera is mounted on its side, `--flip` if mirrored.
Ctrl-C stops and rests the dog. If the camera resets, the port is reopened by itself.

Head only (the kit's dashboard, with the same camera):

```bash
uv run flybrain-bittle ble-run -- uv run fly-pursuit --ble BittleD0_BLE --camera flycam \
    --flycam-port /dev/cu.usbmodem2101 --flycam-mount head
```

`--camera flycam` without `--flycam-port` reads the camera over Bluetooth (name `FlyCam`, Nordic
UART); `--mock-robot` drives a simulated dog with the real camera.

## Rule 1 at a glance

Open-loop turn command for a red target 8 deg to the left (rad/s, + = toward it):
connectome +0.71, rewired -0.19 (weakly AWAY), random -1.44 (turns AWAY from the red).

Also on this branch: `demos/fly-tricks` (mushroom body learns one-shot tricks and does not
forget, vs a backprop MLP that does) and `experiments/fly_vs_nn.py`.
