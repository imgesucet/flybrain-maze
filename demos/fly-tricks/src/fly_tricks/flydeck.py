"""How fly-tricks appears in Flydeck: a card, a settings form, and how to start it."""

from flybrain_demo_api import DemoSpec, Option

SPEC = DemoSpec(
    id="fly-tricks",
    title="Fly tricks",
    summary="Teach the dog a trick per touch (tilt, turn, rock), one example each. A FlyWire "
    "mushroom body learns in one shot and never forgets; a backprop MLP learns alongside it.",
    module="fly_tricks.cli",
    needs=("Bittle X (IMU built in); IR sense needs the double IR sensor on 39/36",),
    moves_robot=True,
    supports_mock=True,
    options=(
        Option("sense", "choice", "touch", choices=("touch", "ir"), label="Sense",
               help="touch: the robot's own IMU; ir: double IR sensor"),
        Option("variant", "choice", "connectome",
               choices=("connectome", "shuffled", "random_dense", "no_apl"),
               label="Mushroom-body wiring", help="connectome = FlyWire; others are controls"),
        Option("no_act", "bool", False, label="Observe only",
               help="recognise gestures but never move the robot"),
    ),
    guide="README.md",
    legs_move=lambda options: False,  # postures and arm only; nothing walks
    http_port=8791,
)
