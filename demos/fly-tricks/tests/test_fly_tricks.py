"""Smoke tests on the simulator (no robot), plus the core claim of the benchmark."""

import json
import os
import subprocess
import sys

import numpy as np

from fly_tricks.baselines import MLP
from fly_tricks.cli import main
from fly_tricks.flydeck import SPEC
from fly_tricks import gestures, touch
from fly_tricks.mb import MBPack, MushroomBody


def test_spec_is_valid():
    SPEC.validate()
    assert SPEC.argv("mock", {}, 0)[0] == "--mock"


def test_runs_on_the_simulator():
    assert main(["--mock", "--http-port", "0", "--duration", "3"]) == 0
    assert main(["--mock", "--sense", "ir", "--http-port", "0", "--duration", "3"]) == 0


def test_reports_ready_to_flydeck():
    env = dict(os.environ, FLYDECK_STATUS="1")
    out = subprocess.run(
        [sys.executable, "-m", "fly_tricks.cli", "--mock", "--http-port", "0", "--duration", "3"],
        capture_output=True, text=True, env=env, timeout=60, check=True,
    ).stdout
    events = [json.loads(ln[8:])["event"] for ln in out.splitlines() if ln.startswith("FLYDECK ")]
    assert "ready" in events and "running" in out


import pytest


@pytest.mark.parametrize("sense", ["touch", "ir"])
def test_mushroom_body_keeps_old_tricks_online_mlp_forgets(sense):
    S = touch if sense == "touch" else gestures
    Xt, yt = S.dataset(1, seed=11)
    Xq, yq = S.dataset(15, seed=12)
    mb, mlp = MushroomBody(MBPack.load(), sense=sense), MLP(mode="online")
    for x, y in zip(Xt, yt):
        mb.learn(x, int(y))
        mlp.learn(x, int(y))
    first = yq == 0
    acc_mb = np.mean([mb.predict(x)[0] == 0 for x in Xq[first]])
    acc_mlp = np.mean([mlp.predict(x)[0] == 0 for x in Xq[first]])
    assert len(S.GESTURES) == 7 and acc_mb > 0.5 and acc_mlp < 0.2
