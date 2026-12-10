"""Pure arithmetic checks for shoulder-pan recentering; no hardware access."""

from pathlib import Path
import runpy

SCRIPT = Path(__file__).parents[3] / "scripts" / "recenter_shoulder_pan.py"


def test_circular_delta_takes_shortest_12bit_path():
    module = runpy.run_path(str(SCRIPT))
    delta = module["circular_delta"]
    assert delta(1000, 2048) == 1048
    assert delta(4000, 100) == 196
    assert delta(100, 4000) == -196


def test_proposed_offset_maps_present_to_half_turn():
    module = runpy.run_path(str(SCRIPT))
    propose = module["proposed_offset"]
    # Feetech's present = actual - offset; increasing offset lowers reported raw.
    old_offset, present_raw, sign = 156, 1046, -1
    assert propose(old_offset, present_raw, sign) == -846
    assert module["signed_offset"](5000) == 904
    assert module["signed_offset"](-5000) == -904
