"""Run the theory reference's reader scripts (copied unchanged apart from paths, see README.md) under
pytest. Each script is a pure-maths check that prints its results; it must exit with status 0, and the
key numbers quoted in the theory reference are checked in its output."""
import os
import re
import subprocess
import sys
import tempfile

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = {
    "s06/dw_pushrod.py": [r"rank Phi_q = 26\s+DOF = n - rank = 1"],
    "s06/newton_ref.py": [r"max \|Newton - closed form\| over z_LBJ = -40..\+30 mm: \d\.\d+e-1[2-6] mm",
                          r"Haug 4.3.1 no solution\s+status NO_SOLUTION"],
    "s06/pitfalls.py": [r"D = \[ *-3\.403 +485\.194 +139\.338\]"],
    "s06/blundell_cs5_formB.py": [r"toe change about \+z \(deg\): -1\.8021"],
    "s06/fold_arclength.py": [],
    "blun2/static_geom.py": [r"steer 1\.80208942677"],
    "blun2/vel.py": [r"VP \[166\.46835 108\.85915\]"],
    "blun2/acc.py": [],
    "blun2/chk.py": [],
    "ober2/mms_demo.py": [r"h=5: max \|q-qhat\| = \d\.\d+e-1[3-5] mm"],
}


@pytest.mark.parametrize("script", sorted(SCRIPTS))
def test_reader_script(script, tmp_path):
    path = os.path.join(HERE, "readers", script)
    env = dict(os.environ, SUSPKIN_TMP=str(tmp_path), PYTHONDONTWRITEBYTECODE="1")
    out = subprocess.run([sys.executable, os.path.basename(path)], cwd=os.path.dirname(path), env=env,
                         capture_output=True, text=True, timeout=300, encoding="utf-8")
    assert out.returncode == 0, out.stderr[-2000:]
    for pattern in SCRIPTS[script]:
        assert re.search(pattern, out.stdout), f"{pattern!r} not in output of {script}"
