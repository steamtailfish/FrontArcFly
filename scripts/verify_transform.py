"""Verify all FrontArc grid transforms against frozen reference vectors."""
from pathlib import Path
import sys
import numpy as np

root = Path(__file__).resolve().parents[1]
package = root / 'src/front_arc_fly'
sys.path.insert(0, str(package))
from frontarc.planner import FrontArcPlanner

planner = FrontArcPlanner(package / 'models/lattice.npz', 1., 0.)
with np.load(root / 'tests/frontarc_transforms.npz') as ref:
    for i, state in enumerate(ref['states']):
        obs = planner.observation(*state.reshape(3, 3))
        np.testing.assert_allclose(obs[0], ref['obs'][i], atol=2e-6)
        scores = np.ones(15)
        scores[i] = 0
        end = planner.decode(ref['predictions'].T, scores)
        np.testing.assert_allclose(end.ravel(), ref['end'][i], atol=2e-6)
print('FrontArc lattice and state transforms: 15/15 PASS')
