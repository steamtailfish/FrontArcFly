"""Test entry point for the installed planner. Never installed by colcon."""
import os
from pathlib import Path
import sys

import numpy as np
import onnxruntime as ort
from ament_index_python.packages import get_package_prefix


class CpuEngine:
    backend = 'ONNX Runtime CPU'

    def __init__(self, _path, reference):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.model = ort.InferenceSession(str(reference.with_name('frontarc.onnx')), options,
                                          providers=['CPUExecutionProvider'])
        with np.load(reference) as ref:
            outputs = self(ref['depth'], ref['obs'])
            for key, value in zip(('endstate', 'score'), outputs):
                np.testing.assert_allclose(value, ref[key], atol=1e-5, rtol=1e-4, equal_nan=False)

    def __call__(self, depth, obs):
        return self.model.run(['endstate', 'score'], {'depth': depth, 'obs': obs})

    def close(self):
        self.model = None


if __name__ == '__main__':
    if (not Path('/.dockerenv').exists() or os.listdir('/sys/class/net') != ['lo']
            or os.environ.get('ROS_DOMAIN_ID') != '93'):
        raise SystemExit('CPU preview requires an isolated Docker container on domain 93')
    sys.path.insert(0, str(Path(get_package_prefix('front_arc_fly')) / 'lib/front_arc_fly'))
    from frontarc.runtime import require_conda
    require_conda()
    import frontarc_node
    frontarc_node.Engine = CpuEngine
    sys.argv.extend(['--ros-args', '-p', 'frontarc:live:=false'])
    frontarc_node.main()
