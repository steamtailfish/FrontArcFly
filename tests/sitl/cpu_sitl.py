#!/usr/bin/env python3
"""Substitute only the inference engine in the isolated container's launch overlay."""
import sys

from isolation import isolated

isolated()
sys.path[:0] = ['/workspace/install/front_arc_fly/lib/front_arc_fly',
                '/workspace/tests/docker', '/opt/cpu-test']
from frontarc.runtime import require_conda
require_conda()

import frontarc_node
from cpu_node import CpuEngine

frontarc_node.Engine = CpuEngine
frontarc_node.main()
