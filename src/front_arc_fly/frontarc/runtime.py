"""Keep the system ROS CLI separate from the FrontArc interpreter."""
import os
from pathlib import Path
import sys


def require_conda():
    prefix = Path(sys.prefix).resolve()
    active = os.environ.get('CONDA_PREFIX')
    if (sys.version_info[:2] != (3, 10) or sys.implementation.name != 'cpython'
            or not active or Path(active).resolve() != prefix or prefix.name != 'frontarc'
            or not (prefix / 'conda-meta/history').is_file()):
        raise SystemExit(f'FrontArc requires conda activate frontarc (Python 3.10). Got {sys.executable}')
