"""Hard boundary for the simulated pilot and CPU test adapter."""
import os
from pathlib import Path


def isolated():
    if (not Path('/.dockerenv').is_file() or set(os.listdir('/sys/class/net')) != {'lo'}
            or os.environ.get('ROS_DOMAIN_ID') != '95' or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or any(Path('/dev').glob('ttyACM*')) or any(Path('/dev').glob('ttyUSB*'))
            or any(Path('/dev').glob('video*')) or Path('/dev/bus/usb').exists()
            or Path('/var/run/docker.sock').exists()):
        raise SystemExit('SITL requires Docker --network none, no hardware and ROS domain 95')
