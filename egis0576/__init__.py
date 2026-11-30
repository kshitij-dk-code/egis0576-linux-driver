"""Linux userspace driver for the LighTuning / EgisTec EH576 fingerprint sensor.

USB ID 1c7a:0576 -- a 70x57 match-on-host image sensor found in a number of
laptops, unsupported by the in-kernel USB tree and by upstream libfprint.

Quick start::

    python3 -m egis0576 info
    python3 -m egis0576 probe
    python3 -m egis0576 capture -o finger.png
"""

from .device import Sensor, SensorError
from .protocol import IMGHEIGHT, IMGSIZE, IMGWIDTH, PID, VID
from .transport import SensorNotFound, TransportError, UsbTransport

__version__ = "1.0.0"

__all__ = [
    "Sensor",
    "SensorError",
    "UsbTransport",
    "SensorNotFound",
    "TransportError",
    "VID",
    "PID",
    "IMGWIDTH",
    "IMGHEIGHT",
    "IMGSIZE",
    "__version__",
]
