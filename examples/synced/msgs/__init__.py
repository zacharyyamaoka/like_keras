"""The messages of the synced examples: plain frozen dataclasses, one per file."""

from examples.synced.msgs.belt_reading import BeltReading
from examples.synced.msgs.frame import Frame
from examples.synced.msgs.grasp import Grasp
from examples.synced.msgs.joint_reading import JointReading
from examples.synced.msgs.pairing import Pairing
from examples.synced.msgs.scan import Scan
from examples.synced.msgs.scan_pair import ScanPair

__all__ = [
    "BeltReading",
    "Frame",
    "Grasp",
    "JointReading",
    "Pairing",
    "Scan",
    "ScanPair",
]
