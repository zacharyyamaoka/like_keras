"""4. The old ways and the new rules side by side, against a known truth.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced.pairing_error

What to see: five consumers of the same frames and joints for 40 s. The two ways like_keras had before pair by
arrival, and are off by 17 mm and 5 mm for a tool moving at up to 0.5 m/s. The three synced rules pair by the frame's
stamp: about 1 mm for "latest", under 1 mm for "nearest", and a hundredth of a millimetre for "interpolate". This is a
mock cell with a known truth, not a measurement of the real one, and it only holds when the frame's stamp is its
shutter time: a camera that stamps frames on arrival makes every rule as wrong as the first row.
"""

from __future__ import annotations

import statistics
import tempfile

from examples.synced import cell

SECONDS = 40.0


def main() -> None:
    with tempfile.TemporaryDirectory() as folder:
        found = cell.run(SECONDS, folder)
    print(f"A mock arm at {cell.ARM_HZ} Hz, a camera at {cell.CAMERA_HZ} frames a second whose frames arrive "
          f"{1e3 * cell.CAMERA_DELAY_S:.0f} ms late, {SECONDS:.0f} s on the logical clock.")
    print(f"{'how a frame is paired with the joints':<40}{'frames':>7}{'typical':>11}{'worst':>11}")
    for who in cell.CONSUMERS:
        errors = [error for _, _, error in found[who]]
        print(f"{cell.TITLES[who]:<40}{len(errors):>7}{statistics.mean(errors):>8.2f} mm{max(errors):>8.2f} mm")


if __name__ == "__main__":
    main()
