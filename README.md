# like_keras

The communication API for BAM robots: components with ports, systems that wire them from outside, and deployments that
place them in one process or across the network. One stable Python (and C++) API; the transport underneath
(dora-rs first) can change without the components changing.

Zach, 2026-11-15: *"Like keras used to be a very big project but now its just one thing, its like the Communication API ...
like keras kinda gives us that flexibility to do the nice stable API we want and then underneath can churn more."*

Status: design in progress. `docs/design/2026-11-15/` holds the prior-art sweep, the five proposals and their scoring;
`docs/CONTRACT.md` (once written) is the frozen v0 contract the build works from.

History: the old like_keras (GUI, workbench, substrate) is donor code at `~/bam_ws/src/core/like_keras/` and became Clank on
2026-09-19; the dora tracer bullet this grows from is `~/bam_ws/src/core/lk_dora_rs/`.

## Any domain

Zach, 2026-11-30: *"Like keras should be a separate systems modelling package ... that way the blackbox viewers and
stuff can literally work for any domain."* Components, ports, Systems, slots and deployments never named a domain; since
CONTRACT §15 A61 the message types do not either. They come from **catalogues** (`like_keras.catalogue`): robot_msgs is
the first (`pip install like_keras[robot]`), and any package of frozen dataclasses is another.

```python
import dataclasses
import like_keras as lk
from like_keras.catalogue import Catalogue, register

flow = register(Catalogue("flow_msgs", version="0.1"))

@flow.message("flow/Bale")
@dataclasses.dataclass(frozen=True)
class Bale:
    stamp: float
    material: str
    mass_kg: float
    number: int

class Baler(lk.Component):
    pet = lk.In(Stream, queue=8)
    bale = lk.Out(Bale)
    ...
```

`examples/material_flow/plant.py` is a material-recovery line (feeder, sorter, baler, ledger) built this way. It is
described, run under lockstep with logs, health and metrics, recorded and replayed with no robot package importable;
`tests/test_catalogue.py` runs it with `import robot_msgs` made to raise.

```bash
python examples/material_flow/plant.py
```

An installed package announces its catalogue with an entry point, without importing like_keras:

```toml
[project.entry-points."like_keras.catalogues"]
robot_msgs = "robot_msgs._like_keras:catalogue"
```

`like_keras.part` and `like_keras.hardware_interface` are the robot adapter (robot_models parts and a robot_msgs
HardwareInterface on ports); they need the `robot` extra. Nothing else in the package imports a robot package.
