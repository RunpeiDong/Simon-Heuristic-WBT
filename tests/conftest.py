"""The program looks at the clock and stops planning early when a step takes too long. For the tests its clock stands still, so that runs repeat
exactly on a loaded computer. Nothing here needs a dataset: the only motion is examples/example_g1.npz, which was written by a formula."""
import os
import sys
from pathlib import Path

import pytest

HOME = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HOME))
os.environ["OMP_NUM_THREADS"] = "1"


@pytest.fixture(scope="session", autouse=True)
def still_clock(tmp_path_factory):
    header = tmp_path_factory.mktemp("clock") / "still.h"
    header.write_text("#include <time.h>\nstatic inline int still(struct timespec *t) { t->tv_sec = 0, t->tv_nsec = 0; return 0; }\n#define clock_gettime(id, t) still(t)\n")
    os.environ["CBWBT_TRIAL"] = f"-include {header}"
    yield
    for kernel in HOME.glob("*/kernel.*.so"):  # compiled for the tests only
        if kernel.stat().st_mtime >= header.stat().st_mtime:
            kernel.unlink()


@pytest.fixture(scope="session")
def model():
    from cbwbt import plant
    return plant.build()


@pytest.fixture(scope="session")
def example(model):
    from gtrack import clips
    return clips.load(HOME / "examples/example_g1.npz", model)


@pytest.fixture(scope="session")
def controller(still_clock):
    from gtrack.trackers import make
    return make(f"program:{HOME / 'controller'}")[0]
