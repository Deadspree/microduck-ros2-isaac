"""Load pinned XGO runtime modules without colliding with MicroDuck imports."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import sys

RUNTIME = Path(__file__).resolve().parents[3] / "reference/xgoduck/xgoduck_runtime/python"


def load_vendor(name):
    if name not in ("rl_core", "policy", "recovery"):
        raise ValueError(f"Unsupported runtime module: {name}")
    qualified = "_xgoduck_vendor_" + name
    if qualified in sys.modules:
        return sys.modules[qualified]
    spec = spec_from_file_location(qualified, RUNTIME / (name + ".py"))
    if spec is None or spec.loader is None:
        raise ImportError(f"Cannot load XGO runtime module: {name}")
    module = module_from_spec(spec)
    missing = object()
    old_core = sys.modules.get("rl_core", missing)
    try:
        if name == "policy":
            sys.modules["rl_core"] = load_vendor("rl_core")
        sys.modules[qualified] = module
        spec.loader.exec_module(module)
    except BaseException:
        sys.modules.pop(qualified, None)
        raise
    finally:
        if name == "policy":
            if old_core is missing:
                sys.modules.pop("rl_core", None)
            else:
                sys.modules["rl_core"] = old_core
    return module
