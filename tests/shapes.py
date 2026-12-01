import importlib.util
import os

_p = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "samples", "make_samples.py")
_s = importlib.util.spec_from_file_location("make_samples", _p)
samples = importlib.util.module_from_spec(_s)
_s.loader.exec_module(samples)

from cad2as.cad import Model


def model(parts) -> Model:
    return Model("memory", [(n, s, None) for n, s in parts])
