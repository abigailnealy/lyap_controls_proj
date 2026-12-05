"""
Plot mode shared by the figure scripts.
"""
import os

NO_TITLES = os.environ.get("NO_TITLES", "") == "1"


def results_dir(base):
    """Return the output folder for this mode and, in no-title mode, disable titles."""
    if not NO_TITLES:
        os.makedirs(base, exist_ok=True)
        return base
    from matplotlib.axes import Axes
    from matplotlib.figure import Figure
    Axes.set_title = lambda self, *a, **k: None
    Figure.suptitle = lambda self, *a, **k: None
    out = os.path.join(base, "no_titles")
    os.makedirs(out, exist_ok=True)
    return out
