"""Call each real overlay with a small dummy canvas. Log text instead of rasterizing it."""
from types import SimpleNamespace
from unittest.mock import patch
from PIL import Image


def simulate(program, fs, survey, shot, parts):
    calls, changes, errors = [], [], []

    def capture(draw, position, text, *args, **kwargs):
        calls.append(str(text))
        return 0

    post = SimpleNamespace(FS=fs, text=capture)
    with patch.multiple(program, W=4, H=4, veil=lambda *_: Image.new("RGBA", (4, 4))):
        for frame in range(shot['n']):
            calls.clear()
            try:
                program.overlay(post, survey, shot, frame, parts)
            except Exception as exc:
                errors.append([frame, str(exc)])
            if not changes or changes[-1][1] != calls:
                changes.append([frame, calls.copy()])
    return changes, errors
