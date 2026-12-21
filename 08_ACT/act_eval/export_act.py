"""Export one verified release with its own processors. No device command endpoints."""
import argparse
import os
from pathlib import Path

import numpy as np
import torch

from model import Predictor
from registry import ROLES, open_release


class Graph(torch.nn.Module):
    def __init__(self, predictor):
        super().__init__()
        self.policy = predictor.policy
        self.pre = predictor.pre
        self.post = predictor.post

    def forward(self, state, *rgb):
        batch = {"observation.state": state}
        for role, image in zip(ROLES, rgb):
            batch[f"observation.images.{role}"] = image.float().permute(2, 0, 1) / 255
        return self.post(self.policy.predict_action_chunk(self.pre(batch)))[0]


def export(revision, output):
    release = open_release(revision)
    predictor = Predictor(release, "cpu")
    with np.load(release.golden, allow_pickle=False) as data:
        args = tuple(torch.from_numpy(data[k][0]) for k in ("state", *ROLES))
    model = Graph(predictor).eval()
    temporary = output.with_suffix(".partial.onnx")
    try:
        with torch.no_grad(), unfused_attention():
            torch.onnx.export(model, args, str(temporary), dynamo=False, opset_version=17,
                              input_names=["state", *ROLES], output_names=["actions"])
        os.replace(temporary, output)
    finally:
        temporary.unlink(missing_ok=True)


from contextlib import contextmanager


@contextmanager
def unfused_attention():
    previous = torch.backends.mha.get_fastpath_enabled()
    torch.backends.mha.set_fastpath_enabled(False)
    try:
        yield
    finally:
        torch.backends.mha.set_fastpath_enabled(previous)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("revision")
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    export(args.revision, args.directory / (args.revision + ".onnx"))
