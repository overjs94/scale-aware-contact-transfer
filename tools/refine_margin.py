"""Separate exploratory intensity sweep for a direction identified in the first study."""

import argparse
from pathlib import Path

from report_sequences import digest, read_json

from contact_transfer.full_recording import write_json


def refine(source, output):
    d = read_json(source)
    reference = next(c for c in d["cases"] if c["name"] == "corner15")
    d.update(
        parent_sha256=digest(source),
        protocol="Exploratory sweep after observing corner 15 at 95%. Unchanged dwell tests and controller. Percent of the smaller certified radius.",
    )
    d["cases"] = [
        dict(reference, fraction=fraction / 1000, name=f"c15_{fraction}")
        for fraction in (900, 850, 925, 800, 875, 750, 950)
    ]
    write_json(output, d)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    refine(**vars(parser.parse_args()))
