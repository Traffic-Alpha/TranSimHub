"""Read interaction records."""

import json
from base64 import b64decode


def _decode(value):
    return b64decode(value["__bytes__"]) if value.keys() == {"__bytes__"} else value


def read_steps(path):
    with path.open(encoding="utf-8") as stream:
        for expected, line in enumerate(stream):
            record = json.loads(line, object_hook=_decode)
            if record["tick"] != expected:
                raise ValueError(f"Expected simulation tick {expected}")
            if record["input_tick"] != (expected - 1 if expected else None):
                raise ValueError(f"Invalid action timestamp at tick {expected}")
            yield record
