"""Validate messages against the OFFICIAL VDA 5050 JSON schemas (spec/VDA5050/json_schemas, 2.0.0).

The schemas declare draft 2020-12 but only use draft-7 keywords (type, required, properties, enum,
$ref/definitions, minimum/maximum), so jsonschema's Draft7Validator (python3-jsonschema 3.2 on
Ubuntu 22.04) checks them correctly. The 2.0.0 state.schema has a trailing comma (upstream bug),
so files are parsed tolerantly.
"""

import json
import os
import re
from functools import lru_cache
from pathlib import Path

SCHEMA_ENV = 'VDA5050_SCHEMA_DIR'
_REL = Path('spec') / 'VDA5050' / 'json_schemas'


def schema_dir() -> Path:
    env = os.environ.get(SCHEMA_ENV)
    if env:
        return Path(env)
    here = Path(__file__).resolve()
    for parent in here.parents:                     # source tree or symlink-install
        if (parent / _REL).is_dir():
            return parent / _REL
    return Path.home() / 'ros2_fleet' / 'src' / 'vda5050_connector' / _REL


def _load_tolerant(path: Path) -> dict:
    text = path.read_text()
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return json.loads(re.sub(r',(\s*[\]}])', r'\1', text))   # drop trailing commas


@lru_cache(maxsize=None)
def validator(subtopic: str):
    import jsonschema
    schema = _load_tolerant(schema_dir() / f'{subtopic}.schema')
    jsonschema.Draft7Validator.check_schema(schema)
    return jsonschema.Draft7Validator(schema, format_checker=jsonschema.FormatChecker())


def errors(subtopic: str, message: dict) -> list:
    """List of human-readable schema violations ([] = valid)."""
    return [f"{'/'.join(map(str, e.path)) or '<root>'}: {e.message}"
            for e in sorted(validator(subtopic).iter_errors(message), key=lambda e: list(e.path))]
