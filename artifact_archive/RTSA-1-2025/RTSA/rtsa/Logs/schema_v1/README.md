Log Schema v1 (JSONL)

Purpose: Common structure for timestamped sensor/control/system log entries.

Files:
- schema.json — JSON Schema for a single log entry
- example.jsonl — example entries (one JSON object per line)

Validation (optional):
- Install jsonschema in your venv: pip install jsonschema
- Minimal validator:
  from jsonschema import validate, Draft202012Validator
  import json
  schema = json.load(open('schema.json'))
  v = Draft202012Validator(schema)
  for line in open('example.jsonl'):
      v.validate(json.loads(line))

Sources values include: camera, gps, imu, rc, ctrl, sys.
