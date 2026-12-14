"""Verify the exact JSON contents read back from the probe's PFFS snapshot."""
import json
import subprocess
import sys

snapshot = json.loads(subprocess.check_output([sys.argv[1]]))
assert list(snapshot) == ["31023", "3", "9"]
records = snapshot["31023"]
assert [record["kind"] for record in records] == ["packet", "file", "packet"]
assert records[0]["hex"] == "00ff225c" and records[2]["hex"] == "00"
complete = records[1]
assert complete["name"] == "demo.bin" and complete["id"] == 8
assert complete["size"] == 4 and complete["complete"] is True
assert complete["hex"] == "00ff225c"
partial, = snapshot["3"]
assert partial["id"] == 8 and partial["complete"] is False
assert partial["hex"] == "00ff"
corrupt, = snapshot["9"]
assert corrupt["complete"] is False and corrupt["hex"] == "01ff225c"
