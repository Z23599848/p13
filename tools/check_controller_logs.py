"""Cross-check JavaScript against pinned upstream readers and public test recordings."""
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
from urllib.request import urlopen

from .controller_import import extract

PX = "PX4/pyulog/07efc5ba91eea280fa48b6f8a061c9512c7b5c2b/test/"
AP = "ArduPilot/pymavlink/49757611121421ce75d4b922e2af4cbbbe24599e/tests/"
FIXTURES = {
    PX+"sample_log_small.ulg": ("68d1020f688109f027dba08d2950247cc0ae34aaefdcf37e4a7d60838f3e1aa3",32),
    PX+"sample_px4_events.ulg": ("4b43a23a7b7f649004facba5c7835d800bbc8cc13e71cbc96678d971451e3d7e",423),
    AP+"test.BIN": ("a51f040b2ad7f55185c1da5705f226f51469b86562c4ff76d05c99e0e52c2bf4",5),
}


def check(path, count):
    expected = extract(path)
    script = """
    const parser = require('./web/controller-logs.js');
    const result = parser.parse(require('node:fs').readFileSync(process.argv[1]));
    console.log(JSON.stringify(result.records.map(r=>[result.source, Math.round(r.time*1e6),
      Number(r.phase.split(' ')[1]),r.altitude,r.speed])));
    """
    actual = json.loads(subprocess.check_output(["node","-e",script,str(path)]))
    if len(expected) != count or len(actual) != count:
        raise ValueError("Unexpected sample count")
    for row, reference in zip(actual,expected):
        if tuple(row[:3]) != reference[:3] or any(abs(x-y)>1e-7 for x,y in zip(row[3:],reference[3:])):
            raise ValueError("Browser values differ from upstream decoder")
    print(f"{path.name}: {count} matching samples")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as temp:
        for source, (checksum, count) in FIXTURES.items():
            with urlopen("https://raw.githubusercontent.com/" + source, timeout=30) as response:
                data = response.read(2*1024*1024)
            if hashlib.sha256(data).hexdigest() != checksum:
                raise ValueError("Unverified upstream fixture")
            path = Path(temp) / Path(source).name
            path.write_bytes(data)
            check(path, count)
