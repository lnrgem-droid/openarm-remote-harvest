import json
from pathlib import Path


def render(events, output):
    template = Path(__file__).with_name("view.html").read_text(encoding="utf-8")
    payload = json.dumps(events, ensure_ascii=False, separators=(",",":"), allow_nan=False)
    output.write_text(template.replace("__PAYLOAD__", payload.replace("<","\\u003c")), encoding="utf-8")
