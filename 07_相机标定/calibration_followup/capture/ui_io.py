"""Small stdio bridge shared by the terminal tools and the workbench."""
import json
import os

WEB = os.environ.get("CALIB_WORKBENCH") == "1"
PREFIX = "@CALIB_UI@"


def notify(kind, **fields):
    if WEB:
        print(PREFIX + json.dumps({"kind": kind, **fields}, ensure_ascii=False), flush=True)


def ask(text, action, **fields):
    if WEB:
        notify("prompt", text=text.strip(), action=action, **fields)
        return input()
    return input(text)
