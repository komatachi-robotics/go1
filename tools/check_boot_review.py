"""Compare both archived Pi launch lists to the disabled review fixture.

Only simulate the archived word-selection rule. Do not execute any archive
content, change storage, or treat a matching fixture as a hardware approval.
"""
import argparse
from pathlib import Path
from audit_boot import audit


def check(report, text):
    words = text.split()
    if not words or not all(w.startswith("#") and w[1:].isalnum() for w in words):
        raise ValueError("review list contains launchable or ambiguous words")
    expected = [w[1:] for w in words]
    if not {"sportMode", "triggerSport"}.issubset(expected):
        raise ValueError("missing known motion paths")
    for tree in ("pi/Unitree", "pi/bk_Unitree"):
        base = f"home/{tree}/autostart/"
        if report["launch_words"].get(tree) != expected:
            raise ValueError(f"{tree} launch list differs from review baseline")
        if not report["evidence"].get(base+"update.sh", {}).get("word_loop"):
            raise ValueError(f"{tree} unknown startup loop")
        if not report["evidence"].get(base+"sportMode/keep_sport_alive.sh", {}).get("keeper"):
            raise ValueError(f"{tree} keeper differs from review baseline")
        print(f"{tree}  {len(expected)} original launch words, 0 in candidate")
    print("OFFLINE ONLY. Current storage, other services and motor inhibition unverified.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    check(audit(parser.parse_args().archive), Path("deploy/pi/startlist.review-only").read_text())
