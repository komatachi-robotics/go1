"""Read a Go1 backup tar without extracting, executing, or changing files.

Print selected evidence as JSON. 'blocked' is always true: matching a text
fixture cannot prove that motors are inhibited. Only script names and counts
are emitted. Keep the underlying archive for incident analysis.
"""
import argparse
import json
from pathlib import Path
import re
import tarfile


def audit(path, *, autostart_root=False):
    lists = {}
    evidence = {}
    with tarfile.open(path, "r|*") as archive:
        for entry in archive:
            if not entry.isfile():
                continue
            match = re.fullmatch(r"(?:\./)?home/(pi|unitree)/(Unitree|bk_Unitree)/autostart/(.+)",
                                 "home/pi/Unitree/autostart/" + entry.name.removeprefix("./")
                                 if autostart_root else entry.name)
            if not match:
                continue
            user, tree, name = match.groups()
            if name not in {".startlist.sh", "sportMode/log", "triggerSport/log",
                            ".startlog", ".startlog_bak", "sportMode/keep_sport_alive.sh",
                            "update.sh"}:
                continue
            if entry.name in evidence or entry.size > 8*1024*1024:
                raise ValueError(f"duplicate or oversized entry {entry.name!r}")
            data = archive.extractfile(entry).read().decode(errors="replace")
            info = {"bytes": entry.size, "mtime": entry.mtime}
            evidence[entry.name] = info
            if name == ".startlist.sh":
                key = f"{user}/{tree}"
                if key in lists:
                    raise ValueError("ambiguous start lists")
                lists[key] = [w for w in data.split() if not w.startswith("#")]
            elif name == "update.sh":
                info["word_loop"] = "for dir in `cat .startlist.sh`" in data
            elif name.endswith("alive.sh"):
                info["keeper"] = "while true" in data and "Legged_sport" in data
            elif name == "sportMode/log":
                info["sdk_triggers"] = data.count("SDK trigger detected")
                info["locomotion_events"] = data.count("changed to LOCOMOTION")
                info["trotting_margin"] = data.count("To TROTTING due to Margin too small")
                info["no_obstacle_range"] = data.count("No available obstacle range data")
                info["hot_damp"] = data.count("[Hot Damp]")
                info["mode_sequence"] = re.findall(r"Trigger CMD\]: MODE (\d+)", data)[:40]
            else:
                info["sport_mentions"] = data.lower().count("sport")
    if not any(k.endswith("/Unitree") for k in lists):
        raise ValueError("missing primary startup list")
    return {"archive": path.name, "blocked": True, "launch_words": lists, "evidence": evidence}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", nargs="+", type=Path)
    parser.add_argument("--autostart-root", action="store_true",
                        help="archive starts inside /home/pi/Unitree/autostart")
    args = parser.parse_args()
    print(json.dumps([audit(p, autostart_root=args.autostart_root) for p in args.archive], indent=2))
