"""Makes a replay file out of a capture: keeps only what the server sent.

    python strip_capture.py <capture.jsonl> <replay.jsonl>

A capture written by capture_original.py also holds what the client sent,
including the player's Steam auth ticket. `sw-server --replay` reads only the
server's side, so that is all a file copied to a server should contain. Note
that the server's side still names the recorded player.
"""
import json
import sys


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    source, target = sys.argv[1], sys.argv[2]
    kept = dropped = size = 0
    with open(source, encoding="utf-8") as src, open(target, "w", encoding="utf-8", newline="\n") as dst:
        for line in src:
            record = json.loads(line)
            if record.get("dir") != "s2c":
                dropped += 1
                continue
            # Same key order and separators as the capture, which is the form
            # the server's reader expects.
            dst.write(json.dumps({"dir": "s2c", "ch": record["ch"], "hex": record["hex"]}) + "\n")
            kept += 1
            size += len(record["hex"]) // 2
    print("%s: %d packet(s) from the server kept (%d bytes), %d record(s) from the client dropped"
          % (target, kept, size, dropped))


if __name__ == "__main__":
    main()
