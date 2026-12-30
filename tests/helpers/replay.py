"""Capture controller summaries during deterministic Lab replays."""
import json
import logging


def summaries(monkeypatch):
    rows = []
    logger = logging.getLogger("rosout.panda_hardware")
    original = logger.log

    def capture(level, fmt, *args, **kwargs):
        if fmt == "Panda episode %s":
            rows.append(json.loads(args[0]))
        else:
            original(level, fmt, *args, **kwargs)

    monkeypatch.setattr(logger, "log", capture)
    return rows
