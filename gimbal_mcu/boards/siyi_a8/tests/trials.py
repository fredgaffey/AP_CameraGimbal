"""Trials on copies of a warmed-up machine, which may return text."""
import os
import sys
import traceback


def forked(m, trials):
    """Run each (label, action) on a copy, A8_JOBS at a time. Returns {label: text it returned}. An exception is
    text that starts with "!"."""
    found, live = {}, []

    def collect():
        label, out, pid = live.pop(0)
        with os.fdopen(out, "rb") as pipe:
            found[label] = pipe.read().decode()
        os.waitpid(pid, 0)
    for label, action in trials:
        if len(live) >= int(os.environ.get("A8_JOBS", "3")):
            collect()
        sys.stdout.flush()
        out, into = os.pipe()
        pid = os.fork()
        if pid == 0:
            try:
                text = str(action(m) or "")
            except AssertionError as error:
                text = f"! {error}"
            except BaseException:
                text = "! " + traceback.format_exc(limit=-2)
            os.write(into, text.encode()[:4000])
            os._exit(0)
        os.close(into)
        live.append((label, out, pid))
    while live:
        collect()
    return found
