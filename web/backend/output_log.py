"""Mirror ROS command output to its run log and the web service journal."""

import asyncio
import logging

LOG = logging.getLogger(__name__)


async def mirror_output(stream, path):
    label = f"[{path.parent.name} {path.stem}]"
    try:
        file = path.open("ab", buffering=0)
    except OSError:
        file = None
        LOG.exception("Could not open %s for output", path)

    def show(data):
        print(label, data.decode("utf-8", errors="replace").rstrip("\r"), flush=True)

    pending = b""
    try:
        while chunk := await stream.read(8192):
            if file is not None:
                try:
                    file.write(chunk)
                except OSError:
                    LOG.exception("Could not append to %s", path)
                    file.close()
                    file = None
            *lines, pending = (pending + chunk).split(b"\n")
            for line in lines:
                show(line)
            if len(pending) >= 16384:
                show(pending)
                pending = b""
        if pending:
            show(pending)
    finally:
        if file is not None:
            file.close()


async def drain_mirrors(tasks):
    if not tasks:
        return
    _, pending = await asyncio.wait(tasks, timeout=2)
    for task in pending:
        task.cancel()
    await asyncio.gather(*tasks, return_exceptions=True)
