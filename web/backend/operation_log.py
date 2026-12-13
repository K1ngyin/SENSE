"""Persist operator actions and task events under the project's runtime data directory."""

from datetime import datetime, timedelta, timezone
import json
import logging
import os
from pathlib import Path

DIRECTORY = Path(__file__).resolve().parents[2] / "save" / "agent_logs"
LOG_TIMEZONE = timezone(timedelta(hours=8))
LOG = logging.getLogger(__name__)

HTTP_ACTIONS = {
    ("POST", "/api/bags/events"): "console_event",
    ("POST", "/api/bags/start"): "start_bag",
    ("POST", "/api/bags/stop"): "stop_bag",
    ("POST", "/api/navigation/events"): "navigation_event",
    ("POST", "/api/navigation/start"): "start_navigation",
    ("POST", "/api/navigation/stop"): "stop_navigation",
    ("POST", "/api/language-navigation/start"): "submit_language_command",
    ("POST", "/api/language-navigation/choose"): "select_language_target",
    ("POST", "/api/language-navigation/finish"): "finish_language_navigation",
}


class OperationLog:
    def __init__(self, directory=DIRECTORY):
        self.directory = directory
        self.write_failed = False

    def write(self, event, **fields):
        now = datetime.now(LOG_TIMEZONE)
        entry = {"timestamp": now.isoformat(timespec="milliseconds"), "event": event, **fields}
        message = json.dumps(entry, ensure_ascii=False)
        print(message, flush=True)
        line = (message + "\n").encode("utf-8")
        try:
            self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
            path = self.directory / f"{now.date()}.jsonl"
            fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
            with os.fdopen(fd, "wb") as output:
                output.write(line)
        except OSError:
            if not self.write_failed:
                LOG.exception("Cannot write Agent operations to %s", self.directory)
            self.write_failed = True
        else:
            self.write_failed = False

    def http(self, request, status_code, elapsed):
        route = getattr(request.scope.get("route"), "path", None)
        action = HTTP_ACTIONS.get((request.method, route))
        if action is None:
            return

        fields = {"action": action}
        fields.update(getattr(request.state, "operation", {}))
        self.write("console.action", **fields, http_status=status_code, duration_ms=round(elapsed * 1000))
