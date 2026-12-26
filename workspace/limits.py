"""Fixed one-minute windows for a single-process local workspace."""
import time
from threading import Lock


class Limits:
    def __init__(self, member=60, tenant=180, clock=time.monotonic):
        self.member, self.tenant, self.clock = member, tenant, clock
        self.lock = Lock()
        self.window = None
        self.counts = {}

    def retry_after(self, actor):
        keys = (("tenant", actor["tenant_id"]), ("member", actor["id"]))
        with self.lock:
            now = int(self.clock())
            if self.window != now // 60:
                self.counts.clear()
                self.window = now // 60
            if any(self.counts.get(key, 0) >= limit
                   for key, limit in zip(keys, (self.tenant, self.member))):
                return 60 - now % 60
            for key in keys:
                self.counts[key] = self.counts.get(key, 0) + 1
            return 0
