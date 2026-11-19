from stubbag import msg, srv, Bag

import time
class _Logger:
    def __init__(self): self.lines = []
    def _log(self, lvl, m): self.lines.append((lvl, m)); print(f"[{lvl}] {m}", flush=True)
    def info(self, m): self._log("INFO", m)
    def warn(self, m): self._log("WARN", m)
    warning = warn
    def error(self, m): self._log("ERROR", m)
class _Client:
    def __init__(self, name): self.srv_name = name
    def wait_for_service(self, timeout_sec=0): return True
class _Pub:
    def __init__(self): self.msgs = []
    def publish(self, m): self.msgs.append(m)
class Node:
    def __init__(self, name): self._logger = _Logger()
    def get_logger(self): return self._logger
    def create_client(self, t, name): return _Client(name)
    def create_subscription(self, *a, **k): return None
    def create_publisher(self, *a, **k): return _Pub()
    def count_publishers(self, topic): return 1
    def destroy_node(self): pass
