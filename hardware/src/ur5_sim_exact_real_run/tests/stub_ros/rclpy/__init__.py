from stubbag import msg, srv, Bag

_ok = [False]
def init(*a, **k): _ok[0] = True
def ok(): return _ok[0]
def shutdown(): _ok[0] = False
def spin_once(node, timeout_sec=0.0): pass
