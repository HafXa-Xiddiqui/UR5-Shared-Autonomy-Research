from stubbag import msg, srv, Bag

class ActionClient:
    def __init__(self, node, t, name): self.name = name
    def wait_for_server(self, timeout_sec=0): raise AssertionError("STUB: action server must never be used in these tests")
    def send_goal_async(self, goal): raise AssertionError("STUB: MOTION SENT")
