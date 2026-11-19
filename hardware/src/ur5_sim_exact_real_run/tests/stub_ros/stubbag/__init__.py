
LISTS = {"joint_constraints","primitives","primitive_poses","collision_objects","fk_link_names","dimensions",
         "points","positions","velocities","accelerations","effort","joint_names","velocity",
         "trajectory","goal_constraints","pose_stamped","component","controller"}
class Bag:
    def __init__(self, **kw):
        for k, v in kw.items(): setattr(self, k, v)
    def __getattr__(self, name):
        if name.startswith("__"): raise AttributeError(name)
        v = [] if name in LISTS else Bag()
        object.__setattr__(self, name, v); return v
def msg(name, **consts):
    return type(name, (Bag,), dict(consts))
def srv(name):
    return type(name, (), {"Request": msg(name + "_Request"), "Response": msg(name + "_Response")})
