"""MOCK-ONLY TCP workspace envelope; exact link origin, not whole-arm safety.

Pure Python geometry/logic so offline tests run without ROS imports. The
MoveIt path constraint is created on demand inside the ROS integration node.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class UpperTCPWorkspace:
    xmin: float = -1.0
    xmax: float = 1.0
    ymin: float = -1.0
    ymax: float = 1.0
    min_z: float = 0.40
    max_z: float = 1.25

    def __post_init__(self):
        numbers = (self.xmin,self.xmax,self.ymin,self.ymax,self.min_z,self.max_z)
        if not all(math.isfinite(x) for x in numbers):
            raise ValueError('Workspace limits must be finite')
        if self.xmin>=self.xmax or self.ymin>=self.ymax or self.min_z>=self.max_z:
            raise ValueError('Workspace lower limits must be less than upper limits')
        if self.min_z<0.0 or self.max_z>2.0:
            raise ValueError('For this mock demo, require 0 <= min-z < max-z <= 2m')

    def contains(self, xyz, margin=0.0):
        if len(xyz)!=3 or not all(math.isfinite(x) for x in xyz):
            return False
        x,y,z=xyz
        return (self.xmin+margin<=x<=self.xmax-margin and
                self.ymin+margin<=y<=self.ymax-margin and
                self.min_z+margin<=z<=self.max_z-margin)

    def make_constraints(self):
        """MoveIt position constraint for tool0 origin, expressed in base_link."""
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import Constraints, PositionConstraint
        from shape_msgs.msg import SolidPrimitive
        pc=PositionConstraint()
        pc.header.frame_id='base_link'
        pc.link_name='tool0'
        pc.weight=1.0
        volume=SolidPrimitive()
        volume.type=SolidPrimitive.BOX
        volume.dimensions=[float(self.xmax-self.xmin),
                           float(self.ymax-self.ymin),
                           float(self.max_z-self.min_z)]
        center=Pose()
        center.orientation.w=1.0
        center.position.x=float((self.xmin+self.xmax)/2)
        center.position.y=float((self.ymin+self.ymax)/2)
        center.position.z=float((self.min_z+self.max_z)/2)
        pc.constraint_region.primitives=[volume]
        pc.constraint_region.primitive_poses=[center]
        c=Constraints()
        c.name='MOCK ONLY tool0 upper workspace constraint'
        c.position_constraints=[pc]
        return c

    def fmt(self):
        return (f'base_link, tool0: x=[{self.xmin:.2f},{self.xmax:.2f}], '
                f'y=[{self.ymin:.2f},{self.ymax:.2f}], '
                f'z=[{self.min_z:.2f},{self.max_z:.2f}]m')
