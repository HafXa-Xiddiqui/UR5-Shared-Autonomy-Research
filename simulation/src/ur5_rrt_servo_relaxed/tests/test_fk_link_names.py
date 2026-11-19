"""Static regression for missing UR5 link name in v1.4 clearance request."""
from pathlib import Path
import ast

source=(Path(__file__).resolve().parents[1]/'ur5_rrt_servo_relaxed'/'main.py').read_text()
assert "'elbow_link'" not in source, 'elbow_link is a joint concept, not a UR5 link'
module=ast.parse(source)
integration=next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name=='Integration')
proxy=next(node for node in integration.body if isinstance(node, ast.FunctionDef) and node.name=='fk_point_proxy')
assignments=[node for node in ast.walk(proxy) if isinstance(node, ast.Assign)]
links=[]
for assign in assignments:
    if any(isinstance(target, ast.Attribute) and target.attr=='fk_link_names' for target in assign.targets):
        links=ast.literal_eval(assign.value)
        break
expected={'wrist_3_link','wrist_2_link','forearm_link'}
assert set(links)==expected, (links,expected)
print('FK link regression PASS: wrist_3_link, wrist_2_link, forearm_link')
