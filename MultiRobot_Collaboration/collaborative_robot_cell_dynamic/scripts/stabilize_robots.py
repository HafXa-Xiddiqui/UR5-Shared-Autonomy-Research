from pathlib import Path
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
world_file = root / "generated/pick_place_two_robots_dynamic.sdf"

tree = ET.parse(world_file)
world = tree.getroot().find("world")

for name in ("ur5_left", "ur7e_right"):
    model = world.find(f"./model[@name='{name}']")

    if model is None:
        raise RuntimeError(f"Missing robot: {name}")

    count = 0

    for link in model.findall("link"):
        gravity = link.find("gravity")

        if gravity is None:
            gravity = ET.SubElement(link, "gravity")

        gravity.text = "false"
        count += 1

    print(f"{name}: gravity disabled on {count} links")

tree.write(world_file, encoding="utf-8", xml_declaration=True)

print("PASS: Temporary robot stabilization applied.")
