import xml.etree.ElementTree as ET

tree = ET.parse("3f-URDF/urdf/3f-URDF_fixed.urdf")
for j in tree.getroot().findall("joint"):
    limit = j.find("limit")
    low = limit.get("lower") if limit is not None else None
    up = limit.get("upper") if limit is not None else None
    print "%s: type=%s, lower=%s, upper=%s" % (j.get('name'), j.get('type'), low, up)
