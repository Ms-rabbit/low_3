import xml.etree.ElementTree as ET

tree = ET.parse(r'3f-URDF\urdf\3f-URDF_fixed.urdf')
root = tree.getroot()

print('var joints = new (string child, string parent, string mesh, double x, double y, double z, double ax, double ay, double az)[] {')
for jnt in root.findall('joint'):
    child = jnt.find('child').attrib.get('link')
    parent = jnt.find('parent').attrib.get('link')
    orig = jnt.find('origin')
    xyz = [float(x) for x in orig.attrib.get('xyz', '0 0 0').split()] if orig is not None else [0,0,0]
    axis = [float(x) for x in jnt.find('axis').attrib.get('xyz', '1 0 0').split()] if jnt.find('axis') is not None else [1,0,0]
    mesh = child + '.STL'
    print(f'    (\"{child}\", \"{parent}\", \"{mesh}\", {xyz[0]}, {xyz[1]}, {xyz[2]}, {axis[0]}, {axis[1]}, {axis[2]}),')
print('};')
