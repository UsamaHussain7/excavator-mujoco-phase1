import re

with open("model/excavator/excavator.xml", "r") as f:
    xml = f.read()

# 1. Remove <extension> soil plugin block
xml = re.sub(r"<extension>.*?</extension>", "", xml, flags=re.DOTALL)

# 2. Unlock high-speed velocity range in <default>
xml = xml.replace('ctrlrange="-0.5 0.5"', 'ctrlrange="-5.0 5.0"')

# 3. Remove the 3 <hfield .../> lines
xml = re.sub(r'<hfield name=".*?".*?/>\n?', "", xml)

# 4. Replace <body name="floor">...</body> hfield ground with a clean flat plane
xml = re.sub(
    r'<body name="floor".*?</body>\s*<!--\s*Floor\s*-->',
    '<geom name="floor" type="plane" size="50 50 0.1" material="floor" friction="1.0 0.005 0.0001"/>',
    xml,
    flags=re.DOTALL
)
# Fallback if no <!-- Floor --> comment exists: replace any geom type="hfield"
xml = re.sub(
    r'<geom[^>]*type="hfield"[^>]*/>',
    '<geom name="floor" type="plane" size="50 50 0.1" material="floor" friction="1.0 0.005 0.0001"/>',
    xml
)

# 5. Remove soil bodies if present (<body name="soil 1"> and <body name="soil 2">)
xml = re.sub(r'<body name="soil [12]".*?</body>', "", xml, flags=re.DOTALL)

# 6. Remove soil contact exclusions
xml = re.sub(r'<exclude body1="bucket" body2="soil [12]"/>\n?', "", xml)

# 7. Remove the weld locking caterpillar to floor so it can drive!
xml = re.sub(r'<weld body1="floor" body2="caterpillar"/>\n?', "", xml)

# 8. Add planar driving joints (X, Y, Yaw) inside <body name="caterpillar" ...>
drive_joints = """
      <joint name="drive_x" type="slide" axis="1 0 0" damping="500"/>
      <joint name="drive_y" type="slide" axis="0 1 0" damping="500"/>
      <joint name="drive_yaw" type="hinge" axis="0 0 1" damping="500"/>"""
xml = re.sub(r'(<body name="caterpillar"[^>]*>)', r'\1' + drive_joints, xml, count=1)

# 9. Add high-speed drive actuators inside <actuator>
drive_actuators = """
    <velocity name="DriveX" joint="drive_x" kv="50000" ctrlrange="-12 12"/>
    <velocity name="DriveY" joint="drive_y" kv="50000" ctrlrange="-12 12"/>
    <velocity name="DriveYaw" joint="drive_yaw" kv="30000" ctrlrange="-5 5"/>"""
xml = xml.replace("<actuator>", "<actuator>" + drive_actuators)

with open("model/excavator/excavator_flat.xml", "w") as f:
    f.write(xml)

print("Successfully generated model/excavator/excavator_flat.xml!")
