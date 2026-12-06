import os, json

sdf_path = os.path.expanduser("~/lep-clover-inspection/worlds/lep_world.sdf")
with open(sdf_path, "r", encoding="utf-8") as f:
    sdf = f.read()

drone_xml = """
<model name="klever5">
  <pose>0 0 0.08 0 0 0</pose>
  <link name="base_link">
    <gravity>false</gravity>
    <visual name="body"><geometry><box><size>0.26 0.26 0.07</size></box></geometry><material><ambient>0.12 0.12 0.15 1</ambient><diffuse>0.18 0.18 0.22 1</diffuse></material></visual>
    <visual name="r1"><pose>0.14 0.14 0.04 0 0 0</pose><geometry><cylinder><radius>0.09</radius><length>0.008</length></cylinder></geometry><material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material></visual>
    <visual name="r2"><pose>0.14 -0.14 0.04 0 0 0</pose><geometry><cylinder><radius>0.09</radius><length>0.008</length></cylinder></geometry><material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material></visual>
    <visual name="r3"><pose>-0.14 0.14 0.04 0 0 0</pose><geometry><cylinder><radius>0.09</radius><length>0.008</length></cylinder></geometry><material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material></visual>
    <visual name="r4"><pose>-0.14 -0.14 0.04 0 0 0</pose><geometry><cylinder><radius>0.09</radius><length>0.008</length></cylinder></geometry><material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material></visual>
    <sensor name="front_camera" type="camera">
      <pose>0.14 0 0.02 0 0.12 0</pose>
      <update_rate>15</update_rate>
      <topic>/front_camera/image_raw</topic>
      <camera>
        <horizontal_fov>1.15</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.1</near><far>30</far></clip>
      </camera>
    </sensor>
  </link>
</model>
</world></sdf>"""

if 'name="klever5"' not in sdf:
    sdf = sdf.replace("</world></sdf>", drone_xml)
    with open(sdf_path, "w", encoding="utf-8") as f:
        f.write(sdf)
print("DRONE_IN_WORLD_OK")
