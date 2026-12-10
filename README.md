# mBot2 Swarm Maze Exploration (ROS 2 และ Gazebo Sim)

โปรเจกต์นี้ทำให้ฝูงหุ่น mBot2 (1–5 ตัว) ช่วยกันสำรวจเขาวงกตแบบเดินตามเส้นดำใน Gazebo Sim Fortress บน ROS 2 Humble

- หุ่นแต่ละตัวแบ่งกันไปคนละกิ่ง จำกิ่งที่เป็นทางตันร่วมกันผ่านแผนที่ของทีม
- เมื่อตัวใดเจอเป้าหมาย (พื้นที่สีแดง) ตัวอื่นจะไปรวมกันที่นั่น โดยเลือกเส้นทางสั้นที่สุดจากแผนที่ที่ทีมสร้างขึ้น
- หุ่นใช้เซนเซอร์ที่ mBot2 จริงมีเท่านั้น: Quad RGB 4 จุดใต้ท้อง, อัลตราโซนิกจุดเดียว, IMU, encoder ล้อ (ไม่ใช้ LiDAR ไม่โหลดแผนที่ไว้ล่วงหน้า)
- **ข้อจำกัดสำคัญที่สุดคือโค้ดต้องเอาไปรันบนหุ่นจริงได้** ซิมเป็นแค่ที่ทดสอบ logic ส่วนที่ซิมต่างจากหุ่นจริงจดไว้ใน [toRealbot.md](toRealbot.md)

ทุกคำสั่งในเอกสารนี้ให้พิมพ์ใน Ubuntu terminal ของ WSL ไม่ใช่ PowerShell หรือ Command Prompt

## ตอนนี้ทำอะไรไปแล้ว (อัปเดต 2026-12-08)

branch ที่ทำงานอยู่คือ `feature/Full-Sim` (ส่ง PR ไปที่ `developer`)

| ช่วง | สิ่งที่ทำ | สถานะ |
|---|---|---|
| ก่อน ธ.ค. | แผนที่ร่วมของทีม (ค1), ถามทีมล่วงหน้าแล้ววิ่งผ่านแยก (ค2), พื้นที่เป้าหมายสีแดง (ค3), หลบกันเมื่อสวนกัน (ค4), เส้นทางสั้นที่สุดไปเป้าหมายหลังเจอ, สนามหลายแบบ (`Map1`, `Map1_Walled`, `Map2`, `mbot2_seed7_maze`) | เสร็จ |
| ช่วง 1 (6 ธ.ค.) | สนาม `MapLoop1` แบบมีวง สร้างจาก seed, ตัวบันทึกผลซิมเป็น sim time (`record_team.py`) | เสร็จ |
| ช่วง 2 (7 ธ.ค.) | เจอกำแพงแล้วกลับตัวอยู่กับที่แทนถอยหลัง, งานสำรองเมื่อไม่เหลือกิ่งให้สำรวจ | เสร็จ: 3 ตัวถึงเป้าครบ 387.6 วินาที (เดิมทีมค้าง) |
| ช่วง 3 (7 ธ.ค.) | ลดเวลาที่แยก/มุม: ตัดสินแยกจากการวิ่งผ่าน, สแกนมุมข้างเดียว, หุ่นที่ว่างไปรอข้างแยกที่มีกิ่งค้าง | เสร็จบางส่วน (ลองจูนความเร็วแล้วถอยออก ดู [TestSim.md](TestSim.md)) |
| แก้ deadlock (8 ธ.ค.) | หุ่น 3 ตัวค้างกันในกิ่งทางตันของ `MapLoop1` แก้ด้วยกฎ `dead_end_behind` / `backing_out` และตัดสินว่า "เส้นเดียวกัน" ใหม่ | เสร็จ: 3 ตัวถึงเป้าครบ 333.6 วินาที (ดีที่สุดที่วัดได้) |
| เครื่องมือ | `team_map_view` ดูแผนที่ทีมในเทอร์มินัล, ตัวหยุดซิมอัตโนมัติ, ปิดการอ่าน `joint_states` ที่กิน CPU | เสร็จ |

**ยังไม่ทำ / ยังค้าง**
- หลุดเส้นตอนเลี้ยวที่มุมบางจุด, สแกนหาแยกหลอกที่ยังเหลือ, ลิงก์แผนที่ขัดกันเป็นบางครั้ง
- ช่วง 4: ให้ตัวกลางรองรับสนามที่มีวงครบ (แผนอยู่ใน `docs/superpowers/specs/2026-12-06-fast-swarm-loop-maze-design.md`)
- **หาตำแหน่งบนหุ่นจริง:** ซิมใช้ตำแหน่งจริงจาก Gazebo ซึ่งหุ่นจริงไม่มี ต้องเปลี่ยนเป็น encoder + IMU (รายละเอียดใน [toRealbot.md](toRealbot.md))
- ยังไม่มี launch/ตัวเชื่อมสำหรับหุ่นจริง

## อ่านอะไรต่อ (เรียงตามลำดับ)

| ไฟล์ | อ่านเพื่ออะไร |
|---|---|
| README.md (ไฟล์นี้) | ภาพรวม วิธีรัน และความหมายของคำสั่ง |
| [CLAUDE.md](CLAUDE.md) | สถาปัตยกรรม โปรโตคอลทีม บั๊กที่เคยเจอ และวิธีรันซิมแบบวัดผล (เขียนให้ Claude Code อ่านแต่คนอ่านได้) |
| [mbot2_control/MULTI_ROBOT.md](mbot2_control/MULTI_ROBOT.md) | พฤติกรรมของทีมหุ่นทีละเรื่อง และผลทดสอบ |
| [toRealbot.md](toRealbot.md) | ซิมต่างจากหุ่นจริงตรงไหน และต้องแก้อะไรก่อนขึ้นหุ่นจริง |
| [TestSim.md](TestSim.md) | บันทึกผลซิมทุกรอบ: ทำอะไร ผลก่อน/หลัง ทำไมผ่านหรือติด |
| `docs/superpowers/specs/` และ `plans/` | เหตุผลการออกแบบและแผนของแต่ละช่วง |
| `docs/superpowers/deferred-minors.md` | ข้อย่อยจากการรีวิวโค้ดที่ยังไม่ได้แก้ |
| [mbot2_description/README.md](mbot2_description/README.md) | ติดตั้งโมเดลหุ่นและเปิด Gazebo ตั้งแต่ศูนย์ |

## สิ่งที่ต้องมี

- Windows 11 และ WSL2
- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Sim Fortress (ใช้คำสั่ง `ign gazebo`)
- workspace อยู่ที่ ~/ros2_ws และ repo นี้อยู่ที่ ~/ros2_ws/src
- ถ้า Gazebo crash บน WSLg ให้ใส่ `export LIBGL_ALWAYS_SOFTWARE=1` ใน `~/.bashrc`

เปิด source code ใน Windows Explorer ได้ที่ (เปลี่ยน `<ชื่อผู้ใช้>` เป็นชื่อ Ubuntu ของเครื่องคุณ):

~~~
\\wsl.localhost\Ubuntu-22.04\home\<ชื่อผู้ใช้>\ros2_ws\src
~~~

## เริ่มเร็ว: เปิดฝูงหุ่น

คำสั่งนี้ทำทุกอย่างให้แล้ว: เปิด Gazebo, สร้างหุ่น, สร้าง bridge, เริ่มตัวกลางของทีม (`team_coordinator`) และเริ่ม maze_solver ให้ทุกตัว

~~~bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mbot2_control mbot2_description --symlink-install
source install/setup.bash
ros2 launch mbot2_description two_mbot2.launch.py world:=MapSwarm1
~~~

ตัวเลือกของ launch:

| ตัวเลือก | ความหมาย |
|---|---|
| `robot_count:=1..5` | จำนวนหุ่น (ไม่ใส่ = จำนวนที่แนะนำของสนาม: seed7 3, Map1_Walled 4, MapSwarm1 5, MapReal1 2) |
| `world:=mbot2_seed7_maze` | สนาม 3 ระดับ: `mbot2_seed7_maze` (ง่าย, ค่าเริ่มต้น: เส้น เป้า 1), `Map1_Walled` (กลาง: เส้นและกำแพง เป้า 1), `MapSwarm1` (ยาก: กริด 12×12 มีวง 4 จุด เป้า 2 จุดคนละมุม) และ `MapReal1` (สนามเล็ก 5×5 สำหรับทำสนามจริง ดู `docs/MapReal1_build.md`) |
| `headless:=true` | ไม่เปิดหน้าต่าง 3D (เร็วกว่า ใช้ตอนวัดผล) |
| `start_controllers:=false` | เปิดแค่ซิม ไม่เปิดตัวควบคุม |

ถ้าทำงานสำเร็จ จะเห็น Gazebo ที่มีหุ่น และ log คล้ายนี้:

~~~
[mbot1.maze_solver]: เริ่มทำงาน สถานะ: SEARCH
[mbot2.maze_solver]: เริ่มทำงาน สถานะ: SEARCH
[mbot3.maze_solver]: เริ่มทำงาน สถานะ: SEARCH
~~~

หุ่นแต่ละตัวเริ่มห่างกัน 8 วินาที (ตัวหน้าออกก่อน)

สำคัญ: หลังใช้ two_mbot2.launch.py แล้ว ไม่ต้องรัน ros2 run mbot2_control maze_solver ซ้ำ เพราะ launch นี้เริ่ม controller ของทุกตัวแล้ว

กด Ctrl+C ใน terminal ที่ใช้ launch เพื่อปิด Gazebo, bridge และ controllers ทั้งหมด แล้วเช็คว่าไม่มี Gazebo ค้าง: `ps aux | grep '[i]gn gazebo'` (ต้องไม่มีอะไรขึ้น)

### ดูว่าทีมกำลังทำอะไร

~~~bash
source ~/ros2_ws/install/setup.bash        # ต้องทำในทุกเทอร์มินัลใหม่
ros2 run mbot2_control team_map_view       # แผนที่ทีมเป็นตัวอักษร กด 1-5 ดูทางที่หุ่นเดิน กด q ออก
ros2 topic echo /maze_team/decision        # ตัวกลางเลือกกิ่งอะไรให้หุ่น
ros2 topic echo /maze_team/state           # snapshot ของทีมทุก 0.5 วินาที
~~~

### วัดผลซิมแบบไม่ต้องนั่งดู

~~~bash
export LIBGL_ALWAYS_SOFTWARE=1 ROS_DOMAIN_ID=37
ros2 launch mbot2_description two_mbot2.launch.py world:=MapSwarm1 robot_count:=5 headless:=true > launch.log 2>&1 &
python3 ~/ros2_ws/src/mbot2_description/scripts/record_team.py team.jsonl 3
~~~

กด Ctrl+C ที่ตัวบันทึกเมื่อจบ จะได้ `team.summary.json` ที่บอกเวลาที่หุ่นแต่ละตัวถึงเป้าหมาย (เป็นเวลาในซิม ซึ่งเดินช้ากว่าเวลาจริง)
ใช้ `ROS_DOMAIN_ID=37` เพื่อไม่ให้ชนกับเทสต์ (`colcon test` ใช้ domain 0 และส่งรายงานปลอมเข้า topic ของทีม)

### รันเทสต์

~~~bash
cd ~/ros2_ws && source /opt/ros/humble/setup.bash
colcon test --packages-select mbot2_control && colcon test-result --verbose
# เทสต์ของ mbot2_description (สนาม/launch) รันด้วย pytest ตรงๆ
cd ~/ros2_ws/src/mbot2_description && python3 -m pytest test/
~~~

`test_pep257` ล้มอยู่ก่อนแล้วจากไฟล์เก่า ไม่ใช่ของใหม่ เทสต์อื่นต้องผ่านหมด (ล่าสุด 263 ผ่านใน `mbot2_control`)

## คำสั่งเดิม: หุ่น 1 ตัว (โหมดเก่า ไม่มีทีม)

หุ่นเดี่ยวแบบเก่าใช้สนาม `simple_branch_maze` และไม่มีตัวกลาง ถ้าจะลองหุ่น 1 ตัวในสนามปัจจุบันให้ใช้ `robot_count:=1` ด้านบนแทน

หากต้องการหุ่นเดี่ยวแบบเก่า ให้เปิด 2 terminals

Terminal 1:

~~~bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch mbot2_description gz_sim.launch.py
~~~

Terminal 2:

~~~bash
source ~/ros2_ws/install/setup.bash
ros2 run mbot2_control maze_solver
~~~

## Flow chart

~~~mermaid
flowchart LR
  World[Gazebo world] --> M1[mBot1 model]
  World --> M2[mBot2 model]
  M1 --> S1["/mbot1 Quad RGB and Ultrasonic"]
  M2 --> S2["/mbot2 Quad RGB and Ultrasonic"]
  S1 --> C1["/mbot1/maze_solver"]
  S2 --> C2["/mbot2/maze_solver"]
  C1 --> V1["/mbot1/cmd_vel"]
  C2 --> V2["/mbot2/cmd_vel"]
  V1 --> M1
  V2 --> M2
  C1 -- "/maze_team/report" --> T["team_coordinator (ตัวกลาง)"]
  C2 -- "/maze_team/report" --> T
  T -- "/maze_team/decision และ /maze_team/state" --> C1
  T -- "/maze_team/decision และ /maze_team/state" --> C2
~~~

ลำดับการทำงาน:

1. Gazebo จำลองหุ่นและเซ็นเซอร์
2. ros_gz_bridge แปลงข้อมูล Gazebo เป็น ROS 2 topics
3. maze_solver ของแต่ละตัวอ่านเซ็นเซอร์ของตัวเอง
4. maze_solver รายงานตำแหน่งและสิ่งที่เจอ (ทางแยก ทางตัน เป้าหมาย) ให้ team_coordinator
5. team_coordinator รวมเป็นแผนที่ของทีม แล้วบอกหุ่นแต่ละตัวว่าที่แยกนี้ให้ไปกิ่งไหน
6. maze_solver ส่งความเร็วไปยัง cmd_vel ของหุ่นตัวเอง
7. Gazebo รับคำสั่งและหมุนล้อของหุ่นที่ถูกต้อง

หุ่นไม่ได้คุยกันตรงๆ ทุกอย่างผ่านตัวกลาง ถ้าตัวกลางไม่ทำงาน หุ่นจะหยุดรอที่ทางแยกและไม่เดาทางเอง

## Topic คืออะไร

Topic คือช่องสื่อสารของ ROS 2 คล้ายช่องวิทยุ

- publisher คือโปรแกรมที่ส่งข้อมูล
- subscriber คือโปรแกรมที่รับข้อมูล
- โปรแกรมที่ใช้ชื่อ topic เดียวกันจะสื่อสารกันได้

ตัวอย่าง maze_solver ส่งคำสั่งความเร็วไปให้ Gazebo:

~~~
maze_solver -> cmd_vel -> Gazebo DiffDrive -> ล้อหุ่น
~~~

ถ้าหุ่นสองตัวใช้ชื่อ cmd_vel เดียวกัน ทั้งคู่จะรับคำสั่งปนกัน จึงแบ่ง namespace:

~~~
/mbot1/cmd_vel  สำหรับ mBot1
/mbot2/cmd_vel  สำหรับ mBot2
~~~

Namespace คือชื่อโฟลเดอร์ที่วางอยู่หน้าชื่อ topic เช่น /mbot1 และ /mbot2

### ต้องสร้าง topic เองไหม

ไม่ต้อง Topic จะเกิดเองเมื่อ publisher หรือ subscriber เริ่มทำงาน

two_mbot2.launch.py ทำให้ครบแล้ว:

1. สร้างชื่อ sensor topics ใน URDF/Xacro
2. สร้าง bridge ระหว่าง Gazebo และ ROS 2
3. เปิด controller ใน namespace ที่ถูกต้อง

ถ้าเพิ่มเซ็นเซอร์ใหม่ภายหลัง ต้องแก้ครบ 3 จุด:

1. เพิ่ม sensor และชื่อ Gazebo topic ใน mbot2.urdf.xacro
2. เพิ่มชนิดข้อมูลใน bridge ของ two_mbot2.launch.py
3. เพิ่ม subscriber ใน mbot2_control/modules/sensors

## Topics สำคัญ

แทน <robot> ด้วย mbot1 หรือ mbot2

| Topic | ชนิดข้อมูล | หน้าที่ |
|---|---|---|
| /<robot>/cmd_vel | geometry_msgs/msg/Twist | คำสั่งเดินหน้าและเลี้ยว |
| /<robot>/odom | nav_msgs/msg/Odometry | ตำแหน่งและความเร็วจาก Gazebo |
| /<robot>/joint_states | sensor_msgs/msg/JointState | มุมล้อ เสมือน encoder |
| /<robot>/ultrasonic/scan | sensor_msgs/msg/LaserScan | ระยะด้านหน้าจาก Ultrasonic |
| /<robot>/imu | sensor_msgs/msg/Imu | การเร่งและการหมุนจาก IMU |
| /<robot>/quad_rgb_1/image ถึง 4/image | sensor_msgs/msg/Image | สีใต้หุ่นจาก Quad RGB |
| /<robot>/tf | tf2_msgs/msg/TFMessage | ตำแหน่งสัมพันธ์ของชิ้นส่วนหุ่น |

ดู topics ทั้งหมด:

~~~bash
source ~/ros2_ws/install/setup.bash
ros2 topic list
~~~

ดู Ultrasonic:

~~~bash
ros2 topic echo /mbot1/ultrasonic/scan
ros2 topic echo /mbot2/ultrasonic/scan
~~~

ดู ROS nodes:

~~~bash
ros2 node list
~~~

ในโหมดสองหุ่นควรเห็น:

~~~
/mbot1/maze_solver
/mbot1/robot_state_publisher
/mbot2/maze_solver
/mbot2/robot_state_publisher
/two_mbot2_bridge
~~~

## อธิบายคำสั่ง

### cd ~/ros2_ws

cd ย่อจาก change directory คือเปลี่ยนโฟลเดอร์ปัจจุบัน

เครื่องหมาย ~ หมายถึง home directory ของ Ubuntu ดังนั้น ~/ros2_ws คือ /home/knkzu/ros2_ws

### source /opt/ros/humble/setup.bash

โหลด environment ของ ROS 2 Humble เช่นคำสั่ง ros2, package paths และ library paths ต้องทำทุกครั้งที่เปิด terminal ใหม่ หากยังไม่ได้ใส่ไว้ใน ~/.bashrc

### source install/setup.bash

โหลด packages ที่เรา build เองใน workspace เช่น mbot2_control และ mbot2_description

### colcon build

colcon คือเครื่องมือ build ของ ROS 2

~~~bash
colcon build --packages-select mbot2_control mbot2_description
~~~

หมายถึง build เฉพาะสอง packages นี้ ไม่ต้อง build ทุก package ใน workspace

### --symlink-install

ปกติ colcon จะ copy ไฟล์ Python ไปไว้ใน install ทำให้แก้ source แล้วต้อง build ซ้ำจึงจะเห็นผล

--symlink-install ให้ install ชี้กลับมาที่ source ด้วย symbolic link จึงสะดวกกับการแก้โค้ด Python

แม้ใช้ option นี้ ก็ควร build และ restart launch ใหม่เมื่อแก้ไฟล์เหล่านี้:

- launch/*.launch.py
- urdf/*.xacro
- worlds/*.sdf
- package.xml
- setup.py

### ros2 launch

เริ่มหลาย ROS processes ตามแผนใน launch file

~~~bash
ros2 launch mbot2_description two_mbot2.launch.py
~~~

คำสั่งนี้ไม่ได้เปิดแค่หน้าต่าง Gazebo แต่ยังเปิด bridge, robot_state_publisher, spawn robot และ maze_solver ของ mBot1/mBot2 ด้วย

### ros2 run

เริ่มโปรแกรม ROS 2 หนึ่งตัว:

~~~bash
ros2 run mbot2_control maze_solver
~~~

เหมาะกับโหมดหุ่นเดี่ยว

หาก Gazebo หลายหุ่นเปิดอยู่แต่ไม่มี controller ให้รันแบบ namespace:

~~~bash
ros2 run mbot2_control maze_solver --ros-args -r __ns:=/mbot1
ros2 run mbot2_control maze_solver --ros-args -r __ns:=/mbot2

~~~
~~~bash รันสองตัวพร้อมกัน
source ~/ros2_ws/install/setup.bash
ros2 run mbot2_control maze_solver --ros-args -r __ns:=/mbot1 &
ros2 run mbot2_control maze_solver --ros-args -r __ns:=/mbot2 &

wait
~~~

--ros-args คือ options ของ ROS 2 และ -r __ns:=/mbot1 คือบอกให้ node อยู่ใต้ namespace /mbot1

ห้ามใช้คำสั่งสองบรรทัดนี้ซ้ำกับ two_mbot2.launch.py เพราะ launch เปิด controller ทั้งสองตัวให้อยู่แล้ว

### ros2 topic echo

แสดง messages ที่ไหลบน topic แบบสด:

~~~bash
ros2 topic echo /mbot1/ultrasonic/scan
~~~

กด Ctrl+C เพื่อหยุดดู

### ros2 topic pub

ส่งคำสั่งทดสอบเอง ตัวอย่างสั่ง mBot1 เดินตรง:

~~~bash
ros2 topic pub --once /mbot1/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.0}}"
~~~

อย่าส่งคำสั่งนี้พร้อม maze_solver เพราะทั้งสองจะส่งความเร็วให้หุ่นตัวเดียวกัน ควรหยุด controller ก่อนเมื่อจะบังคับมือ

## โครงสร้างโฟลเดอร์

~~~
~/ros2_ws/
├── src/                              repo นี้ (แก้ด้วย VS Code)
│   ├── CLAUDE.md, README.md, toRealbot.md, TestSim.md   เอกสารหลัก (ดูตารางด้านบน)
│   ├── docs/superpowers/             specs/ (ออกแบบ), plans/ (แผนแต่ละช่วง), deferred-minors.md
│   ├── mbot2_description/            โมเดลหุ่น, สนาม และ Gazebo launch
│   │   ├── launch/
│   │   │   ├── two_mbot2.launch.py    ฝูงหุ่น 1–5 ตัว + ตัวกลาง + controllers (ตัวหลัก)
│   │   │   ├── world_profiles.py      จุดวางหุ่นและค่าของแต่ละสนาม (เพิ่มสนามใหม่ที่นี่)
│   │   │   └── gz_sim.launch.py       หุ่นเดี่ยวแบบเดิม
│   │   ├── urdf/mbot2.urdf.xacro      โมเดล, sensors, Gazebo topics/plugins
│   │   ├── worlds/                    mbot2_seed7_maze, Map1_Walled, MapSwarm1, MapReal1 (+ รูปเฉลย)
│   │   ├── scripts/                   maze_gen.py / generate_maze_world.py (สร้างสนามมีวง),
│   │   │                              record_team.py / team_stats.py (บันทึกและสรุปผลซิม)
│   │   └── test/                      เทสต์ของสนามและตัวสรุปผล
│   └── mbot2_control/                 โค้ด Python ควบคุมหุ่น
│       ├── MULTI_ROBOT.md             พฤติกรรมทีมและผลทดสอบ
│       ├── test/                      เทสต์ (ไม่ต้องเปิด Gazebo)
│       └── mbot2_control/
│           ├── maze_solver.py         node ต่อหุ่นหนึ่งตัว (ประกอบจาก solver_parts/)
│           ├── solver_parts/          control_loop (state machine 10 Hz), junction_mapping,
│           │                          line_navigation, team_motion, config (ค่าจูนทั้งหมด)
│           ├── team_coordinator.py    node ตัวกลางของทีม (ROS wrapper บางๆ)
│           ├── coordinator_parts/     ตรรกะทีมล้วนๆ ไม่ import ROS (map_assignments, branch_routes,
│           │                          encounters, goal_state, goal_plan)
│           ├── team_map_view.py / map_view.py   ดูแผนที่ทีมในเทอร์มินัล
│           └── modules/               ตัวห่อเซนเซอร์ (quad_rgb_sensor, ultrasonic_sensor) และ encoder
├── build/                             colcon สร้าง: ห้ามแก้
├── install/                           colcon สร้าง: ห้ามแก้
└── log/                               log ของ colcon: ห้ามแก้
~~~

แก้โค้ดใน src เท่านั้น ห้ามแก้ `MapSwarm1.sdf` ด้วยมือ (สร้างใหม่ด้วย `generate_maze_world.py` จาก seed ในหัวไฟล์)

## ไฟล์ที่ต้องรู้

### mbot2_description/urdf/mbot2.urdf.xacro

โมเดลของหุ่น ประกอบด้วย chassis, ล้อ, CyberPi, Ultrasonic, Quad RGB และ Gazebo plugins

ไฟล์นี้รับ robot_namespace เช่น /mbot1 หรือ /mbot2 เพื่อสร้าง topics แยกกัน

### mbot2_description/launch/two_mbot2.launch.py

เป็นผู้จัดการระบบหลายหุ่น:

- เลือกสนามด้วย `world:=` และจำนวนหุ่นด้วย `robot_count:=` (จุดวางหุ่นของแต่ละสนามอยู่ใน `world_profiles.py`)
- สร้าง URDF แยก namespace
- spawn models ใน Gazebo
- เปิด robot_state_publisher
- เปิด `team_coordinator` (ตัวกลาง) และ maze_solver ของแต่ละตัว
- เปิด bridge ครบทุก topics

### mbot2_control/mbot2_control/maze_solver.py

เป็นสมองของหุ่นหนึ่งตัว (state machine ที่ทำงาน 10 ครั้ง/วินาที):

1. อ่าน Quad RGB เพื่อเดินตามเส้นดำ และสังเกตว่าถึงทางแยกหรือยัง
2. ที่ทางแยก: วิ่งผ่านเพื่อดูว่ามีกี่กิ่ง ถ้าไม่ชัดเจนก็หมุนสแกน แล้วถามตัวกลางว่าให้ไปกิ่งไหน
3. อ่าน Ultrasonic เพื่อหาสิ่งกีดขวาง: เจอกำแพงให้หมุนกลับตัว เจอหุ่นเพื่อนให้ตัดสินว่าใครหลีก
4. รายงานตำแหน่งและสิ่งที่เจอให้ตัวกลาง (`/maze_team/report`) และอ่านแผนที่ทีมกลับมา (`/maze_team/state`)
5. ส่งความเร็วออก cmd_vel

โค้ดแยกเป็นไฟล์ใน `solver_parts/` ค่าที่ลองปรับได้ทั้งหมดอยู่ใน `solver_parts/config.py` เช่น:

~~~python
OBSTACLE_STOP_DISTANCE_M = 0.25   # หยุดเมื่ออัลตราโซนิกเห็นสิ่งกีดขวางใกล้กว่านี้
SAME_LINE_LATERAL_M = 0.20        # เพื่อนห่างด้านข้างไม่เกินนี้ถือว่าอยู่เส้นเดียวกัน
PEER_WAIT_TURN_BACK_SECONDS = 15  # รอเพื่อนนานเกินนี้แล้วกลับตัว
~~~

### mbot2_control/mbot2_control/team_coordinator.py

ตัวกลางของทีม (มีตัวเดียว) รับรายงานจากหุ่นทุกตัว สร้างแผนที่ร่วม จองกิ่งที่ยังไม่สำรวจให้หุ่นแต่ละตัว
และเมื่อมีหุ่นเจอเป้าหมายก็วางเส้นทางสั้นที่สุดให้ตัวที่เหลือ ตรรกะอยู่ใน `coordinator_parts/` ซึ่งไม่ใช้ ROS จึงเทสต์ได้โดยไม่ต้องเปิดซิม

### modules/sensors/quad_rgb_sensor.py

รับข้อมูล Quad RGB สี่ตัว แล้วบอกว่าแต่ละจุดเป็นสีดำหรือไม่

### modules/sensors/ultrasonic_sensor.py

รับ ultrasonic/scan เก็บระยะล่าสุดใน distance_m และมี function obstacle_ahead(0.25)

### modules/utils/encoder.py

รับ joint_states แล้วเก็บมุมล้อซ้าย/ขวา ใช้ต่อยอดคำนวณระยะทางได้

## เปลี่ยนจำนวนหุ่น (1–5 ตัว)

ไม่ต้องแก้โค้ด ใส่ตัวเลือกตอน launch:

~~~bash
ros2 launch mbot2_description two_mbot2.launch.py world:=MapSwarm1 robot_count:=5
~~~

จุดวางหุ่น 5 จุดของแต่ละสนามกำหนดไว้ใน `mbot2_description/launch/world_profiles.py` (`PROFILES`) launch ตัดตามจำนวนที่ขอ
bridge วนสร้าง topics ของหุ่นทุกตัวให้อัตโนมัติ

**เพิ่มสนามใหม่:** เพิ่ม entry ใน `PROFILES` (จุดวาง 5 จุด + `junction_match_radius`) และวางไฟล์ `.sdf` ใน `worlds/`
ถ้าเป็นสนามที่มีวง ให้สร้างด้วย `python3 mbot2_description/scripts/generate_maze_world.py --seed N --name ชื่อ --out mbot2_description/worlds`
(seed เดียวกันได้สนามเดิมทุกครั้ง)

วางจุดเริ่มให้หุ่นไม่ซ้อนหรือชนกัน ถ้าหลายตัวใช้เส้นเดียวกัน Ultrasonic อาจพบหุ่นตัวข้างหน้าและสั่งหยุด ซึ่งเป็นพฤติกรรมที่ตั้งใจไว้

## หลังแก้โค้ด

1. Save ไฟล์ใน VS Code
2. กลับ terminal ที่ launch อยู่ กด Ctrl+C
3. build packages ที่เกี่ยวข้อง
4. source install/setup.bash
5. launch ใหม่

~~~bash
cd ~/ros2_ws
colcon build --packages-select mbot2_control mbot2_description --symlink-install
source install/setup.bash
ros2 launch mbot2_description two_mbot2.launch.py
~~~

## ปัญหาที่พบบ่อย

| อาการ | วิธีแก้ |
|---|---|
| Package not found | source ROS และ source install/setup.bash |
| แก้โค้ดแล้วไม่เปลี่ยน | build ใหม่, source ใหม่, restart launch |
| เห็นสองหุ่นแต่ไม่เดิน | ros2 node list ต้องเห็น maze_solver ของทั้งสองตัว |
| หุ่นขยับแปลก | อย่ารัน maze_solver ซ้ำ และอย่าส่ง topic pub ซ้อน |
| Gazebo render มีปัญหา | ลอง export LIBGL_ALWAYS_SOFTWARE=1 ก่อน launch |
| topics ปนกัน | ใช้ /mbot1/... หรือ /mbot2/... ให้ครบในโหมดหลายหุ่น |
| ผลซิมแปลกๆ หุ่นไปโผล่ที่ที่ไม่ควรอยู่ | มี Gazebo รอบก่อนค้างอยู่: `ps aux \| grep '[i]gn gazebo'` ต้องว่าง ถ้าไม่ว่างให้ `pkill -9 -f "ign gazebo"` แล้วรันใหม่ |
| แผนที่ทีมมีจุดที่ไม่ได้เจอจริง | เทสต์ `test_team_ros.py` ส่งรายงานปลอมใน domain เดียวกับซิม ให้รันซิมด้วย `ROS_DOMAIN_ID=37` |
| ซิมช้ามาก (หุ่น 3 ตัว) | ปกติ: ซิมเดินที่ราว 0.5–0.7 เท่าของเวลาจริง ใช้ `headless:=true` ให้เร็วขึ้น และดูเวลาจาก sim time |
| `WARN: Failed to create a bridge` | ไม่ใช่เรื่องเล็ก: ชื่อ topic ผิด (segment ห้ามขึ้นต้นด้วยตัวเลข) อ่าน WARN ทุกครั้ง |

## ลำดับการฝึกที่แนะนำ

1. รัน `robot_count:=1 world:=mbot2_seed7_maze` แล้วดู log ของ maze_solver ว่าเปลี่ยน state อย่างไร
2. ใช้ `ros2 run mbot2_control team_map_view` ดูแผนที่ที่หุ่นสร้างขึ้น
3. รัน `robot_count:=3` แล้วสังเกตว่าหุ่นแบ่งกิ่งกันอย่างไร (`ros2 topic echo /maze_team/decision`)
4. ลองสนามกำแพง `world:=Map1_Walled` แล้วสนามยากที่มีวง `world:=MapSwarm1 robot_count:=5`
5. อ่าน `mbot2_control/MULTI_ROBOT.md` และ `TestSim.md` เพื่อดูว่าเคยแก้อะไรและทำไม
6. อ่าน `toRealbot.md` เพื่อดูว่าส่วนไหนยังใช้กับหุ่นจริงไม่ได้ แล้วเลือกข้อมาทำต่อ
