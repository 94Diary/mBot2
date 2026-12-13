# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

# mBot2 Swarm Maze Exploration

## เป้าหมายโปรเจกต์
ฝูงหุ่น mBot2 (2–3 ตัว) สำรวจเขาวงกตแบบเดินตามเส้นพร้อมกัน แบ่งกันไปคนละกิ่ง จำกิ่งที่เป็นทางตันร่วมกัน และเมื่อตัวใดเจอเป้าหมาย ตัวอื่นจะมุ่งไปรวมกันที่จุดนั้น

**ข้อจำกัดที่สำคัญที่สุดคือโค้ดต้องเอาไปรันบน mBot2 จริงได้** ไม่ใช่ใช้ได้แค่ในซิม
- ใช้ได้เฉพาะเซนเซอร์ที่ mBot2 จริงมี: อัลตราโซนิกจุดเดียว, IMU, Quad RGB 4 จุดใต้ท้อง, encoder ล้อ **ห้ามเพิ่ม LiDAR** หรือออกแบบให้ต้องพึ่ง SLAM ที่ใช้ LiDAR
- ห้ามโหลดแผนที่เขาวงกตไว้ล่วงหน้า ข้อมูลทางแยกต้องสร้างจากสิ่งที่หุ่นสังเกตเห็นเท่านั้น
- ในซิมตอนนี้ใช้ Gazebo ground truth (`use_ground_truth:=true`, topic `/world/<world>/dynamic_pose/info`) แทนการระบุตำแหน่ง เพราะ odom คลาดมากหลังเลี้ยว ส่วนนี้**ใช้กับหุ่นจริงไม่ได้** เวลาออกแบบต้องคิดไว้ว่าจะเอาอะไรมาแทน
- เป้าหมายในซิมคือหุ่นต้องถึงเส้นชัย ส่วนเรื่องที่ซิมต่างจากหุ่นจริงหรือต้องแก้ก่อนขึ้นหุ่นจริง **ให้จดลง `toRealbot.md` ทุกงาน** (แบ่งเป็น "ต้องรู้" และ "ต้องแก้แน่ๆ")

## Environment (ห้ามแนะนำอะไรที่ไม่ตรงกับนี้)
- Windows 11 + WSL2 Ubuntu 22.04, **ROS 2 Humble**
- **Gazebo Sim Fortress** (v6.x): ใช้คำสั่ง `ign gazebo` ไม่ใช่ `gazebo` หรือ `gz`; ชื่อ plugin เป็น `libignition-gazebo-*-system.so`; ข้อความใน bridge ใช้ `ignition.msgs.*`
- บน WSLg ต้องตั้ง `LIBGL_ALWAYS_SOFTWARE=1` (ใส่ไว้ใน `~/.bashrc` แล้ว) ถ้าไม่ตั้ง Gazebo จะ crash หรือ `ogre2` จะล้มในโหมด headless
- Git: https://github.com/94Diary/mBot2.git (repo อยู่ที่ `~/ros2_ws/src`) ทำงานเป็นทีมผ่าน feature branch + PR; GitHub Desktop ใช้กับ WSL ไม่ได้

## คำสั่ง
```bash
cd ~/ros2_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select mbot2_control mbot2_description --symlink-install
source install/setup.bash

# หลายหุ่น (ตัวหลัก): Gazebo + bridge + team_coordinator + maze_solver ทุกตัว
ros2 launch mbot2_description two_mbot2.launch.py            # world:=mbot2_seed7_maze (ง่าย, ค่าเริ่มต้น) | Map1_Walled (กลาง, มีกำแพง) | MapSwarm1 (ยาก, มีวง 2 เป้า) | MapReal1 (สนามเล็กสำหรับหุ่นจริง)
#   robot_count:=1..5          ไม่ใส่ = จำนวนที่แนะนำของสนาม (seed7 3, Map1_Walled 4, MapSwarm1 5, MapReal1 2)
#   goal_count:=N              จำนวนเป้าหมาย (ไม่ใส่ = ใช้ค่าของสนามใน world_profiles.py: MapSwarm1 = 2, ที่เหลือ = 1)
#   start_controllers:=false  เปิดแค่ซิม ไม่เปิดตัวควบคุม
#   headless:=true            ไม่เปิดหน้าต่าง 3D

# หุ่นเดี่ยว (โหมดเก่า, world = simple_branch_maze, ไม่มีทีม)
ros2 launch mbot2_description gz_sim.launch.py
ros2 run mbot2_control maze_solver

# ดูการตัดสินใจของทีม
ros2 topic echo /maze_team/decision   # หรือ /maze_team/state, /maze_team/report, /mbot1/trail
ros2 run mbot2_control team_map_view  # แผนที่ทีมเป็นตัวอักษรในเทอร์มินัล (กด 1-5 ดูทางที่หุ่นเดิน, q ออก)
```

เทสต์ (อยู่ใน `mbot2_control/test/`):
```bash
colcon test --packages-select mbot2_control && colcon test-result --verbose
# รันเร็ว/รันตัวเดียว (ต้อง source /opt/ros/humble/setup.bash ก่อน)
cd ~/ros2_ws/src/mbot2_control && python3 -m pytest test/test_team_coordinator.py -k distinct
```
- `test_team_coordinator.py` ทดสอบ `TeamLedger` ล้วนๆ โดยไม่ต้องใช้ ROS; `test_team_ros.py` ทดสอบผ่าน topic จริงโดยไม่ต้องเปิด Gazebo; ที่เหลือคือ lint (flake8/pep257/copyright)
- `test_team_goal_plan.py` ทดสอบช่วงสำรวจหาทางลัดและเส้นทางไปเป้าหมาย (`goal_plans`)
- `test_junction_scan.py` ทดสอบ `maze_solver` จริงบนพื้นจำลอง (`FloorHarness`) โดยไม่ต้องเปิด Gazebo: ใช้เทสต์เป็นตัวพิสูจน์พฤติกรรมของหุ่นก่อนลงซิม
- ณ 2026-12-10 เทสต์ทั้งหมดผ่าน (mbot2_control 382 ผ่าน 1 ข้าม ไม่นับ `test_team_ros.py`, mbot2_description 70 ผ่าน) ยกเว้น `test_pep257` ที่ล้มอยู่ก่อนแล้วจากไฟล์เก่า (เช่น `modules/__init__.py`) ใช้ `-k "not pep257"` ข้ามได้
- **`test_team_ros.py` ส่งรายงานปลอมใน topic จริง** ถ้าเปิดซิมอยู่ใน ROS domain เดียวกัน แผนที่ทีมของซิมจะเสีย ให้รันซิมด้วย `ROS_DOMAIN_ID` อื่น หรือปิดซิมก่อนรันเทสต์ (ที่ผ่านมาซิมใช้ `ROS_DOMAIN_ID=37` เสมอ ส่วนเทสต์ใช้ domain 0)

เมื่อแก้ launch, xacro, `.sdf`, `package.xml` หรือ `setup.py` ต้อง build ใหม่และสั่ง launch ใหม่ แม้จะใช้ `--symlink-install` ก็ตาม

### รันซิมแบบวัดผล (ใช้ซ้ำได้ ไม่ต้องนั่งดู)
```bash
export LIBGL_ALWAYS_SOFTWARE=1 ROS_DOMAIN_ID=37          # domain 37 กันชนกับเทสต์ (domain 0)
ps aux | grep '[i]gn gazebo'                              # ต้องว่าง ถ้ามี Gazebo ค้างอยู่ให้ pkill ก่อน ไม่งั้นข้อมูลปนกัน
ros2 launch mbot2_description two_mbot2.launch.py world:=MapSwarm1 robot_count:=5 headless:=true > launch.log 2>&1 &
python3 ~/ros2_ws/src/mbot2_description/scripts/record_team.py team.jsonl 3   # Ctrl+C แล้วได้ team.summary.json (เวลาถึงเป้าเป็น sim time)
```
- ซิม 5 ตัวบน MapSwarm1 เดินที่ประมาณ 0.22–0.26 เท่าของเวลาจริง (RTF) จึงใช้เวลาจริงราว 40–50 นาทีต่อรอบ (3 ตัวบน MapLoop1 เดิม 0.5–0.7) ให้ดูผลจาก **sim time** ใน `team.summary.json` ไม่ใช่นาฬิกา
- ต้องมีตัวหยุดอัตโนมัติ (หยุดเมื่อทุกตัวถึงเป้า หรือไม่มีหุ่นตัวไหนขยับเกิน 0.4 ม. ใน 180 วินาทีของซิม) ไม่งั้นซิมจะวิ่งต่อไปเปล่าๆ; สคริปต์ช่วยรัน (`sim_p2.sh`, `stop_when_done.py`, `stop_sim.sh`) อยู่ในเครื่องผู้พัฒนาที่ `~/claude_check_ws/` **ยังไม่อยู่ใน repo**
- ผลทดสอบทุกรอบของ 2026-12-07 ถึง 08 (ทำอะไร ผลก่อน/หลัง ทำไมผ่านหรือติด) อยู่ที่ `TestSim.md`

## สถานะงานล่าสุด (อัปเดต 2026-12-10)
แผนใหญ่: `docs/superpowers/specs/2026-12-06-fast-swarm-loop-maze-design.md` (ช่วง 1–2 เสร็จ, ช่วง 3 เสร็จบางส่วน, ช่วง 4 = รองรับวงในตัวกลางให้ครบ ยังไม่ทำ) ประวัติงานรายวันแบบละเอียดอยู่ที่ `docs/status_history.md`
- **ทำงานได้แล้วในซิม:** ทีมแบ่งกิ่งด้วยระบบภารกิจ (ตัวนำออกก่อน ตัวอื่นรอรับภารกิจ), แผนที่ร่วมที่ตัวกลาง, หลายเป้าหมาย (`goal_count`), ช่วงหาทางลัด 10 วินาทีแล้วเดินตามแผนไปเป้า (`goal_plans`) พร้อมเลี้ยวแบบวิ่งโค้ง (`ROUTE_ARC`), กู้เส้นหาย, กฎสวนกัน (`_should_turn_back`) ผลล่าสุด p41–p42: ทุกสนามถึงเป้าครบ
- **ยืนยันในซิมแล้ว (p41–p42, 10 ธ.ค.):** หลบเข้ากิ่งข้างตอนสวนกัน (`_begin_dodge`, ไม่หลบเข้ากิ่งทางตันสั้น `DODGE_MIN_ARM_M`), กลับตัวเพื่อภารกิจครั้งเดียวต่อแยก, แผนไปเป้าจากเส้นที่หุ่นอยู่จริง (`_leg_near`), กลับตัวใกล้แยกแล้วจับแยกเดิมได้ (`_center_back_on`), เลี้ยวโค้งที่แยก/มุมที่ทีมรู้แล้วโดยไม่หยุดจัดตัว (`_arc_round_known`) ผล p42: MapSwarm1 5/5 ที่ sim 635.9, Map1_Walled 4/4 ที่ 827.4; p41: MapReal1 2/2, seed7 3/3
- **ยังค้าง:** หลุดเส้นตอนเลี้ยวที่มุม, สแกนหลอกที่เหลือ, ลิงก์แผนที่ขัดกัน (`map link ignored`), ช่วง 4, และการหาตำแหน่งเองแทน Gazebo ground truth (ต้องทำก่อนขึ้นหุ่นจริง ดู `toRealbot.md` ข้อ 1); `backing_out` ยังไม่เคยเกิดในซิม
- เอกสารที่ควรอ่านตามลำดับ: `README.md` → `mbot2_control/MULTI_ROBOT.md` (พฤติกรรมทีม ทุกการแก้มีหัวข้อของตัวเอง) → `toRealbot.md` → `TestSim.md` (ผลซิมทุกรอบ) → `docs/superpowers/` → `docs/status_history.md`

## สถาปัตยกรรม

### `mbot2_description/` (ament_cmake): โมเดล, world และ launch
- `urdf/mbot2.urdf.xacro` คือไฟล์เดียวที่นิยามหุ่นทั้งตัว รวมเซนเซอร์และ Gazebo plugin โดยรับ arg `robot_namespace` เพื่อใส่ prefix ให้ทุก Gazebo topic
- `launch/two_mbot2.launch.py`: เลือกสนามด้วย `world:=` และจำนวนหุ่นด้วย `robot_count:=` (1–5); ตำแหน่งเริ่มต้นของหุ่นแต่ละสนามอยู่ใน `launch/world_profiles.py` (`spawns_for()` ตัดตามจำนวน); ส่งพารามิเตอร์ให้ `maze_solver` ของแต่ละตัว (`world_name`, `junction_color`, `goal_color`, spawn pose); controller แต่ละตัวเริ่มห่างกัน 8 วินาที (ตัวหน้าเริ่มก่อน); bridge ตัวเดียวสร้างจาก `bridge_arguments()` ครบทุกตัว
- สนามแบบมีวงสร้างด้วย `scripts/generate_maze_world.py` (ใช้ `scripts/maze_gen.py` ซึ่งไม่ import ROS; เทสต์ที่ `test/test_maze_gen.py`) ห้ามแก้ `MapLoop1.sdf`/`MapSwarm1.sdf` ด้วยมือ ให้สร้างใหม่จาก seed ในหัวไฟล์ (เทสต์เช็คว่าไฟล์ตรงกับ seed; `--goals 2` เพิ่มเป้าที่สองที่แถวล่างสุด); `scripts/record_team.py OUT.jsonl` บันทึก topic ทีมแล้วสรุปเวลาถึงเป้าหมายเป็น sim time
- launch หลายหุ่นอ่านชื่อ world จาก `<world name>` ในไฟล์ `.sdf` เอง (`world_profiles.gazebo_world_name`) เพิ่มสนามใหม่ให้เพิ่ม entry ใน `PROFILES` (จุดวาง 5 จุด + `junction_match_radius`); หุ่นเดี่ยว (`gz_sim.launch.py`) ยังเขียน `simple_branch_maze` ตายตัว
- สีบนพื้นแต่ละ world ไม่เหมือนกัน: `simple_branch_maze` ใช้แยก=เหลือง เป้าหมาย=เขียว (ค่าเริ่มต้นของ node) ส่วน `mbot2_seed7_maze` แยกเป็นเส้นดำล้วน (`junction_color: 'black'`: หุ่นหยุดเมื่อตัวนอกเห็นเส้น แล้วหมุนสแกนหากิ่ง) เป้าหมาย=พื้นที่สีแดง 0.30×0.90 ม. ที่หุ่นทุกตัวต้องเข้าไปจอด (ตั้งผ่าน launch) เส้นทางเป็นสีดำ และกล่องเริ่มต้นเป็นสีน้ำเงิน

### `mbot2_control/` (ament_python): ตัวควบคุม
- `maze_solver.py` คือ node หนึ่งตัวต่อหุ่น โค้ดแยกเป็น mixin ใน `solver_parts/` (`control_loop.py` = state machine ที่ทำงาน 10 Hz, `junction_mapping.py`, `line_navigation.py`, `team_motion.py`) สถานะและค่าที่ใช้ปรับจูนอยู่ใน `solver_parts/config.py` (`SEARCH`, `FOLLOW`, `APPROACH_JUNCTION`, `TURNING`, `RETURNING`, `YIELDING*`, `GOAL_REACHED` …) หุ่นเดินตามเส้นดำ ตรวจทางแยกด้วยสีแยก แล้วเก็บ breadcrumb stack ไว้ในเครื่องตัวเอง (`self.junctions`) เพื่อย้อนกลับเมื่อเจอทางตัน คล้ายแนวคิด Trémaux
- `team_coordinator.py` คือ node กลางตัวเดียว ตรรกะการตัดสินใจทั้งหมดอยู่ในคลาส `TeamLedger` ที่ประกอบจาก mixin ใน `coordinator_parts/` (`map_assignments`, `branch_routes`, `encounters`, `goal_state`, `goal_plan`) ซึ่ง**ไม่มี import ของ ROS** เพื่อให้ unit test ได้ ส่วน `TeamCoordinator` เป็นแค่ ROS wrapper บางๆ (ไฟล์ใน `coordinator_parts/` ห้าม import rclpy)
- `modules/sensors/` (`QuadRGBArray`, `UltrasonicSensor`) และ `modules/utils/encoder.py` เป็นตัวห่อ subscriber ที่ `maze_solver` สร้างขึ้นมาใช้
- เมื่อเพิ่ม node ใหม่ ต้องเพิ่ม entry point ใน `setup.py` → `console_scripts`

### โปรโตคอลของทีม (JSON ใน `std_msgs/String`)
- หุ่น → `/maze_team/report` มี field `type` เป็น `POSE` | `NODE` | `BRANCH_REQUEST` | `BLOCKED` | `RETRY_BRANCH` | `CANCEL_BRANCH` | `RELEASE_BRANCH` | `ROUTE_STEP` | `GOAL` (และ `HEAD_ON`/`HIDDEN` เมื่อเปิด `head_on_hiding`)
- coordinator → `/maze_team/decision` (กิ่งที่เลือกให้แต่ละ `request_id`) และ `/maze_team/state` (snapshot ทุก 0.5 วินาที: robots, junctions, goal) ทั้งสอง topic ใช้ QoS แบบ RELIABLE + TRANSIENT_LOCAL ฝั่ง subscriber ต้องตั้ง QoS ให้ตรงกัน
- ทางแยกแยกด้วยตำแหน่ง (`junction_match_radius` ตั้งต่อสนามใน `world_profiles.py`: Map1_Walled/MapSwarm1 = 0.2 ม., seed7 = 0.25 ม.; ค่าเริ่มต้นของ node 1 ม.) และกิ่งแบ่งเป็น 4 ทิศ 90° (`direction_key`) ซึ่งเหมาะกับ maze ที่ทุกกิ่งตั้งฉากกัน จุด `DEAD_END` ไม่ถูกรวมกับจุดชนิดอื่น
- หลังเจอเป้าหมาย: หุ่นทุกตัวสำรวจหาทางลัด `shortcut_explore_seconds` (10 วินาที ตั้งแต่ 2026-12-09 เดิม 20 ตามนาฬิกา ROS ของตัวกลาง: launch ตั้ง `use_sim_time` จึงเป็น sim time) แล้วตัวกลางวางเส้นทางสั้นที่สุดบนแผนที่รวมให้แต่ละตัว (`goal_plans` ใน `/maze_team/state`) หุ่นเดินตามโดยไม่ถามที่แยก และส่ง `ROUTE_STEP` ทุกจุดที่ผ่าน; แยกที่ไม่อยู่ในแผนแต่จุดถัดไปอยู่ตรงหน้าจะวิ่งผ่านไม่สแกน (`_pass_unplanned_node`)
- **กล่องเริ่มและพื้นที่เป้าหมายทุกสนามจุหุ่นได้ 5 ตัว (2026-12-09):** กล่องเริ่มยาว 1.25–1.30 ม. มีเส้นนำเข้าวิ่งตลอดกล่อง หุ่นทุกตัวเริ่มบนเส้น; พื้นที่เป้าหมายยาว 1.22–1.35 ม. มีเส้นจอดวิ่งตลอดแผ่น หุ่นตัวแรกจอดสุดเส้น ตัวอื่นต่อคิวห่าง 0.10 ม. (`GOAL_PARK_GAP_M`) ระยะต่อตัว ~0.26 ม. เทสต์ `test_world_profiles.py` ตรวจทุกสนามใน `PROFILES` (เพิ่มสนามใหม่ต้องผ่านเทสต์นี้ด้วย)
- **สนามทดสอบมี 3 สนาม 3 ระดับ (ตั้งแต่ 2026-12-09; ลบ Map1, Map2, MapLoop1 แล้ว ไฟล์สำรองอยู่ที่ `~/claude_check_ws/removed_worlds_20261209` ในเครื่องผู้พัฒนา ผลเก่าของสนามเหล่านั้นยังอยู่ใน `TestSim.md`):**
  ง่าย = `mbot2_seed7_maze` (เส้น เป้า 1), กลาง = `Map1_Walled` (เส้น + กำแพงเลยจุดต่อไป 0.18 ม. ทุกจุด เป้า 1), ยาก = `MapSwarm1` (เส้น เป้า 2 มีวง) สนามเส้นมีกำแพงเตี้ยแค่ที่ปลายทางตัน (ตั้งใจเก็บไว้) และ `MapReal1` (seed 223 กริด 5×5 ใช้พื้นที่ ~4.5 × 1.8 ม. วิธีติดเทปอยู่ที่ `docs/MapReal1_build.md`) สำหรับเอาไปทำสนามจริง; จำนวนหุ่นที่แนะนำของแต่ละสนามอยู่ที่ key `robots` ใน `PROFILES`
- seed7 และ Map1_Walled เป็นเขาวงกตแบบต้นไม้ (ไม่มีวง) ระหว่างสองจุดมีทางเดียว ส่วน `MapSwarm1` (สร้างด้วย `generate_maze_world.py --seed 94 --size 12 --loops 4 --goals 2`, กริด 12×12, เป้า 2 จุดคนละมุม: ขวาบนยื่นไปตะวันออก และซ้ายล่างยื่นลงใต้) มีวง 4 จุด (โค้ดยังรองรับวงไม่ครบ จนกว่าจะจบช่วง 4 ของ `docs/superpowers/specs/2026-12-06-fast-swarm-loop-maze-design.md`)
- ถ้า coordinator ไม่ทำงาน หุ่นจะหยุดรอที่ทางแยก ไม่เดาทางเอง หุ่นที่เจอกันบนเส้นแคบจะหลีกทางให้กันผ่าน state `YIELD_*` (ใช้ตำแหน่งเพื่อนจาก `/maze_team/state`)
- **สวนกันบนเส้นเดียวแล้วใครกลับตัว** (`_should_turn_back` ใน `solver_parts/team_motion.py`) ตัดสินตามลำดับ: `dead_end_behind` (ตัวที่เพิ่งออกจากทางตันห้ามกลับตัว ตัวอื่นต้องกลับให้) → `blocked_behind` → `returning` → ลำดับ `route_order` POSE ของหุ่นมี field `dead_end_behind`, `backing_out` (ขอให้ตัวข้างหลังกลับตัวก่อน 1.5 วินาที ต่อกันเป็นทอดได้) และ `dodging_for` (กำลังหลบเข้ากิ่งให้ใคร: ตัวนั้นไม่กลับตัวและรอได้ 60 วินาที, 2026-12-13) ซึ่ง coordinator ส่งต่อใน `/maze_team/state`
- "อยู่บนเส้นเดียวกัน" นับเมื่อห่างด้านข้างไม่เกิน `SAME_LINE_LATERAL_M` = 0.20 ม. (เส้นขนานของ MapLoop1 ห่าง 0.40 ม. ห้ามตั้งค่านี้เกินครึ่งหนึ่งของระยะนั้น ไม่งั้นหุ่นบนเส้นข้างๆ ถูกนับเป็นสวนกันแล้วเกิด deadlock)
- รายละเอียดพฤติกรรมและผลทดสอบดูที่ `mbot2_control/MULTI_ROBOT.md`

### Topics ของหุ่นแต่ละตัว (อยู่ใต้ `/<robot>/`)
`cmd_vel`, `odom`, `joint_states`, `tf`, `imu`, `ultrasonic/scan` (`LaserScan` ใช้แค่ `ranges[0]`), `quad_rgb_1..4/image` (กล้อง 1×1 พิกเซล), `trail`

## บั๊กที่เคยเจอและวิธีแก้ที่ใช้แล้ว (อย่าเสนอวิธีอื่นถ้าไม่จำเป็น)
1. `robot_state_publisher` ขึ้น "Unable to parse robot_description as yaml" แก้ด้วย `ParameterValue(Command(...), value_type=str)`
2. ของที่วางผ่าน GUI ของ Gazebo จะหายเมื่อปิดโปรแกรม และ Fortress ไม่มีปุ่ม scale ให้แก้ในไฟล์ `.sdf` โดยตรงเท่านั้น
3. `<camera>` ใน Fortress ต้องตั้ง `<clip><far>` ≥ 0.1 ถ้าตั้งต่ำกว่านี้ SDF ทั้งไฟล์จะ parse ไม่ผ่านและ spawn หุ่นไม่ได้ (Quad RGB ตั้งไว้ที่ 0.15)
4. `<include><uri>` แบบ relative ใน world จะเทียบกับ CWD ไม่ใช่ตำแหน่งไฟล์ world แก้โดยให้ launch ตั้ง `SDF_PATH` ชี้ไป `worlds/` ก่อน include gz_sim
5. segment ของชื่อ topic ห้ามขึ้นต้นด้วยตัวเลข (`/quad_rgb/1/image` ผิด) ฝั่ง `ros_gz_bridge` จะขึ้นแค่ `WARN: Failed to create a bridge` ซึ่งดูไม่เหมือน error ต้องอ่าน WARN ด้วยทุกครั้ง
6. ซิมที่ปิดไม่สะอาดทิ้ง `ign gazebo` ค้างไว้ แล้วรอบถัดไปใช้โลกและหุ่นชื่อเดียวกัน ทำให้ `/clock` และเซนเซอร์ปนกัน ผลรอบนั้นใช้ไม่ได้ ก่อนและหลังรันซิมทุกครั้งต้องเช็ค `ps aux | grep '[i]gn gazebo'` ว่าว่าง
7. Fortress ส่ง `joint_states` ทุก step ฟิสิกส์ (~650 ข้อความ/วินาที/หุ่น) แก้ด้วยการไม่ subscribe ใน `maze_solver` (`use_wheel_encoder:=false`) ไม่ใช่การลด rate ที่ฝั่ง Gazebo (JointStatePublisher ใน Fortress ไม่มี `update_rate`)
8. อย่าสั่ง `pkill` แบบ inline ในคำสั่งเดียวกับที่รัน launch ต่อ: pattern อาจฆ่า shell ตัวเอง (exit code 9) ให้แยกเป็นสคริปต์ปิดซิม
9. อย่าเดาว่า "หุ่นหยุดนิ่งทั้งทีม" คือบั๊กเดียว: ดูใน `team.jsonl` ว่าแต่ละตัวอยู่ state อะไร ไล่ลำดับเหตุการณ์ก่อน (เคสจริง `run_p8` เป็นห่วงโซ่ของ 4 สาเหตุ ดู `TestSim.md` ของ 8 ธ.ค. รอบ 1)

## เกี่ยวกับผู้ใช้
ผู้ใช้เป็นมือใหม่ ให้อธิบายเป็นภาษาไทยทีละขั้นโดยไม่ข้ามขั้นตอน และเตือนเรื่อง `source install/setup.bash` ที่ต้องรันในทุกเทอร์มินัลใหม่
