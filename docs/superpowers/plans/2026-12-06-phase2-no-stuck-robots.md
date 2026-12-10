# ช่วง 2: ไม่ให้หุ่นค้างหรือยืนว่าง — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** แก้สองสาเหตุที่ทำให้หุ่นค้าง/ทั้งทีมยืนรอบน MapLoop1 ตามหลักฐานจากรอบซิมช่วง 1

**Architecture:** แก้ที่ต้นเหตุสองจุด (1) ตัวหุ่น: เจอกำแพงแล้วหมุนกลับตัวอยู่กับที่ แทนการถอยหลังตามเวลา
(2) ตัวกลาง: เมื่อไม่เหลืองานปกติแต่ยังไม่เจอเป้าหมาย ให้นับ "กิ่งที่ไม่รู้ปลายทาง" เป็นงานสำรอง

**Tech Stack:** Python 3.10, ROS 2 Humble (rclpy), unittest/pytest

**Spec:** `docs/superpowers/specs/2026-12-06-fast-swarm-loop-maze-design.md` (ช่วง 2)

## หลักฐานที่ใช้ตัดสิน (จาก `~/claude_check_ws/run_loop1_*`)

- **B (ค้างถาวร):** `run_loop1_smoke1` วินาที 60–69: เลี้ยวเหนือจากแยก (-1.4, -0.6) เข้ากิ่งทางตันยาว 40 ซม.
  อัลตราโซนิกเห็นกำแพงหลังวิ่ง ~5 ซม. → `REVERSING` 1.5 วินาที × 0.22 ม./วินาที ≈ 33 ซม. → ถอยเลยแยกไปอยู่ที่ y≈-0.77
  ซึ่งไม่มีเส้น → หมุนหาเส้น (เซนเซอร์กวาดรัศมี ~10 ซม.) ไม่ถึงเส้นที่ y=-0.6 → `line_search_given_up`
  เกิดซ้ำทุกครั้งในรอบหุ่นตัวเดียว (`run_loop1_recorder_check`)
- **C (ทั้งทีมยืนรอ):** `run_loop1_B2ms_clean` วินาที ~160 เป็นต้นไป: ทุกตัวได้ `WAIT_FOR_FRONTIER` ซ้ำ
  ทั้งที่ยังไม่เจอเป้าหมาย snapshot ที่วินาที 199: ไม่มีกิ่งไหนผ่าน `_is_task` เลย แต่ยังมี
  J6 กิ่ง S (`leads_to` None, `arrived_by` [mbot2], ไม่มี `observed_exit`) และ CORNER J19 กิ่ง W (`leads_to` None)
  คือกิ่งที่แผนที่ไม่รู้ปลายทาง แต่ไม่ถูกนับเป็นงาน
- **ไม่ทำในช่วงนี้ (มีหลักฐานว่าไม่ใช่ปัญหาหลัก):**
  - E: ขากลับหมุนสแกนแค่ 1–2 ครั้งต่อรอบ (ใช้แผนที่ทีมแทน) สิ่งที่ช้าคือการหยุด หมุน จัดเข้าเส้นใหม่ทุกจุด → ช่วง 3 (D)
  - F: บน MapLoop1 mbot3 ออกตัววินาทีที่ 13–17 และแยกไปคนละทางตั้งแต่ทางแยกแรก
  - A: ต่อแถวไม่เลิก เกิดตามหลัง B/C (ตัวหน้าค้าง) แก้ B/C แล้ววัดใหม่ก่อนตัดสิน

## Global Constraints

- ใช้ได้กับหุ่นจริง: ห้ามพึ่งตำแหน่ง Gazebo ในตรรกะใหม่ ห้ามถอยหลังไกล (หุ่นไม่มีเซนเซอร์หลัง)
- ไฟล์ใน `coordinator_parts/` ห้าม import rclpy
- เทสต์เดิมต้องผ่านทั้งหมด (ยกเว้น `test_pep257` ที่ล้มอยู่ก่อนแล้ว)
- จด `toRealbot.md` ทุกงาน; วัดผลด้วย `record_team.py OUT.jsonl N` บน MapLoop1 (sim time)

## Review Focus

- งานสำรองต้องไม่ส่งหุ่นตามหลังเพื่อนที่กำลังวิ่งอยู่บนกิ่งนั้นเอง → `test_fallback_skips_arm_a_live_robot_is_on`
- ถ้ายังมีงานปกติ ต้องเลือกงานปกติก่อนเสมอ → `test_regular_task_beats_fallback`
- หลังเจอเป้าหมายแล้ว งานสำรองต้องไม่ทำให้หุ่นออกสำรวจต่อ → `test_no_fallback_after_goal`
- เจอกำแพงตอนมีเพื่อนอยู่ข้างหลัง ต้องยังหมุนกลับตัวได้ (ไม่ถอย) → `test_wall_with_peer_behind_turns_in_place`
- กิ่งที่ถูกบล็อกหรือถูกซ่อน (`hidden_by`) ต้องไม่ใช่งานสำรอง → `test_blocked_or_hidden_arm_is_not_fallback`

---

### Task 1: เจอกำแพงแล้วหมุนกลับตัวอยู่กับที่

**Files:**
- Modify: `mbot2_control/mbot2_control/solver_parts/control_loop.py:516-526`
- Test: `mbot2_control/test/test_line_recovery.py`

- [x] **Step 1: เทสต์ที่ล้ม**: `test_wall_ahead_turns_in_place_without_reversing` (หุ่นใน FOLLOW เห็นเส้น,
  `ultrasonic.distance_m = 0.2`, ไม่มีทีม): tick จน state ไม่ใช่ TURNING หรือครบ 200 tick →
  ทุกคำสั่งที่ส่ง `linear.x >= 0`, เคยเข้า `TURNING` ด้วย `turn_kind == 'UTURN'`, ไม่เคยเข้า `REVERSING`
  และ `test_wall_with_peer_behind_turns_in_place` (เปิดทีม มีเพื่อนข้างหลัง) ผลเหมือนกัน
- [x] **Step 2:** รันให้ล้ม (`REVERSING` ส่ง `linear.x < 0`)
- [x] **Step 3:** ที่ทางแยก `else: self._change_state(REVERSING)` เปลี่ยนเป็น `_start_turn(math.pi, RETURNING, 'UTURN')`
  ทุกกรณี; ข้อความ log เป็น `'เจอกำแพง: หมุนกลับตัวอยู่กับที่ แล้วตามเส้นย้อน'`; คงโค้ด state `REVERSING` ไว้
  (ไม่มีทางเข้าแล้ว แต่ไม่ลบเพื่อไม่แตะส่วนอื่นในช่วงนี้)
- [x] **Step 4:** รัน `test_line_recovery.py` และ `test_junction_scan.py` ผ่าน
- [x] **Step 5:** commit

### Task 2: งานสำรองเมื่อแผนที่ไม่เหลืองานปกติ

**Files:**
- Modify: `mbot2_control/mbot2_control/coordinator_parts/map_assignments.py` (เพิ่ม `_is_fallback_task`)
- Modify: `mbot2_control/mbot2_control/coordinator_parts/branch_routes.py` (`_exploration_choices`)
- Modify: `mbot2_control/mbot2_control/solver_parts/line_navigation.py:199` (ข้อความของเหตุผลใหม่)
- Test: `mbot2_control/test/test_team_frontier.py`

**Interfaces:**
- Produces: `_is_fallback_task(node, key, robot, now) -> bool` จริงเมื่อ: `node['kind']` เป็น `JUNCTION` หรือ `CORNER`,
  กิ่งไม่ `BLOCKED`, `leads_to` เป็น None, `hidden_by` เป็น None, ไม่มีเจ้าของที่ยัง live (ยกเว้น robot เอง),
  ไม่ผ่าน `_is_task` (ไม่ใช่งานปกติ) และไม่มีหุ่นตัวอื่นที่ยัง live ซึ่ง `trails[other] == (node['id'], key)`
  (หุ่นตัวนั้นกำลังวิ่งอยู่บนกิ่งนี้)
- เหตุผลใหม่ใน decision: `'TOWARD_UNKNOWN_END'` (ไปที่กิ่งที่แผนที่ยังไม่รู้ปลายทาง)

- [x] **Step 1: เทสต์ที่ล้ม** (ใน `TeamFrontierTest`):
  - `test_lost_link_arm_is_fallback_work`: START—J2—J4 ต่อกัน, J4 มีกิ่ง S ที่ `arrived_by=['mbot2']`, `leads_to` None
    ไม่มีงานอื่น → `ask('mbot1', J2, ...)` ได้ `reason == 'TOWARD_UNKNOWN_END'` และทิศไปทาง J4
  - `test_corner_open_arm_is_fallback_work`: J2—C(CORNER) ต่อกัน, C มีกิ่งออกที่ `leads_to` None → ไปทาง C
  - `test_fallback_skips_arm_a_live_robot_is_on`: เหมือนข้อแรกแต่ `trails['mbot2'] = (J4, S)` และ mbot2 live
    → `WAIT_FOR_FRONTIER`
  - `test_regular_task_beats_fallback`: มีทั้งงานปกติและงานสำรอง → `reason` ไม่ใช่ `TOWARD_UNKNOWN_END`
  - `test_no_fallback_after_goal`: ตั้ง goal แล้ว → ไม่มี `TOWARD_UNKNOWN_END`
  - `test_blocked_or_hidden_arm_is_not_fallback`: กิ่งสำรองที่ `BLOCKED` หรือ `hidden_by='mbot2'` → `WAIT_FOR_FRONTIER`
- [x] **Step 2:** รันให้ล้ม
- [x] **Step 3:** ใน `_exploration_choices`: หลังสร้าง `targets` ถ้า `targets` ว่างและ `self.goal is None`
  ให้เติม `targets` ด้วยงานที่ `_is_fallback_task` เป็นจริงและไม่อยู่ใน `reserved`/`_avoided`
  และให้เหตุผลของตัวเลือกที่ไปหางานสำรองเป็น `'TOWARD_UNKNOWN_END'`; กิ่งที่โหนดปัจจุบันเองซึ่งเป็นงานสำรอง
  เลือกได้ด้วยเหตุผลเดียวกัน (ยกเว้นกิ่งขาเข้าและตัวเลือก fallback/back ตามกฎเดิม)
- [x] **Step 4:** รัน `test_team_frontier.py` และเทสต์ coordinator ทั้งหมด ผ่าน
- [x] **Step 5:** เพิ่มข้อความไทยใน `line_navigation.py`: `'TOWARD_UNKNOWN_END': 'ไปที่กิ่งที่แผนที่ยังไม่รู้ปลายทาง'`
- [x] **Step 6:** commit

### Task 3: วัดผลในซิมและเอกสาร

- [x] รัน MapLoop1 1 ตัว 10 นาที: ต้องไม่ค้างที่ (-1.4, -0.6) อีก (`idle_over_10s` ต่ำ, ไม่มี `line_search_given_up`)
- [x] รัน MapLoop1 3 ตัว 20 นาที: บันทึก `goal_reached_sim_t`, `all_reached_sim_t`, `idle_over_10s`, จำนวน
  `WAIT_FOR_FRONTIER`; เทียบกับ baseline (A: ตัวแรกถึงที่ 258 วินาที, idle รวม ~103 วินาที)
- [x] ถ้ายังมีหุ่นยืนว่างนาน: วิเคราะห์จากข้อมูล แล้วรายงานผู้ใช้ก่อนแก้เพิ่ม (ห้ามเดาแก้)
- [x] `toRealbot.md`: ต้องรู้ — หุ่นจริงหมุนกลับตัวห่างกำแพง ≥ 25 ซม. ปลอดภัยไหม (หุ่นยาว ~17 ซม.) **(ต้องตรวจสอบ)**;
  `MULTI_ROBOT.md`: ผลวัด

---

## ผลลัพธ์ (2026-12-07)

- Task 1: commit `44da5bd` (เทสต์อยู่ใน `test_junction_scan.py` แทน `test_line_recovery.py`)
- Task 2: commit `4e6e676`
- Task 3: ผลวัดอยู่ใน `MULTI_ROBOT.md` หัวข้อ "MapLoop1: ผลหลังแก้ช่วง 2"
  - 1 ตัว: ถึงเป้าหมายที่ 329.7 วินาที ไม่ค้างที่ (-1.4, -0.6) อีก ไม่มี `line_search_given_up`, `idle_over_10s` = 0
  - 3 ตัว: ถึงครบ 3 ตัว (241.7 / 326.6 / 387.6 วินาที), `WAIT_FOR_FRONTIER` 45 ครั้ง, idle รวม ~124 วินาที
    ทั้งหมดก่อนเจอเป้าหมาย เพราะงานมีน้อยกว่าจำนวนหุ่น ไม่ใช่หุ่นค้าง; ไม่ได้แก้เพิ่ม รอผู้ใช้ตัดสิน

### ต่างจากแผน
- `_is_fallback_task` ไม่รับกิ่งที่หุ่นตัวที่ถามเคยวิ่งแล้ว (`robot in visited_by`): วิ่งซ้ำก็จะบันทึกแผนที่ผิดแบบเดิม
  จึงจำกัดไว้ที่อย่างมาก 1 ครั้งต่อหุ่นต่อกิ่ง (`test_fallback_not_retried_by_a_robot_that_drove_it`)
- ไม่ตั้งเหตุผล `TOWARD_UNKNOWN_END` ให้กิ่งของแยกที่หุ่นยืนอยู่: ทางออกที่หุ่นเห็นเองถูกบันทึกเป็น `observed_exit`
  และกลายเป็นงานปกติเสมอ (`test_lost_link_arm_seen_from_its_junction_is_regular_work`)
- `test_blocked_or_hidden_arm_is_not_fallback` เช็คแค่ว่าไม่ได้ `TOWARD_UNKNOWN_END` เพราะเมื่อกิ่งถูกบล็อก
  กฎเดิม `TOWARD_WAITING_JUNCTION` ทำงานได้ถูกต้อง
