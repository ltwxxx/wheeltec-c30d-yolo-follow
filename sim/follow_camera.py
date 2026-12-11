"""Lesson 5: 车用摄像头“看”人，然后转身、靠近、保持距离。

Run on macOS:  ~/mujoco-sim/bin/mjpython sim/follow_camera.py

拖动：左键双击选中“人”或“车”，再按住 Ctrl + 右键拖动。
两者都只能在地面上拖，拖不飞也拖不翻。

和真车的对应关系：
  摄像头画面 → 找橙色像素 → 横向偏移 → 方位角（实车上换成 YOLO 检测框）
  激光测距   → 正前方还差多少米
"""

import math
import os
import time

import mujoco
from follow_helpers import CAR_Z, FY, H, MIN_PIXELS, PERSON_Z, W, clamp_car, clamp_person, find_person

XML = os.path.join(os.path.dirname(os.path.abspath(__file__)), "car.xml")

HOLD_FAR = 0.50            # 比这远就靠近（米）
HOLD_NEAR = 0.35           # 比这近就后退（米）
SPEED = 4.0                # 轮速（rad/s）

AIM_TOL = math.radians(8)      # 偏差小于它才算“对准”
DEADBAND = math.radians(3)     # 偏差小于它就不补转向
KP_TURN = 2.0                  # 每 1 弧度偏差补多少轮速
MAX_TURN = 3.0                 # 轮速差上限
SEARCH_TURN = 2.0              # 找不到人时的原地搜索转速

CONTROL_DT = 1 / 30.0      # 视觉只跑 30 帧/秒，物理在两次之间补步




def control(bearing, distance, cutoff):
    """返回 (状态, 前进量, 转向量)。bearing 为 None 表示画面里没有目标。"""
    if bearing is None:
        return "找人", 0.0, SEARCH_TURN

    hit = 0.0 <= distance < cutoff
    if abs(bearing) > AIM_TOL:
        state, speed = "转身对准", 0.0
    elif hit and distance > HOLD_FAR:
        state, speed = "靠近", SPEED
    elif hit and distance < HOLD_NEAR:
        state, speed = "后退", -SPEED
    elif hit:
        state, speed = "保持距离", 0.0
    else:
        state, speed = "往前探", SPEED * 0.4

    turn = 0.0
    if abs(bearing) > DEADBAND:
        turn = max(-MAX_TURN, min(MAX_TURN, KP_TURN * bearing))
    return state, speed, turn


def main() -> None:
    model = mujoco.MjModel.from_xml_path(XML)
    data = mujoco.MjData(model)

    sensor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "front_range")
    range_adr = model.sensor_adr[sensor]
    cutoff = float(model.sensor_cutoff[sensor])

    car_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root")
    car_q = model.jnt_qposadr[car_joint]
    car_v = model.jnt_dofadr[car_joint]
    per_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "person_root")
    per_q = model.jnt_qposadr[per_joint]
    per_v = model.jnt_dofadr[per_joint]

    renderer = mujoco.Renderer(model, H, W)
    # 激光束是窗口里的辅助线，真摄像头拍不到：渲染相机画面时关掉
    cam_opt = mujoco.MjvOption()
    cam_opt.flags[int(mujoco.mjtVisFlag.mjVIS_RANGEFINDER)] = 0
    substeps = max(1, round(CONTROL_DT / model.opt.timestep))

    mujoco.mj_forward(model, data)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        print("拖动“人”或“车”：左键双击选中，再按住 Ctrl + 右键拖动", flush=True)
        print("看画面：按 ] 先俯瞰全景、再按一次切到车头视角，Esc 回到自由视角", flush=True)
        last_report = 0.0
        next_tick = time.monotonic()
        while viewer.is_running():
            clamp_person(data, per_q, per_v)
            clamp_car(data, car_q, car_v)

            distance = float(data.sensordata[range_adr])
            renderer.update_scene(data, camera="eye", scene_option=cam_opt)
            bearing, pixels = find_person(renderer.render())
            state, speed, turn = control(bearing, distance, cutoff)

            # 左轮 = 前进量 - 转向量，右轮 = 前进量 + 转向量（turn>0 向左转）
            data.ctrl[0] = speed - turn   # 左前
            data.ctrl[1] = speed + turn   # 右前
            data.ctrl[2] = speed - turn   # 左后
            data.ctrl[3] = speed + turn   # 右后

            for _ in range(substeps):
                mujoco.mj_step(model, data)
            viewer.sync()

            now = time.monotonic()
            if now - last_report >= 1.0:
                where = "看不见" if bearing is None else "%+4.0f°" % math.degrees(bearing)
                print(
                    "  看见 %4d px  方位 %-5s  前方 %5.2f m  %-6s  轮速 左%+.1f 右%+.1f"
                    % (pixels, where, distance, state, speed - turn, speed + turn),
                    flush=True,
                )
                last_report = now

            next_tick += CONTROL_DT
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()

    renderer.close()
    print("已关闭", flush=True)


if __name__ == "__main__":
    main()
