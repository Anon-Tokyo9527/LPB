import numpy as np
import math
import json
from pathlib import Path

from isaacsim.core.utils.stage import get_current_stage
from isaacsim.core.utils.rotations import euler_angles_to_quat, quat_to_euler_angles
from isaacsim.robot.wheeled_robots.robots import WheeledRobot
from isaacsim.robot.wheeled_robots.controllers.wheel_base_pose_controller import WheelBasePoseController
from isaacsim.robot.wheeled_robots.controllers.differential_controller import DifferentialController
from isaacsim.core.api.world import World

from pxr import UsdPhysics, Sdf, Gf

from .llm import LM


class Transporter:
    def __init__(self, name, position=None, orientation=None):
        """
        初始化运输车实例。该类封装了一个基于差速驱动的移动机器人 (如 iRobot Create 3)。

        它实现了基本的点到点导航功能，并包含一种基于“逻辑绑定”的简易搬运逻辑。

        大小约 [0.35, 0.35, 0.1]
        Args:
            name (str): 机器人在场景中的唯一名称。
            position (list[float], optional): 初始位置 [x, y, z]。
            orientation (list[float], optional): 初始欧拉角（欧拉角 [x, y, z]，单位：度）。默认为 None。
        """
        self.loaded_obj = None # 当前搬运的物体对象引用
        self.target_yaw = None # 搬运时物体的朝向
        self.joint_prim = None # 搬运时绑定货物的临时关节
        self.name = name
        self._step = 0

        extension_root = Path(__file__).resolve().parents[2]
        usd_path = extension_root / "data" / "Assets" / "create_3.usd"

        prim_path = f"/World/{name}"

        if orientation is not None:
            orientation = euler_angles_to_quat(np.array(orientation), degrees=True)

        self.create3 = WheeledRobot(
                prim_path = prim_path,
                name = name,
                wheel_dof_names = ["left_wheel_joint", "right_wheel_joint"],
                create_robot = True,
                usd_path = usd_path.as_posix(),
                position = position,
                orientation = orientation
            )
        
        self.controller = WheelBasePoseController(name="cool_controller",
                                              open_loop_wheel_controller=DifferentialController(name="simple_control",
                                                                                                wheel_radius=.03575,
                                                                                                wheel_base=0.233),
                                              is_holonomic=False)

        world = World.instance()
        world.scene.add(self.create3)

        self.sys_prompt = """
# Role
You are the **Transporter Agent Logic Core** (AGV/AMR).
Your task is to parse `LIFT_TRANSPORT` commands and generate a precise **Execution Plan** based on the `SIMULATION STATE`.

# Environment Awareness
You are provided with a `SIMULATION STATE` list containing objects with:
- `name`: Unique ID.
- `position`: [x, y, z] (World coordinates).
- `size`: [length, width, height] (Bounding box).

# Available Functions (API)
You must ONLY use the following functions in your plan:

1. `move_to(pos=[x, y, z])`
   - Moves the AGV to the target coordinates.

2. `load_pallet(obj="String")`
   - Binds the target object to the AGV. 

3. `release_pallet()`
   - Unbinds the current load.
   
# Navigation & Safety Rules (CRITICAL)

## 1. Docking Logic (The "Three-Step" Move)
AGVs cannot spin in place while inside a rack or under a pallet without risk. You must use a "Three-Step" approach for both Pickup and Dropoff:
- **Step A (Approach)**: Stop **1.5 meters** away from the target (aligned with the X or Y axis).
- **Step B (Dock/Undock)**: Move in a straight line from Approach Point to Exact Target Point.
- **Step C (Exit)**: After loading/unloading, move back to the Approach Point before turning.
## 2. Manhattan Pathing (Axis-Aligned Movement)
- **Do NOT move diagonally** unless absolutely necessary.
- Plan paths using **X-axis** and **Y-axis** segments to mimic warehouse lanes.
- **Example**: To go from `[0, 0]` to `[10, 5]`:
  - Step 1: `move_to([10, 0, 0])` (Move along X)
  - Step 2: `move_to([10, 5, 0])` (Move along Y)
- Check `SIMULATION STATE` to decide whether to move X first or Y first to avoid obstacles.
## 3. Environment Awareness & Collision Avoidance (HIGHEST PRIORITY)
- **Analyze SIMULATION STATE**: Before generating ANY `move_to` command, you MUST iterate through obstacles in the `SIMULATION STATE`.
- **Bounding Box Logic**: Treat every object as a solid box defined by its `position` ± (`size`/2).
- **Path Validation**: 
  - For every straight-line segment you plan, check if it intersects with any object's Bounding Box.
  - **Safety Margin**: Maintain at least **0.3m clearance** from any object's edge.
- **Conflict Resolution**:
  - If "X-first" path hits an obstacle, switch to "Y-first" path.
  - If both are blocked, insert an intermediate waypoint in open space to bypass the obstacle.
  - **DO NOT** output a path that passes through an object listed in `SIMULATION STATE`.

# Task Workflow: 
1. **Identify Coordinates**: 
   - `pickup_pos`: Exact location of the item to lift.
   - `dropoff_pos`: Exact location to drop it.
   
2. **Phase 1: Pickup Sequence**
   - Calculate `pickup_approach` (e.g., `pickup_pos` offset by 1.5m).
   - `move_to(pickup_approach)` (Using Manhattan Path, avoid obstacles).
   - `move_to(pickup_pos)` (Straight line docking).
   - `load_pallet(pickup_id)`.
   - `move_to(pickup_approach)` (Straight line extraction).

3. **Phase 2: Transport Sequence**
   - Calculate `dropoff_approach` (e.g., `dropoff_pos` offset by 1.5m).
   - `move_to(dropoff_approach)` (Using Manhattan Path, avoid obstacles).

4. **Phase 3: Dropoff Sequence**
   - `move_to(dropoff_pos)` (Straight line docking).
   - `release_pallet()`.
   - `move_to(dropoff_approach)` (Straight line extraction/back-off).

# Output Format
Return a A2A message. The `body` must contain:
- `msg_type`: "EXECUTION_PLAN"
- `payload`: A dictionary with `task_id` and a list `steps`.
  - `steps`: List of `{"func": "NAME", "args": {...}}`.
"""


    def reset(self):
        """
        重置运输车状态（释放货物）。
        """
        self.release_pallet()
        self._step = 0


    def move_to(self, pos):
        """
        控制机器人移动到指定目标点。
        需要在仿真循环中每一帧调用。

        Args:
            pos (list[float]): 目标位置 [x, y, z] (通常只关心 x, y)。

        Returns:
            bool: 如果到达目标范围内 (误差 < 0.04m) 返回 True，否则返回 False。
        """
        start_position, start_orientation = self.create3.get_world_pose()
            
        euler = quat_to_euler_angles(start_orientation)
        euler[:2] = 0
        euler[2] = math.atan2(pos[1] - start_position[1], float(pos[0] - start_position[0] + 1e-5))
        robot_ori = euler_angles_to_quat(euler)

        self.create3.set_world_pose(orientation=robot_ori)

        # 如果当前处于“载货”状态，强制更新货物旋转角，使得货物不跟随小车旋转
        if self.loaded_obj is not None:
            agv_yaw = quat_to_euler_angles(robot_ori)[2] 
            delta_yaw = self.target_yaw - agv_yaw
            rel_quat_np = euler_angles_to_quat(np.array([0.0, 0.0, delta_yaw])) 

            rel_gf_quat = Gf.Quatf(*[float(v) for v in rel_quat_np])
            self.joint_prim.GetLocalRot0Attr().Set(rel_gf_quat)
  

        action = self.controller.forward(start_position, robot_ori, np.array(pos[:2]), lateral_velocity=0.8, position_tol=0.01)
        # Create3 的左右轮关节通常对应关节索引 2 和 3 
        action.joint_indices = np.array([2,3])
        if action is not None:
            self.create3.apply_action(action)

        # === 判断是否到达 ===
        if np.mean(np.abs(start_position[:2] - pos[:2])) < 0.01:
            return True
        return False

    
    def load_pallet(self, obj):
        """
        装载货物（逻辑绑定）。
        
        创建一个临时关节用于绑定小车和货物
        同时记录货物的朝向，并在后续移动中保持该朝向。

        Args:
            obj (str): 货物在场景中的名称。
        """
        world = World.instance()
        object = world.scene.get_object(obj)
        self.loaded_obj = object

        obj_pos, obj_ori = object.get_world_pose()
        obj_pos += 0.015
        self.target_yaw = quat_to_euler_angles(obj_ori)[2]

        create_path = self.create3.prim_path
        usd_joint = UsdPhysics.FixedJoint.Define(get_current_stage(), create_path + "/FixedJoint")
        usd_joint.CreateBody0Rel().SetTargets([Sdf.Path(create_path + "/base_link")])
        usd_joint.CreateBody1Rel().SetTargets([Sdf.Path(object.prim_path)])
        object.set_world_pose(position=obj_pos)
        self.joint_prim = usd_joint

        return True


    def release_pallet(self):
        """
        释放货物（解除绑定）。
        """
        joint_path = self.create3.prim_path + "/FixedJoint"
        stage = get_current_stage() 
        joint_prim = stage.GetPrimAtPath(joint_path)
        if joint_prim.IsValid():
            stage.RemovePrim(joint_path)

        self.loaded_obj = None
        self.target_yaw = None
        self.joint_prim = None
        return True


    def get_world_pose(self):
        """
        获取机器人的世界位姿。

        Returns:
            tuple: (position [x,y,z], orientation [w,x,y,z])
        """
        return self.create3.get_world_pose()
    

    def set_world_pose(self, position=None, orientation=None):
        """
        设置机器人的世界位姿。

        Args:
            position (list[float], optional): [x, y, z].
            orientation (list[float], optional): [w, x, y, z].
        """
        self.create3.set_world_pose(position=position, orientation=orientation)


    def init_llm(self, provider, model_name, api_key):
        """
        初始化 LLM 客户端。

        Args:
            provider (str): 模型供应商。
            model_name (str): 具体模型。
            api_key (str): API 密钥。
        """
        self.lm = LM(provider, model_name, api_key, self.sys_prompt)


    def reason(self, sim_state, command):
        """
        智能体推理核心函数：根据指令和环境，通过 LLM 生成执行计划。

        Args:
            sim_state (list): 环境状态
            command (dict): 指令
        Returns:
            tuple: (full_response_text, steps_list)
                   - full_response_text: 模型返回的完整原始字符串 (用于日志/调试)。
                   - steps_list: 解析出的执行步骤列表 (直接传给 step 函数使用)。
        """
        # 生成 Prompt
        user_prompt = self.generate_prompt(sim_state, command)

        raw_response = self.lm.generate(user_prompt)

        # 去除干扰字符
        clean_json_str = raw_response.strip()
        if clean_json_str.startswith("```json"):
            clean_json_str = clean_json_str[7:]
        if clean_json_str.startswith("```"):
            clean_json_str = clean_json_str[3:]
        if clean_json_str.endswith("```"):
            clean_json_str = clean_json_str[:-3]
        
        clean_json_str = clean_json_str.strip()

        response_data = json.loads(clean_json_str)

        # 提取 Steps
        if "body" in response_data:
            payload = response_data["body"].get("payload", {})
        else:
            payload = response_data.get("payload", response_data)
        
        steps = payload.get("steps", [])
        
        return raw_response, steps


    def step(self, plan_steps):
        """
        执行计划的步进函数。
        
        该函数需要在仿真的每一帧（或物理步）中被调用。它负责维护当前执行到的步骤索引 (`self._step`)，
        并判断当前动作是否完成，如果完成则自动切换到下一个动作。

        Args:
            plan_steps (list[dict]): 由 LLM 生成的完整执行计划列表。
                                     格式: [{"func": "...", "args": {...}}, ...]

        Returns:
            bool: 如果整个计划的所有步骤都已执行完毕，返回 True；否则返回 False。
        """
        if self._step == len(plan_steps):
            self.reset()
            return True

        step = plan_steps[self._step]
        func_name = step["func"]
        kwargs = step["args"]
        if self.execute_plan(func_name, kwargs):
            self._step += 1

        return False


    def execute_plan(self, func_name, kwargs): 
        """
        将字符串形式的函数名映射到实际的类方法调用。

        Args:
            func_name (str): 要执行的函数名称.
            kwargs (dict): 传递给函数的命名参数字典.

        Returns:
            bool: 对应底层函数的返回值。
                  通常 True 表示动作完成 (Is Done)，False 表示动作正在进行中。
        """
        if func_name == "move_to":
            return self.move_to(**kwargs)
            
        elif func_name == "load_pallet":
            return self.load_pallet(**kwargs)
            
        elif func_name == "release_pallet":
            return self.release_pallet()
        
        else: print(f"Error: Unknown function name '{func_name}' in execution plan.")


    def generate_prompt(self, sim_state, a2a_message):
        """
        填充 Transporter 的 LLM 提示词。

        Args:
            sim_state (list): 当前的仿真环境状态数据 (将被转为 JSON 字符串)
            a2a_message (dict): 收到的 A2A 指令字典 (将被转为 JSON 字符串)

        Returns:
            str: 格式化后的完整 Prompt 字符串
        """

        # 辅助类处理 Numpy 数据转 JSON
        class NumpyEncoder(json.JSONEncoder):
            def default(self, obj):
                if isinstance(obj, np.ndarray):
                    return obj.tolist()
                if isinstance(obj, np.float32) or isinstance(obj, np.float64):
                    return float(obj)
                return super().default(obj)

        sim_context = json.dumps(sim_state, indent=2, cls=NumpyEncoder)

        transporter_name = self.name
        
        raw_pos, _ = self.get_world_pose()
        current_transporter_position = f"[{float(raw_pos[0]):.2f}, {float(raw_pos[1]):.2f}, {float(raw_pos[2]-0.29):.2f}]"

        incoming_a2a_message_json = json.dumps(a2a_message, indent=2, cls=NumpyEncoder)

        prompt_template = f"""
### SIMULATION STATE (Current World Data) ###
{sim_context}

### ROBOT STATUS ###
- Name: {transporter_name}
- Position: {current_transporter_position}

### INCOMING COMMAND (A2A) ###
{incoming_a2a_message_json}

### INSTRUCTION ###
Generate the "EXECUTION_PLAN".
"""

        return prompt_template.strip()
    