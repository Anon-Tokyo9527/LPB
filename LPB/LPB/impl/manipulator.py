import numpy as np
import json
from pathlib import Path

from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.robot.manipulators.examples.universal_robots import UR10
from isaacsim.robot.manipulators.examples.universal_robots.controllers.pick_place_controller import PickPlaceController
from isaacsim.core.api.world import World

from .llm import LM


class Manipulator:
    def __init__(self, name, position=None, orientation=None):
        """
        初始化机械臂实例。该类封装了 UR10 机械臂的加载、初始化及高层控制逻辑。
        
        它主要用于执行“抓取-放置”任务，支持绝对坐标放置和基于参考物体的相对坐标放置。

        Args:
            name (str): 机械臂在场景中的名称。
            position (list[float], optional): 机械臂的世界坐标 [x, y, z]。默认为 None。
            orientation (list[float], optional): 机械臂的旋转角度（欧拉角 [x, y, z]，单位：度）。默认为 None。
        """
        self.name = name
        self._step = 0

        extension_root = Path(__file__).resolve().parents[2]
        usd_path = extension_root / "data" / "Assets" / "ur10.usd"

        prim_path = f"/World/{name}"

        add_reference_to_stage(usd_path.as_posix(), prim_path)

        if orientation is not None:
            orientation = euler_angles_to_quat(np.array(orientation), degrees=True)

        self.ur10 = UR10(
            prim_path = prim_path,
            name = name,
            position = position,
            orientation = orientation,
            attach_gripper = True,
            gripper_usd = None
        )

        world = World.instance()
        world.scene.add(self.ur10)

        self.ur10.set_joints_default_state(
            positions=np.array([np.pi, -np.pi / 2, -np.pi / 2, -np.pi / 2, np.pi / 2, 0])
        )

        # 初始化抓取控制器 (PickPlaceController)
        self.controller = PickPlaceController(
            name="pick_place_controller", 
            gripper=self.ur10.gripper, 
            robot_articulation=self.ur10,
            end_effector_initial_height=0.5 # 设定末端执行器的安全移动高度
        )

        self.sys_prompt = """
# Role
You are the **Robotic Arm Palletizing Logic Core**.
Your task is to parse `PALLETIZE` commands and generate a precise **Execution Plan** to stack items into a target container.

# Environment Awareness
You are provided with a `SIMULATION STATE` list containing objects with:
- `name`: Unique ID.
- `position`: [x, y, z] (World coordinates).
- `size`: [length, width, height] (Bounding box).

# Available Functions (API)
You must ONLY use the following functions in your plan:

1. `pick_and_place_relative(obj="String", pos=[x, y, z], relative_obj="String" or None)`
   - **CASE A: Placing on a Pallet/Handover (Mobile/Dynamic)**
     - Set `relative_obj` = "Target_Pallet_Name".
     - Set `pos` = `[x, y, z]` (The **offset** relative to the pallet center).
   - **CASE B: Placing on a Rack/Shelf Port (Fixed/Static)**
     - Set `relative_obj` = `null` (or None).
     - Set `pos` = `[x, y, z]` (The **ABSOLUTE WORLD COORDINATES** of the target placement spot).

# Stacking Logic (3D Bin Packing)

## 1. Coordinate Anchor: BOTTOM CENTER
- The `pos` argument represents the **BOTTOM CENTER** of the item, NOT the geometric center.
- **Z-Axis Implication**:
  - To place an item on the floor of the container: **`z = 0`**.
  - To place an item on top of another item with height $H$: **`z = H`** (Cumulative Height).
  - **DO NOT** add half-height ($H/2$) to the Z coordinate.
  
## 2. Strategy: "COMPACT" (Maximize Space)
- **Objective**: Pack items as efficiently as possible to minimize wasted space inside the container.
- **Physics Safety Gap (CRITICAL)**: 
  - In physics simulations, objects placed perfectly touching each other causes collision jitter (instability).
  - **Rule**: You MUST leave a small **Safety Gap (approx 0.02m to 0.03m)** between items.
  - Do NOT let items overlap or touch sides perfectly.
- **Layout**:
  - Use your spatial reasoning to fit mixed-sized items.
  - Prioritize filling the XY plane (Floor) first before stacking vertically (Z).
  - Ensure items stay within the container's bounding box (check `SIMULATION STATE` for container size).

# Task Workflow
1. **Plan Stacking**: 
   - Calculate `[x, y, z]` for each item based on **Bottom Center** logic.
   - Apply the **Safety Gap** between items.
2. **Generate Sequence**: Create a list of `pick_and_place_relative` calls.

# Output Format
Return a A2A message. The `body` must contain:
- `msg_type`: "EXECUTION_PLAN"
- `payload`: A dictionary with `task_id` and a list `steps`.
  - `steps`: List of `{"func": "NAME", "args": {...}}`.
"""


    def reset(self):
        """
        重置控制器的内部状态。
        当开始新的抓取任务序列时调用。
        """
        self.controller.reset()
        self._step = 0


    def pick_and_place_relative(self, obj, pos, relative_obj=None):
        """
        执行抓取并放置任务（支持相对坐标）。

        需要在仿真循环中每帧调用，直到返回 True。

        Args:
            obj (str): 待抓取物体的名称。
            pos (list[float]): 放置的目标位置坐标 [x, y, z]。
            relative_obj (str, optional): 参考物体名称。
                                          - 如果为 None，pos 被视为绝对世界坐标。
                                          - 如果不为 None，pos 被视为相对于该物体基准点的偏移。

        Returns:
            bool: 任务是否全部完成 (Is Done)。
        """
        world = World.instance()
        target_obj = world.scene.get_object(obj)
        target_position, _ = target_obj.get_world_pose()
        size = target_obj.get_local_scale()

        # === 计算最终放置位置 ===
        if relative_obj is not None:
            # 相对模式
            relative_obj = world.scene.get_object(relative_obj)
            relative_pos, _ = relative_obj.get_world_pose()
            goal_pos = np.array([
            relative_pos[0] + pos[0],
            relative_pos[1] + pos[1],
            relative_pos[2] + 0.27 + pos[2] # 0.27 是托盘表面的高度
        ])
        else:
            # 绝对模式
            goal_pos = np.array([
                pos[0],
                pos[1],
                pos[2]
            ])
        
        current_joint_positions = self.ur10.get_joint_positions()
        
        self.ur10.apply_action(self.controller.forward(
            picking_position = target_position,
            placing_position = goal_pos,
            current_joint_positions = current_joint_positions,
            end_effector_offset=np.array([0, 0, size[2]]),
            # end_effector_orientation = target_orientation
        ))

        return self.controller.is_done()
    

    def get_world_pose(self):
        """
        获取机械臂基座的世界位姿。

        Returns:
            tuple: (position [x,y,z], orientation [w,x,y,z])
        """
        return self.ur10.get_world_pose()
    
    
    def set_world_pose(self, position=None, orientation=None):
        """
        设置机械臂基座的世界位姿。

        对于固定机械臂不建议调用该函数。

        Args:
            position (list[float], optional): [x, y, z].
            orientation (list[float], optional): [w, x, y, z].
        """
        self.ur10.set_world_pose(position=position, orientation=orientation)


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
            self.controller.reset()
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
        if func_name == "pick_and_place_relative":
            return self.pick_and_place_relative(**kwargs)
        
        else: print(f"Error: Unknown function name '{func_name}' in execution plan.")


    def generate_prompt(self, sim_state, a2a_message):
        """
        填充 Manipulator 的 LLM 提示词。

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

        incoming_a2a_message_json = json.dumps(a2a_message, indent=2, cls=NumpyEncoder)

        prompt_template = f"""
### SIMULATION STATE (Current World Data) ###
{sim_context}

### INCOMING COMMAND (A2A) ###
{incoming_a2a_message_json}

### INSTRUCTION ###
Generate the "EXECUTION_PLAN".
"""

        return prompt_template.strip()
    