import numpy as np
from pathlib import Path
import omni.usd
from isaacsim.core.api.objects import  GroundPlane
from isaacsim.core.api.world import World
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.core.utils.stage import add_reference_to_stage

from .manipulator import Manipulator
from .shuttle import Shuttle
from .transporter import Transporter
from .shelf import Shelf
import httpx
import json       
from LPB.impl.scene.completed_scene_loader import load_completed_scene


class TestEnv:
    def __init__(self):
        # --- 原有变量 ---
        self.current_command = None   # 存放 A2A 传来的原始指令
        
        # --- 必须初始化的变量 ---
        self.current_plan = None      # 建议初始化为 None
        self.is_reasoning = False     # 标记是否正在进行 LLM 推理
        self.task_done = False        # 标记当前任务是否完全执行完毕
        
        pass
    
    def start_a2a_server(self):
        """ __main__.py 的逻辑包装在此"""
        import uvicorn
        from a2a.server.apps import A2AStarletteApplication
        from a2a.server.request_handlers import DefaultRequestHandler
        from a2a.server.tasks import InMemoryTaskStore
        from a2a.types import AgentCapabilities, AgentCard, AgentSkill
        
        # 1. 导入本地的 Executor (此时已在 sys.path 中)
        from .a2a_local.agent_executor import HelloWorldAgentExecutor

        # 2. 定义 Skills (保持与原 __main__.py 一致)
        skill = AgentSkill(
            id='hello_world', name='Returns hello world',
            description='just returns hello world', tags=['hello world'], examples=['hi']
        )

        # 3. 配置 AgentCard
        public_agent_card = AgentCard(
            name='Isaac Sim Agent',
            description='A2A Agent running inside Isaac Sim',
            url='http://localhost:9999/',
            version='1.0.0',
            default_input_modes=['text'],
            default_output_modes=['text'],
            capabilities=AgentCapabilities(streaming=True),
            skills=[skill]
        )

        # 4. 初始化 Request Handler
        # 注意：这里可以传入 self (scenario_instance) 实现本地绑定
        request_handler = DefaultRequestHandler(
            agent_executor=self.a2a_executor, # 使用 self.a2a_executor
            task_store=InMemoryTaskStore(),
        )

        # 5. 构建并运行 Server
        server_app = A2AStarletteApplication(
            agent_card=public_agent_card,
            http_handler=request_handler,
        )

        print("[Sim Server] Starting Uvicorn on port 9999...")
        self._server_running = True
        uvicorn.run(server_app.build(), host='0.0.0.0', port=9999, log_level="info")

    def load_assets(self):
        import sys
        sys.path.insert(0, r"D:\workstation\isaac-sim-standalone-5.1.0-windows-x86_64\extsUser\LPB\LPB\impl\scene")
        load_completed_scene(1)
        # self.manipulator = Manipulator(
        #     name="manipulator1",
        #     position=[1, -1, 0]
        # )

        self.shuttle = Shuttle(
            name="shuttle1",
            position=[0, 0, 0]
        )

        extension_root = Path(__file__).resolve().parents[2]
        usd_path = extension_root / "data" / "Assets" / "box.usd"
        self.box = self.add_to_scene(
            usd_path=usd_path.as_posix(),
            name="BIN_COLD_001",
            position=[2.0, 1.0, 0.0],
            scale=[0.1, 0.1, 0.1]
        )

        # self.transporter = Transporter(
        #     name="transporter1",
        #     position=[1, 1, 0]
        # )

        self._ground_plane = GroundPlane("/World/Ground")

        self._world = World.instance()
        self._world.scene.add(self._ground_plane)

        return
    

    def setup(self):
        self.shuttle.initialize()
        # 实例化执行器并传入自己 (self)
        from .a2a_local.agent_executor import HelloWorldAgentExecutor
        self.a2a_executor = HelloWorldAgentExecutor(self)
        # self.manipulator.init_llm(provider="gemini", model_name="gemini-3-flash-preview", api_key="")
        self.shuttle.init_llm(provider="gemini", model_name="gemini-3-flash-preview", api_key="AIzaSyBqKscnRQPgLVSXsPJlirta1ERQ21QwArQ")
        print("inited shuttle gemini")
        # self.transporter.init_llm(provider="gemini", model_name="gemini-3-flash-preview", api_key="")


    def reset(self):
        self.manipulator.reset()
        self.shuttle.reset()
        self.transporter.reset()


    def run(self):
        # 当按下gui界面的run按钮后，该函数在每个物理步都会被调用
        """
        Isaac Sim 每一帧都会调用此函数
        """
        #  current_plan 是在执行器收到 A2A 任务后，通过 pickup 存入的
        if self.current_plan:
            print(self.current_plan)
            # 持续调用 shuttle.step 直到任务结束
            is_done = self.shuttle.step(self.current_plan)
            
            if is_done:
                print("[Scenario] Local Task Finished!")
                self.current_plan = None
                return True
        return False
        # return True
    
    def add_to_scene(self, usd_path, name, position, scale=None, orientation=None):
        """
        在指定位置生成指定物体。

        Args:
            usd_path (str): 资产文件路径
            name (str): 名称（需唯一）。
            position (list[float]): 生成位置 [x, y, z]。
            scale (list[float], optional): 缩放比例 [x, y, z]。默认为 None。
            orientation (list[float], optional): 旋转角度（欧拉角 [x, y, z]，单位：度）。默认为 None。
        Returns:
            prim: 返回新创建的 Prim 对象
        """
        
        prim_path = f"/World/{name}"
        
        add_reference_to_stage(usd_path, prim_path)

        if orientation is not None:
            orientation = euler_angles_to_quat(np.array(orientation), degrees=True)
        
        prim = SingleXFormPrim(
            prim_path=prim_path,
            name=name,
            position=position,
            orientation=orientation,
            scale=scale
        )
        
        world = World.instance()
        world.scene.add(prim)
        
        return prim

    

