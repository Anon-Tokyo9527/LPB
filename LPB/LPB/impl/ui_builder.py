"""
Omniverse UI Framework:
  https://docs.omniverse.nvidia.com/kit/docs/omni.ui/latest/Overview.html

Isaac Sim UI Utilities extension:
  https://docs.omniverse.nvidia.com/py/isaacsim/source/extensions/omni.isaac.ui/docs/index.html
"""

import os

import omni.kit.ui
import omni.ui as ui
import omni.timeline
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.gui.components import ui_utils 
from isaacsim.examples.extension.core_connectors import LoadButton, ResetButton
from isaacsim.gui.components.element_wrappers import StateButton
from isaacsim.core.utils.stage import create_new_stage, get_current_stage
from isaacsim.core.api.world import World
from pxr import Sdf, UsdLux

from .scenario import TestEnv


FILE_PATH = os.path.abspath(__file__)

class UIBuilder:
    """Manage extension UI"""

    def __init__(self, window_title, menu_path=None):
        self._menu = None
        self._window = None

        self._menu_path = menu_path
        self._window_title = window_title

        self._timeline = omni.timeline.get_timeline_interface()
        self._scenario = TestEnv()
        
        # create menu
        if self._menu_path:
            self._menu = omni.kit.ui.get_editor_menu().add_item(self._menu_path, self.on_toggle, toggle=True, value=False)

    def on_toggle(self, *args, **kwargs):
        """Toggle window visibility"""
        self.build_ui()
        if self._window is not None:
            self._window.visible = not self._window.visible

    def build_ui(self):
        """Build the Graphical User Interface (GUI) in the underlying windowing system"""
        if not self._window:
            self._window = ui.Window(title=self._window_title, visible=False)
            with self._window.frame:
                with ui.VStack(spacing=5, height=0):
                    header = ui_utils.setup_ui_headers(ext_id="Test", file_path=FILE_PATH , title="LLM Planing Benchmark")

                    with ui.CollapsableFrame("World Controls", height=0):
                        with ui.VStack(spacing=8):
                            self._load_btn = LoadButton(
                                label="Load Scene", 
                                text="LOAD", 
                                setup_scene_fn=self._pre_load, 
                                setup_post_load_fn=self._post_load
                                )
                            self._reset_btn = ResetButton(
                                label="Reset Scene", 
                                text="RESET", 
                                pre_reset_fn=self._reset
                                )
                            self._reset_btn.enabled = False
                    
                    with ui.CollapsableFrame("Task Controls", height=0):
                        with ui.VStack(spacing=8):
                            self._run_btn = StateButton(
                                "Run Scenario",
                                "RUN",
                                "STOP",                               
                                on_a_click_fn=self._start,
                                on_b_click_fn=self._stop,
                                physics_callback_fn=self._run,
                            )
                            self._run_btn.enabled = False
                    with ui.CollapsableFrame("Server Controls", height=0):
                        with ui.VStack(spacing=8):
                            self._server_btn = StateButton(
                                "A2A Server",
                                "START SERVER",
                                "STOP SERVER",                               
                                on_a_click_fn=self._on_start_server,
                                #on_b_click_fn=self._on_stop_server,
                                #physics_callback_fn=self._run,
                            )
                            self._server_btn.enabled = False                           
                        

    def _add_light_to_stage(self):
        sphereLight = UsdLux.SphereLight.Define(get_current_stage(), Sdf.Path("/World/SphereLight"))
        sphereLight.CreateRadiusAttr(2)
        sphereLight.CreateIntensityAttr(100000)
        SingleXFormPrim(str(sphereLight.GetPath())).set_world_pose([6.5, 0, 12])
    
    def _on_start_server(self):
        """点击 START SERVER 时的回调"""
        import threading
        if not hasattr(self, "_server_thread") or not self._server_thread.is_alive():
            # 在新线程中启动，防止 GUI 卡死
            self._server_thread = threading.Thread(
                target=self._scenario.start_a2a_server, 
                daemon=True
            )
            self._server_thread.start()
            print("[UI] A2A Server thread launched.")
        else:
            print("[UI] Server is already running.")

    def _pre_load(self):
        create_new_stage()
        self._add_light_to_stage()
        self._scenario.load_assets()
        

    def _post_load(self):
        self._scenario.setup()

        self._reset_btn.enabled = True
        self._run_btn.reset()
        self._run_btn.enabled = True
        self._server_btn.enabled = True # 确保 Load 之后可以点开服务器

    def _reset(self):
        self._scenario.reset()
        self._run_btn.reset()
        self._run_btn.enabled = True

    
    def _start(self):
        self._timeline.play()


    def _stop(self):
        self._timeline.pause()


    def _run(self, step):
        done = self._scenario.run()
        if done:
            self._reset()

    def _on_start_server(self):
        """点击 START SERVER 时的回调"""
        import threading
        if not hasattr(self, "_server_thread") or not self._server_thread.is_alive():
            # 在新线程中启动，防止 GUI 卡死
            self._server_thread = threading.Thread(
                target=self._scenario.start_a2a_server, 
                daemon=True
            )
            self._server_thread.start()
            print("[UI] A2A Server thread launched.")
        else:
            print("[UI] Server is already running.")

    def cleanup(self):
        """Clean up window and menu"""
        # destroy window
        if self._window is not None:
            self._window.destroy()
            self._window = None
        # destroy menu
        if self._menu is not None:
            try:
                omni.kit.ui.get_editor_menu().remove_item(self._menu)
            except:
                omni.kit.ui.get_editor_menu().remove_item(self._menu_path)
            self._menu = None
