import os
import rclpy
from rclpy.node import Node
import pybullet as p
import pybullet_data
from ament_index_python.packages import get_package_share_directory
from vector_pybullet_sim.world import Marker_World
from vector_pybullet_sim.sensor_node import SimSensors

class VectorSim(Node):
    def __init__(self):
        super().__init__("vector_sim")

        p.connect(p.GUI)
        marker_pos = [0.1, 0, 0.05]  # where you spawned the OBJ
        p.resetDebugVisualizerCamera(
            cameraDistance=0.3,  # closer to marker
            cameraYaw=60,        # angle around Z to see front
            cameraPitch=-30,     # look slightly downward
            cameraTargetPosition=marker_pos  # look at marker
        )

        p.setGravity(0, 0, -9.8)

        # Get build assets 
        p.setAdditionalSearchPath(pybullet_data.getDataPath())

        # load ground
        self.plane = p.loadURDF("plane.urdf")

        # print("MADE GROUND")

        # Get URDF path
        pkg_path = get_package_share_directory("vector_pybullet_sim")
        urdf_path = os.path.join(pkg_path, "urdf", "vector.urdf")

        # Load Vector robot
        self.vector = p.loadURDF(
            urdf_path,
            basePosition=[0,0,0.02])


        # 🔎 DEBUG: Print all joint IDs and names
        print("\n--- VECTOR JOINT LIST ---")
        num_joints = p.getNumJoints(self.vector)

        for i in range(num_joints):
            joint_info = p.getJointInfo(self.vector, i)
            joint_name = joint_info[1].decode("utf-8")
            print(f"Joint ID: {i} | Name: {joint_name}", flush=True)

        print("-------------------------\n")

        # marker world
        # print("HOLA")
        # texture_folder = os.path.join(pkg_path, "textures")  # PNGs folder
        april_folder = os.path.join(pkg_path, "april-tags")
        self.world = Marker_World()
        # print("ABOUT TO ENTER WORLD SPAWN", flush=True)
        self.world.spawn_markers_pb(april_folder)
        # print("CRASH?")

        self.sensors  = SimSensors(self, self.vector)


        # Simulation timer
        self.timer = self.create_timer(1 / 60, self.step_sim)

    def step_sim(self):
        p.stepSimulation()


def main(args=None):
    rclpy.init(args=args)
    node = VectorSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        p.disconnect()


if __name__ == "__main__":
    main()