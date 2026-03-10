import numpy as np
from vector_pybullet_sim.utils import rotation_matrix_z, rotation_matrix_x, rotation_matrix_y
from enum import Enum
import math
import os
import pybullet as p
from scipy.spatial.transform import Rotation as R


# camera calib: https://www.youtube.com/watch?v=EWqqseIjVqM


class Marker_World:
    
    def __init__(self):
        self.marker_transforms = self.define_marker_world()
        self.pb_ids = {} 
        self.marker_length = 0.080 # 44mm

    def spawn_markers_pb(self, mesh_folder):
        tag_size_m = self.marker_length  # 0.08 m

        for tag_id, marker in self.marker_transforms.items():
            if tag_id != 1146:  # skip everything else
                continue

            # Convert mm -> meters
            pos = marker["pos"] * 0.001

            # Convert rotation matrix -> quaternion
            quat = R.from_matrix(marker["rot"]).as_quat()  # x,y,z,w

            mesh_file = os.path.join(mesh_folder, f"{tag_id}-april-marker.obj")
            print(f"Loading marker {tag_id}")
            print("Mesh path:", mesh_file)

            if not os.path.exists(mesh_file):
                print(f"[ERROR] Mesh not found: {mesh_file}")
                continue

            # Visual shape
            visual_shape = p.createVisualShape(
                shapeType=p.GEOM_MESH,
                fileName=mesh_file,
                meshScale=[1, 1, 1]
            )

            # Box collision to avoid errors
            collision_shape = p.createCollisionShape(
                shapeType=p.GEOM_BOX,
                halfExtents=[self.marker_length/2]*3
            )

            marker_id = p.createMultiBody(
                baseMass=0,
                baseCollisionShapeIndex=collision_shape,
                baseVisualShapeIndex=visual_shape,
                basePosition=[pos[0], pos[1], 0.04],
                baseOrientation=quat
            )

            self.pb_ids[tag_id] = marker_id
            print(f"Spawned marker {tag_id} at {pos} with quaternion {quat}")

    # def spawn_markers_pb(self, mesh_folder):

    #     tag_size_m = self.marker_length  # 0.08 m
    #     panel_thickness = 0.002  # small thickness for collision

    #     for tag_id, marker in self.marker_transforms.items():

    #         # Convert mm -> meters
    #         pos = marker["pos"] * 0.001

    #         # Convert rotation matrix -> quaternion
    #         quat = R.from_matrix(marker["rot"]).as_quat()  # (x,y,z,w)

    #         # OBJ file for this tag
    #         mesh_file = os.path.join(mesh_folder, f"{tag_id}-april-marker.obj")

    #         print(f"Loading marker {tag_id}")
    #         print("Mesh path:", mesh_file)

    #         if not os.path.exists(mesh_file):
    #             print(f"[ERROR] Mesh not found: {mesh_file}")
    #             continue

    #         # ---------- VISUAL SHAPE ----------
    #         visual_shape = p.createVisualShape(
    #             shapeType=p.GEOM_MESH,
    #             fileName=mesh_file,
    #             meshScale=[1, 1, 1]  # mesh already 0.08m cube
    #         )

    #         # ---------- COLLISION SHAPE ----------
    #         collision_shape = p.createCollisionShape(
    #             shapeType=p.GEOM_MESH,
    #             fileName=mesh_file,
    #             meshScale=[1, 1, 1]
    #         )

    #         # ---------- CREATE BODY ----------
    #         marker_id = p.createMultiBody(
    #             baseMass=0,
    #             baseCollisionShapeIndex=collision_shape,
    #             baseVisualShapeIndex=visual_shape,
    #             basePosition=[pos[0], pos[1], 0.04],  # half cube height
    #             baseOrientation=quat
    #         )

    #         self.pb_ids[tag_id] = marker_id

    #         print(f"Spawned marker {tag_id}")
    #         print("Position (m):", pos)
    #         print("Quaternion:", quat)


    def define_marker_world(self):

        return {
            1139: {  # LEFT
                "pos": np.array([-500, 0, 0]),
                "rot": rotation_matrix_z(90) @ rotation_matrix_x(-90),
                "angle": math.pi
            },
            1140: {   # FRONT
                "pos": np.array([0, 500, 0]),
                "rot": rotation_matrix_x(-90),
                "angle": math.pi /2
            },
            1142: {  # FRONT LEFT
                "pos": np.array([-500, 500, 0]),
                "rot":  rotation_matrix_z(45) @ rotation_matrix_x(-90),
                "angle": (3 *math.pi) / 4
            },
            1145: {   # FRONT RIGHT
                "pos": np.array([500, 500, 0]),
                "rot": rotation_matrix_z(-45) @ rotation_matrix_x(-90),
                "angle": math.pi / 4
            },
            1141: {   # RIGHT 
                "pos": np.array([500, 0, 0]),
                "rot": rotation_matrix_z(-90) @ rotation_matrix_x(-90),
                "angle": 0
            },
            1144: {   # BOTTOM
                "pos": np.array([0, -500, 0]),
                "rot": rotation_matrix_z(180) @ rotation_matrix_x(-90),
                "angle": (3 * math.pi) / 2
            },
            1146: {   # BOTTOM LEFT
                "pos": np.array([-500, -500, 0]),
                "rot": rotation_matrix_z(135) @ rotation_matrix_x(-90),
                "angle": (5 * math.pi) / 2
            },
            1143: {  # BOTTOM RIGHT
                "pos": np.array([500, -500, 0]),
                "rot": rotation_matrix_z(-135) @ rotation_matrix_x(-90),
                "angle": (7* math.pi) / 4
            }
        }