"""读取 URDF 材质和外观网格，将零件顶点转换到所属关节系。"""

from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import pinocchio as pin


STL_FACE = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])


def urdf_origin(element):
    """将 URDF 的 xyz（m）、固定轴 rpy（rad）转换为局部到父系的齐次矩阵。"""
    origin = element.find("origin")
    matrix = np.eye(4)
    if origin is not None:
        matrix[:3, :3] = pin.rpy.rpyToMatrix(np.fromstring(origin.get("rpy", "0 0 0"), sep=" "))
        matrix[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
    return matrix


class ArmMesh:
    def __init__(self, urdf_path, model):
        self.directory = Path(urdf_path).parent
        robot = ElementTree.parse(urdf_path).getroot()
        self.materials = {m.attrib["name"]: np.fromstring(m.find("color").attrib["rgba"], sep=" ")[:3]
                          for m in robot.findall("material")}
        self.links = []
        self.joint_ids = []
        for link in robot.findall("link"):
            if link.find("visual") is None:
                continue
            # 固定连杆随所属活动关节运动，局部安装变换只在载入网格时应用一次。
            frame = model.frames[model.getFrameId(link.attrib["name"], pin.BODY)]
            self.links.append((link, frame.placement.homogeneous))
            self.joint_ids.append(frame.parentJoint)

    def vertex_blocks(self):
        """逐连杆合并装配零件，输出位置、面法向与 CAD 材质颜色。"""
        meshes = {}
        for link, placement in self.links:
            parts = []
            for visual in link.findall("visual"):
                path = self.directory / visual.find("geometry/mesh").attrib["filename"]
                if path not in meshes:
                    # 本模型的二进制 STL 头部为 80 字节说明和 4 字节面数。
                    meshes[path] = np.fromfile(path, dtype=STL_FACE, offset=84)
                faces = meshes[path]
                origin = (placement @ urdf_origin(visual)).astype(np.float32)
                rotation = origin[:3, :3].T
                vertices = np.empty((len(faces), 3, 9), dtype=np.float32)
                vertices[:, :, :3] = faces["vertices"] @ rotation + origin[:3, 3]
                vertices[:, :, 3:6] = (faces["normal"] @ rotation)[:, None, :]
                vertices[:, :, 6:] = self.materials[visual.find("material").attrib["name"]]
                parts.append(vertices.reshape(-1, 9))
            yield np.concatenate(parts)
