"""绘制机械臂装配、实测姿态和基座世界系、DH6 坐标轴。"""

from itertools import product
from math import cos, radians, sin

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets, sip

from .ArmMesh import ArmMesh


# Qt 的 OpenGL 函数封装使用标准枚举值。
GL_FLOAT, GL_TRIANGLES, GL_LINES = 0x1406, 0x0004, 0x0001
GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT = 0x4000, 0x0100
GL_DEPTH_TEST, GL_CULL_FACE = 0x0B71, 0x0B44
GL_LESS = 0x0201

VERTEX_SHADER = """
attribute vec3 position;
attribute vec3 normal;
attribute vec3 material;
uniform mat4 projection;
uniform mat4 viewFromLink;
uniform vec4 tint;
uniform bool shaded;
varying vec4 color;
void main() {
    color = vec4(material * tint.rgb, tint.a);
    if (shaded) {
        vec3 n = normalize((viewFromLink * vec4(normal, 0.0)).xyz);
        vec3 light = normalize(vec3(-0.45, 0.65, 0.72));
        float diffuse = max(dot(n, light), 0.0);
        float shine = pow(max(dot(n, normalize(light + vec3(0.0, 0.0, 1.0))), 0.0), 28.0);
        color.rgb = color.rgb * (0.48 + 0.52 * diffuse) + 0.14 * shine;
    }
    gl_Position = projection * viewFromLink * vec4(position, 1.0);
}
"""
FRAGMENT_SHADER = """
varying vec4 color;
void main() { gl_FragColor = color; }
"""

MASTER_TINT = (0.25, 0.60, 0.76)
PREVIEW_TINT = (0.83, 0.88, 0.91)
AXIS_COLORS = np.array(((179, 60, 50), (37, 118, 63), (52, 93, 178))) / 255
WORLD_AXES_M, END_AXES_M = 0.13, 0.085
GRID = np.array([segment for t in np.arange(-6, 7) / 10
                 for segment in (((t, -.6, 0), (t, .6, 0)), ((-.6, t, 0), (.6, t, 0)))])


def line_vertices(points, colors):
    vertices = np.zeros((len(points), 9), dtype=np.float32)
    vertices[:, :3] = points
    vertices[:, 6:] = colors
    return vertices


def axis_vertices():
    stops = (0, 1)
    points = np.eye(3)[:, None, :] * np.array(stops)[None, :, None]
    return line_vertices(points.reshape(-1, 3), np.repeat(AXIS_COLORS, len(stops), axis=0))


def qt_matrix(matrix):
    return QtGui.QMatrix4x4(matrix.ravel().tolist())


class ArmView(QtWidgets.QOpenGLWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        surface = QtGui.QSurfaceFormat()
        surface.setRenderableType(QtGui.QSurfaceFormat.OpenGL)
        surface.setVersion(2, 1)
        surface.setDepthBufferSize(24)
        surface.setSamples(4)
        self.setFormat(surface)
        self.master = None
        self.drag_pos = QtCore.QPoint()
        self.reset_camera()

    def set_model(self, urdf_path, assembly):
        """在下一次绘制时上传当前末端装配的网格。"""
        self.arm = ArmMesh(urdf_path)
        self.mesh_changed = True
        self.assembly = assembly
        self.master = None
        self.update()

    def initializeGL(self):
        profile = QtGui.QOpenGLVersionProfile()
        profile.setVersion(2, 0)
        self.gl = self.context().versionFunctions(profile)
        self.gl.initializeOpenGLFunctions()
        self.program = QtGui.QOpenGLShaderProgram()
        for kind, source in ((QtGui.QOpenGLShader.Vertex, VERTEX_SHADER),
                             (QtGui.QOpenGLShader.Fragment, FRAGMENT_SHADER)):
            if not self.program.addShaderFromSourceCode(kind, source):
                raise RuntimeError(self.program.log())
        for index, name in enumerate(("position", "normal", "material")):
            self.program.bindAttributeLocation(name, index)
        if not self.program.link():
            raise RuntimeError(self.program.log())
        self.projection_uniform = self.program.uniformLocation("projection")
        self.pose_uniform = self.program.uniformLocation("viewFromLink")
        self.tint_uniform = self.program.uniformLocation("tint")
        self.shaded_uniform = self.program.uniformLocation("shaded")

        self.buffer = QtGui.QOpenGLBuffer(QtGui.QOpenGLBuffer.VertexBuffer)
        self.buffer.create()
        self.mesh_changed = True
        self.context().aboutToBeDestroyed.connect(self.release_gl)

    def upload_mesh(self):
        # 装配切换时更新静态顶点缓冲、绘制范围和取景包围盒。
        blocks = list(self.arm.vertex_blocks())
        boxes = []
        for block in blocks:
            xyz = block[:, :3]
            boxes.append(list(product(*zip(xyz.min(axis=0), xyz.max(axis=0)))))
        self.boxes = np.ones((len(blocks), 8, 4))
        self.boxes[:, :, :3] = boxes
        blocks.extend((line_vertices(GRID.reshape(-1, 3), (.85, .89, .91)),
                       axis_vertices()))
        first = 0
        ranges = []
        for block in blocks:
            ranges.append((first, len(block)))
            first += len(block)
        self.ranges = ranges[:-2]
        self.grid, self.axes = ranges[-2:]
        data = np.concatenate(blocks)
        self.buffer.bind()
        self.buffer.allocate(sip.voidptr(data.ctypes.data), data.nbytes)
        self.buffer.release()
        self.mesh_changed = False

    def release_gl(self):
        self.makeCurrent()
        self.buffer.destroy()
        self.program = None
        self.doneCurrent()

    def camera_matrices(self, poses, axes):
        az, el = radians(self.azimuth), radians(self.elevation)
        right = np.array((-sin(az), cos(az), 0))
        back = np.array((cos(el) * cos(az), cos(el) * sin(az), sin(el)))
        view = np.eye(4)
        view[:3, :3] = (right, np.cross(back, right), back)

        # 包围盒与三轴端点共同取景，旋转后也保留完整的基座和示教器。
        points = [pose[:3, 3] + length * pose[:3, :3].T for pose, length in axes]
        corners = self.boxes @ poses.transpose(0, 2, 1)
        points.append(corners[:, :, :3].reshape(-1, 3))
        xy = np.concatenate(points) @ view[:2, :3].T
        low, high = xy.min(axis=0), xy.max(axis=0)
        viewport = np.array((self.width(), self.height()))
        scale = self.zoom * np.min((viewport - 32) / np.maximum(high - low, .18))
        projection = np.eye(4)
        projection[0, 0], projection[1, 1] = 2 * scale / viewport
        projection[:2, 3] = -(low + high) * scale / viewport
        projection[2, 2] = -.5
        return view, projection

    def paintGL(self):
        if self.mesh_changed:
            self.upload_mesh()
        poses = self.assembly if self.master is None else self.master.cad_poses
        tint = PREVIEW_TINT if self.master is None else MASTER_TINT
        axes = ((self.assembly[0], WORLD_AXES_M), (poses[-1], END_AXES_M))
        view, projection = self.camera_matrices(poses, axes)
        gl = self.gl
        gl.glClearColor(.953, .969, .976, 1)
        gl.glDepthMask(True)
        gl.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        self.program.bind()
        self.buffer.bind()
        for index in range(3):
            self.program.enableAttributeArray(index)
            self.program.setAttributeBuffer(index, GL_FLOAT, index * 12, 3, 36)
        self.program.setUniformValue(self.projection_uniform, qt_matrix(projection))
        self.program.setUniformValue(self.shaded_uniform, 0)
        self.program.setUniformValue(self.tint_uniform, 1.0, 1.0, 1.0, 1.0)
        self.draw_lines(view, self.grid, 1.0)

        gl.glEnable(GL_DEPTH_TEST)
        gl.glEnable(GL_CULL_FACE)
        gl.glDepthFunc(GL_LESS)
        self.program.setUniformValue(self.shaded_uniform, 1)
        self.program.setUniformValue(self.tint_uniform, *tint, 1.0)
        self.draw_links(view @ poses)
        gl.glDisable(GL_CULL_FACE)
        gl.glDisable(GL_DEPTH_TEST)

        # 坐标轴与网格共用相机，叠在表面上使基座内部和腕部的原点始终可读。
        self.program.setUniformValue(self.shaded_uniform, 0)
        self.program.setUniformValue(self.tint_uniform, 1.0, 1.0, 1.0, 1.0)
        for pose, length in axes:
            axis_view = view @ pose
            axis_view[:3, :3] *= length
            self.draw_lines(axis_view, self.axes, 2.0 * self.devicePixelRatioF())
        for index in range(3):
            self.program.disableAttributeArray(index)
        self.buffer.release()
        self.program.release()

    def draw_lines(self, matrix, span, width):
        self.program.setUniformValue(self.pose_uniform, qt_matrix(matrix))
        self.gl.glLineWidth(width)
        self.gl.glDrawArrays(GL_LINES, *span)

    def draw_links(self, matrices):
        for matrix, (first, count) in zip(matrices, self.ranges):
            self.program.setUniformValue(self.pose_uniform, qt_matrix(matrix))
            self.gl.glDrawArrays(GL_TRIANGLES, first, count)

    def reset_camera(self):
        self.azimuth, self.elevation, self.zoom = -145.0, 22.0, 1.0
        self.update()

    def mousePressEvent(self, event):
        self.drag_pos = event.pos()

    def mouseMoveEvent(self, event):
        if event.buttons() & QtCore.Qt.LeftButton:
            delta = event.pos() - self.drag_pos
            self.azimuth -= .45 * delta.x()
            self.elevation = max(-85, min(85, self.elevation + .45 * delta.y()))
            self.drag_pos = event.pos()
            self.update()

    def wheelEvent(self, event):
        self.zoom = max(.5, min(4.0, self.zoom * 1.15 ** (event.angleDelta().y() / 120)))
        self.update()
        event.accept()

    def mouseDoubleClickEvent(self, event):
        if event.button() == QtCore.Qt.LeftButton:
            self.reset_camera()
