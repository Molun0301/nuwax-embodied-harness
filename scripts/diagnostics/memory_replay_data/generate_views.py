"""用 MuJoCo（物理仿真器）重建两组带深度与独立物体标注的回访关键帧。"""

from pathlib import Path
from io import BytesIO
from PIL import Image
import json
import math

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parent
HEIGHT, WIDTH = 120, 160
F = HEIGHT / (2 * math.tan(math.radians(29)))


def camera_axes(position, target):
    forward = np.subtract(target, position, dtype=float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    return right, np.cross(right, forward)


def generate(name, objects, labels, side_gap):
    # 矩形尺寸用全长。支撑接触与移走时刻来自布景，观测位置另由深度渲染测量。
    cup, table, chair, bin_, lamp = labels
    cameras = [
        (0, -3.05, 1.55),
        (0.12, -3.15, 1.5),
        (-0.14, -2.95, 1.62),
        (2.9, 0.7, 2.6),
        (-2.8, 1.1, 2.3),
        (0.1, 3.4, 2.1),
    ]
    xml = [
        '<mujoco><visual><quality offsamples="0"/></visual><worldbody><light pos="0 0 4"/>',
        '<geom type="plane" size="9 9 .01"/>',
        '<geom name="wall" type="box" pos="0 2.2 1.5" size="4 .10 1.5"/>',
        '<body name="screen" mocap="true" pos="8 -1 1"><geom type="box" size=".42 .06 .42"/></body>',
    ]
    for label, (center, size) in objects.items():
        xml.append(
            '<body name="%s" mocap="true" pos="%s"><geom name="%s" type="box" size="%s"/></body>'
            % (label, " ".join(map(str, center)), label, " ".join(str(v / 2) for v in size))
        )
    camera_positions = [*cameras, (0, -3.05, 1.55)]
    for i, position in enumerate(camera_positions):
        axes = camera_axes(position, (0, -6, 1.0) if i == 6 else (0, 0, 0.65))
        xml.append(
            '<camera name="cam%d" pos="%s" xyaxes="%s" fovy="58"/>'
            % (i, " ".join(map(str, position)), " ".join(map(str, np.concatenate(axes))))
        )
    model = mujoco.MjModel.from_xml_string("".join(xml) + "</worldbody></mujoco>")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, HEIGHT, WIDTH)
    ids = {label: model.geom(label).id for label in labels}
    v, u = np.indices((HEIGHT, WIDTH))
    rays = np.stack(((u + 0.5 - WIDTH / 2) / F, (v + 0.5 - HEIGHT / 2) / F, np.ones_like(u)), axis=-1)

    def render(cam):
        renderer.update_scene(data, camera="cam%d" % cam)
        renderer.enable_depth_rendering()
        depth = renderer.render().copy()
        renderer.disable_depth_rendering()
        renderer.enable_segmentation_rendering()
        mask = renderer.render()[:, :, 0].copy()
        renderer.disable_segmentation_rendering()
        rot = data.cam_xmat[cam].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
        points = (depth[:, :, None] * rays) @ rot.T + data.cam_xpos[cam]
        return depth, mask, rot, points

    surface = {k: [] for k in labels}
    for cam in range(6):
        _, mask, _, points = render(cam)
        for key, geom in ids.items():
            surface[key].extend(points[mask == geom])
    measured = {}
    for key, samples in surface.items():
        low, high = np.percentile(samples, [0.5, 99.5], axis=0)
        measured[key] = [((low + high) / 2).round(5).tolist(), (high - low).round(5).tolist()]

    sequence = [
        (0, "present"),
        (1, "present"),
        (2, "present"),
        (0, "present"),
        (0, "occluded"),
        (1, "occluded"),
        (6, "outside"),
        (0, "not_searched"),
        (0, "removed"),
        (1, "removed"),
        (2, "removed"),
        (0, "removed"),
        (1, "removed"),
        (0, "returned"),
    ]
    frames, arrays = [], {}
    for i, (cam, event) in enumerate(sequence):
        original = np.array(objects[cup][0])
        data.mocap_pos[model.body(cup).mocapid[0]] = original if event in ("present", "returned") else [8, 1, 0.9]
        # 遮挡板中心在相机到原位置的射线上，且挡住原物体。
        data.mocap_pos[model.body("screen").mocapid[0]] = (
            (0.46 * original + 0.54 * np.array(cameras[cam])) if event == "occluded" else [8, -1, 1]
        )
        mujoco.mj_forward(model, data)
        depth, mask, rotation, _ = render(cam)
        # 存隔行隔列的实测深度。超量程像素没有视线证据。
        sample = depth[::2, ::2].copy()
        sample[sample > 8] = 0
        arrays["frame%d" % i] = sample.astype(np.float16)
        jpeg = BytesIO()
        Image.fromarray(renderer.render()).save(jpeg, format="JPEG")
        arrays["image%d" % i] = np.frombuffer(jpeg.getvalue(), dtype=np.uint8)
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.ascontiguousarray(rotation).ravel())
        hits = {
            k: measured[k]
            for k, geom in ids.items()
            if np.any(mask == geom) and not (k == cup and event == "not_searched")
        }
        frames.append(
            dict(
                index=i,
                event=event,
                position=data.cam_xpos[cam].tolist(),
                rotation=quat[[1, 2, 3, 0]].tolist(),
                boxes=hits,
                vocabulary=[k for k in labels if k != cup or event != "not_searched"],
            )
        )
    renderer.close()
    np.savez_compressed(ROOT / (name + "_depth.npz"), **arrays)
    document = dict(
        source="MuJoCo " + mujoco.__version__,
        camera=dict(width_px=WIDTH, height_px=HEIGHT, fx=F, fy=F, cx=WIDTH / 2 - 0.5, cy=HEIGHT / 2 - 0.5),
        frames=frames,
        measured_boxes=measured,
        truth=dict(
            objects={k: dict(position=p, size=s) for k, (p, s) in objects.items()},
            support=[[cup, table]],
            nearby=[[table, chair]],
            moved=cup,
            measured_at=[3, 12, 13],
            removed_at=[12],
            side_gap_m=side_gap,
        ),
    )
    (ROOT / (name + ".json")).write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n")


if __name__ == "__main__":
    generate(
        "contact_calibration",
        {
            "cup": ([-0.60, -0.08, 0.91], [0.18, 0.18, 0.22]),
            "table": ([-0.64, 0, 0.4], [0.90, 0.72, 0.8]),
            "chair": ([0.31, 0, 0.32], [0.44, 0.45, 0.64]),
            "bin": ([1.65, 0.16, 0.26], [0.32, 0.34, 0.52]),
            "lamp": ([1.65, 0.16, 0.94], [0.25, 0.25, 0.28]),
        },
        ["cup", "table", "chair", "bin", "lamp"],
        0.28,
    )
    generate(
        "shelf_revisit",
        {
            "bottle": ([0.58, -0.05, 1.12], [0.16, 0.17, 0.32]),
            "cabinet": ([0.53, 0.03, 0.48], [0.84, 0.66, 0.96]),
            "box": ([-0.48, 0.08, 0.22], [0.40, 0.46, 0.44]),
            "basket": ([-1.63, -0.08, 0.21], [0.34, 0.30, 0.42]),
            "clock": ([-1.63, -0.08, 0.83], [0.26, 0.18, 0.30]),
        },
        ["bottle", "cabinet", "box", "basket", "clock"],
        0.39,
    )
