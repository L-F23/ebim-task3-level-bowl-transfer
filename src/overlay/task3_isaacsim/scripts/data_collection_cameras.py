#!/usr/bin/env python3
# Copyright (c) 2026 The EBiM Benchmark Contributors
# SPDX-License-Identifier: Apache-2.0
"""Task 3 RGB camera creation and ROS 2 publishing.

This module is imported only after SimulationApp and the ROS 2 bridge have
been initialized.  Camera names and optics come from the embodiment contract;
attachment fallbacks keep the same ROS topics available for both the Robotiq
and Panda robot profiles.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import yaml


ROBOT_PRIM_PATH = "/World/Robot"
FRONT_CAMERA_SPEC = {
    "key": "front_camera",
    "label": "Stable Table Camera",
    "frame_id": "task3_front_camera_optical_frame",
    "namespace": "/isaac/front_camera",
    "render_resolution": {"width": 1280, "height": 720},
    "horizontal_fov_deg": 74.0,
    "sensor_width_mm": 12.0,
    "focus_distance_m": 1.1,
    # A zero f-stop disables depth of field in USD/Hydra.  Task 3 needs the
    # whole table (roughly 0.5--1.5 m from the robot) legible at once; a
    # photographic aperture leaves either the near bowl or far tray blurred.
    "f_stop": 0.0,
    "clip_range_m": {"near": 0.05, "far": 50.0},
    # Static close-up over the robot-side table edge.  Unlike the head camera,
    # this pose is not below the robot articulation, so arm/base vibration
    # cannot shake or roll the operator viewport.  USD cameras look along -Z;
    # this XYZ rotation keeps local +Y in the world-Z/up half-plane (zero roll).
    "world_translation_m": [-4.30, -0.72, 1.55],
    "world_rotation_deg": [43.86, 0.0, 180.0],
}

ATTACHMENT_FALLBACKS = {
    "left_wrist_camera": (
        "left_fr3v2_d405_color_frame",
        "left_fr3v2_link8",
        "left_tcp",
    ),
    "right_wrist_camera": (
        "right_fr3v2_d405_color_frame",
        "right_fr3v2_link8",
        "right_tcp",
    ),
    "head_camera": (
        "zed_mini_left_camera_frame",
        "head_camera_mounting_point",
        "head_link",
    ),
}


def load_camera_specs(config_path: Path) -> dict[str, dict[str, Any]]:
    with Path(config_path).open("r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream) or {}
    cameras = document.get("cameras")
    if not isinstance(cameras, dict) or not cameras:
        raise ValueError(f"camera config has no cameras mapping: {config_path}")
    return {str(key): dict(value) for key, value in cameras.items()}


def _find_robot_prim_by_names(stage, names: tuple[str, ...]):
    by_name = {
        prim.GetName(): prim
        for prim in stage.Traverse()
        if str(prim.GetPath()).startswith(f"{ROBOT_PRIM_PATH}/")
    }
    for name in names:
        prim = by_name.get(name)
        if prim is not None and prim.IsValid():
            return prim
    return None


def _configure_optics(camera, spec: dict[str, Any]) -> None:
    from pxr import Gf

    sensor_width = float(spec.get("sensor_width_mm", 4.8))
    horizontal_fov = math.radians(float(spec.get("horizontal_fov_deg", 90.0)))
    focal_length = sensor_width / (2.0 * math.tan(horizontal_fov / 2.0))
    resolution = spec.get("render_resolution", {})
    width = max(1, int(resolution.get("width", 640)))
    height = max(1, int(resolution.get("height", 480)))
    camera.CreateHorizontalApertureAttr(sensor_width)
    camera.CreateVerticalApertureAttr(sensor_width * height / width)
    camera.CreateFocalLengthAttr(focal_length)
    camera.CreateFocusDistanceAttr(float(spec.get("focus_distance_m", 1.0)))
    # Disable synthetic depth of field by default.  The camera streams are
    # robot observations and operator previews, so geometric sharpness across
    # the workspace is more useful than a photographic shallow-focus effect.
    camera.CreateFStopAttr(float(spec.get("f_stop", 0.0)))
    clipping = spec.get("clip_range_m", {})
    camera.CreateClippingRangeAttr(
        Gf.Vec2f(
            float(clipping.get("near", 0.02)),
            float(clipping.get("far", 20.0)),
        )
    )


def _define_attached_camera(stage, key: str, spec: dict[str, Any]) -> str:
    from pxr import Gf, UsdGeom

    configured_frame = str(spec.get("attachment_frame_name", ""))
    candidates = tuple(
        dict.fromkeys((configured_frame, *ATTACHMENT_FALLBACKS.get(key, ())))
    )
    attachment = _find_robot_prim_by_names(stage, candidates)
    if attachment is None:
        raise RuntimeError(
            f"Task 3 {key} attachment not found below {ROBOT_PRIM_PATH}; "
            f"tried: {', '.join(name for name in candidates if name)}"
        )

    camera_name = str(spec.get("camera_prim_name", "rgb_sensor"))
    camera_path = f"{attachment.GetPath()}/{camera_name}"
    camera = UsdGeom.Camera.Define(stage, camera_path)
    _configure_optics(camera, spec)
    xform = UsdGeom.XformCommonAPI(camera.GetPrim())
    translation = spec.get("local_translation_m", (0.0, 0.0, 0.0))
    rotation = spec.get("local_rotation_deg", (0.0, 0.0, 0.0))
    xform.SetTranslate(Gf.Vec3d(*[float(value) for value in translation]))
    xform.SetRotate(
        Gf.Vec3f(*[float(value) for value in rotation]),
        UsdGeom.XformCommonAPI.RotationOrderXYZ,
    )
    return camera_path


def _define_front_camera(stage, spec: dict[str, Any]) -> str:
    from pxr import Gf, UsdGeom

    camera_path = "/World/Scene/task3_front_camera"
    camera = UsdGeom.Camera.Define(stage, camera_path)
    _configure_optics(camera, spec)
    xform = UsdGeom.XformCommonAPI(camera.GetPrim())
    xform.SetTranslate(
        Gf.Vec3d(*[float(value) for value in spec["world_translation_m"]])
    )
    xform.SetRotate(
        Gf.Vec3f(*[float(value) for value in spec["world_rotation_deg"]]),
        UsdGeom.XformCommonAPI.RotationOrderXYZ,
    )
    return camera_path


def _setup_rgb_graph(key: str, camera_path: str, spec: dict[str, Any]) -> None:
    import omni.graph.core as og

    resolution = spec.get("render_resolution", {})
    width = max(1, int(resolution.get("width", 640)))
    height = max(1, int(resolution.get("height", 480)))
    namespace = str(spec["namespace"])
    frame_id = str(spec["frame_id"])
    graph_key = "".join(character if character.isalnum() else "_" for character in key)
    keys = og.Controller.Keys
    og.Controller.edit(
        {
            "graph_path": f"/ROS2_CameraGraphs/task3_{graph_key}",
            "evaluator_name": "execution",
        },
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("RunOnce", "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"),
                ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("CameraInfoPublish", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
                ("RGBPublish", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "RunOnce.inputs:execIn"),
                ("RunOnce.outputs:step", "RenderProduct.inputs:execIn"),
                ("RenderProduct.outputs:execOut", "CameraInfoPublish.inputs:execIn"),
                (
                    "RenderProduct.outputs:renderProductPath",
                    "CameraInfoPublish.inputs:renderProductPath",
                ),
                ("Context.outputs:context", "CameraInfoPublish.inputs:context"),
                ("RenderProduct.outputs:execOut", "RGBPublish.inputs:execIn"),
                (
                    "RenderProduct.outputs:renderProductPath",
                    "RGBPublish.inputs:renderProductPath",
                ),
                ("Context.outputs:context", "RGBPublish.inputs:context"),
            ],
            keys.SET_VALUES: [
                ("RenderProduct.inputs:cameraPrim", camera_path),
                ("RenderProduct.inputs:width", width),
                ("RenderProduct.inputs:height", height),
                ("CameraInfoPublish.inputs:topicName", "camera_info"),
                ("CameraInfoPublish.inputs:frameId", frame_id),
                ("CameraInfoPublish.inputs:nodeNamespace", namespace),
                ("CameraInfoPublish.inputs:resetSimulationTimeOnStop", True),
                ("RGBPublish.inputs:type", "rgb"),
                ("RGBPublish.inputs:topicName", "image_raw"),
                ("RGBPublish.inputs:frameId", frame_id),
                ("RGBPublish.inputs:nodeNamespace", namespace),
                ("RGBPublish.inputs:resetSimulationTimeOnStop", True),
            ],
        },
    )


def setup_task3_rgb_cameras(stage, camera_config_path: Path) -> dict[str, str]:
    """Create canonical Task 3 cameras and return key -> camera prim path."""
    specs = load_camera_specs(camera_config_path)
    camera_paths: dict[str, str] = {}
    for key, spec in specs.items():
        camera_path = _define_attached_camera(stage, key, spec)
        _setup_rgb_graph(key, camera_path, spec)
        camera_paths[key] = camera_path

    front_spec = dict(FRONT_CAMERA_SPEC)
    front_path = _define_front_camera(stage, front_spec)
    _setup_rgb_graph("front_camera", front_path, front_spec)
    camera_paths["front_camera"] = front_path
    return camera_paths
