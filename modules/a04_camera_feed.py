"""B 侧 AGV-A04 虚拟相机帧源与「订单 → 层口码」映射（B2/B3/B4 接线件）。

作用：把 ``data/b_sensor_spec.json:a04`` 的三相机标定落成可被 C 侧
``A04TaskController`` / ``controller_a04_mission.run_a04_mission`` 直接调用的虚拟相机：

- ``inward_cargo_camera``：读货物码 ``AGV-BIN-*``（category=cargo，等于 D 侧订单
  ``target_qr``）；A Rev.2 装在二级叉随叉平移，正对料箱后向码面 195 mm，料箱在叉上
  任意叉位 0..670 可见，用于 ``IDENTIFY`` 的包裹身份确认；
- ``lower_layer_camera``：读层口牌 ``RACK-<排><组>-L<层>``（category=shelf，**不是**
  投递目标），用于 ``FORK`` 伸叉前内容校验（B4）；
- ``front_down_camera``：读地面地标 ``LMK-*``，本模块不渲染（沿用 D6 位姿集）。

帧按 ``b_sensor_spec.json`` 的镜头/码面四角像素做透视投影渲染（与
``tools/generate_b_a04_dataset.py`` 同一套标定），默认 clean 帧不带扰动，供
端到端流程复算；需要异常注入时可传 ``disturb``。不是实物相机实测。
"""
from functools import lru_cache

from .vision import classify_qr


# 默认排架号：六组货架 2 排×3 组（A1/A2/A3/B1/B2/B3），每架 L1–L6 六层。
# 端到端任务若未指定 rack，按 A1 架示例，可用 rack / plate_code 参数覆盖。
DEFAULT_RACK = "A1"


@lru_cache(maxsize=1)
def _a04():
    from .sensor_model import a04_spec
    return a04_spec()


def normalize_layer(layer) -> str:
    """把 ``l6``/``L6`` 规范为 ``L6``，非法层名抛 ValueError。"""
    name = str(layer).strip().upper()
    if name not in _a04()["baseline"]["layers"]:
        raise ValueError(f"未知货架层：{layer!r}（应为 L1..L6）")
    return name


def default_plate_code(layer: str, rack: str = None) -> str:
    """层口牌码：``RACK-<排 A/B><组 1–3>-L<层>``，默认排架 ``A1``。"""
    name = normalize_layer(layer)
    rack_name = str(rack).strip().upper() if rack else DEFAULT_RACK
    code = f"RACK-{rack_name}-{name}"
    if classify_qr(code) != "shelf":
        raise ValueError(f"层口牌码不符合 RACK-<排><组>-L<层> 规范：{code!r}")
    return code


def layer_from_height_m(height_m, tol: float = 1e-6) -> str:
    """按 A04 层高 0.30 m 把订单 ``height_m`` 映射到 L1..L6。"""
    value = float(height_m)
    a04 = _a04()
    layers = a04["baseline"]["layers"]
    h_map = a04["baseline"]["layer_height_mm"]
    h_layer = float(h_map["L1"]) / 1000.0
    n = round(value / h_layer)
    if n < 1 or n > len(a04["baseline"]["layers"]) or abs(n * h_layer - value) > tol:
        raise ValueError(f"订单层高 {height_m!r} m 不是 0.30 m 的整数倍层位（L1..L6 为 0.30–1.80 m）")
    return a04["baseline"]["layers"][n - 1]


def plate_code_for_order(order: dict, rack: str = None) -> str:
    """由 D 侧订单（``height_m`` 必填、可选 ``rack``/``layer_code``）得到层口牌码。

    订单的 ``target_qr`` 是货物码 ``AGV-BIN-*``（cargo），**不**用作层口码；
    层口牌码只由货架/层位决定（shelf）。
    """
    if not isinstance(order, dict):
        raise ValueError("订单必须为 dict")
    if order.get("layer_code"):
        code = str(order["layer_code"])
        if classify_qr(code) != "shelf":
            raise ValueError(f"订单 layer_code 必须是 RACK-* 层口牌码：{code!r}")
        return code
    if "height_m" not in order:
        raise ValueError("订单缺少 height_m，无法确定层位")
    layer = normalize_layer(order["layer"]) if order.get("layer") else layer_from_height_m(order["height_m"])
    return default_plate_code(layer, rack=order.get("rack") or rack)


def _qr_patch(payload: str):
    """与 D 的 standard_image 同口径：version 1、纠错 M、静区 4 模块。"""
    import cv2
    import numpy as np
    import qrcode
    qr = qrcode.QRCode(version=1, error_correction=qrcode.constants.ERROR_CORRECT_M,
                       box_size=10, border=4)
    qr.add_data(payload)
    qr.make(fit=False)
    return cv2.cvtColor(np.asarray(qr.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)


def render_projected_frame(payload: str, corners_px, width: int, height: int):
    """把二维码按四角像素透视投影到相机视图（白底），返回 BGR 图像。"""
    import cv2
    import numpy as np
    patch = _qr_patch(payload)
    h, w = patch.shape[:2]
    src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    matrix = cv2.getPerspectiveTransform(src, np.float32(corners_px))
    return cv2.warpPerspective(patch, matrix, (width, height),
                               flags=cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_CONSTANT,
                               borderValue=(255, 255, 255))


class SyntheticA04CameraFeed:
    """按 A04 标称几何渲染货叉 0 mm / 扫码位相机帧的虚拟帧源。

    用法（C 侧）::

        feed = SyntheticA04CameraFeed(cargo_code="AGV-BIN-001",
                                      plate_code="RACK-A1-L6", layer="L6")
        image = feed("lower_layer_camera", {"layer": "L6", "lift_mm": 1330.0})
        image = feed("inward_cargo_camera", {"fork_x_mm": 0.0})

    未配置的相机（如 ``front_down_camera``）返回 ``None``。
    """

    def __init__(self, cargo_code: str = None, plate_code: str = None,
                 layer: str = "L6", spec=None, disturb: dict = None):
        self.a04 = _a04() if spec is None else spec
        self.layer = normalize_layer(layer)
        self.cargo_code = cargo_code
        self.plate_code = plate_code if plate_code is not None else default_plate_code(self.layer)
        self.disturb = dict(disturb) if disturb else None
        self.calls = []

    def _disturb(self, image, index: int):
        if not self.disturb:
            return image
        from .image_disturbance import disturb_image
        params = dict(self.disturb)
        params.setdefault("seed", 42 + index)
        return disturb_image(image, **params)

    def frame(self, camera: str, context: dict = None):
        from .sensor_model import cargo_camera_geometry, layer_scan_geometry
        ctx = dict(context or {})
        index = len(self.calls)
        if camera == "inward_cargo_camera":
            payload = self.cargo_code
            if payload is None:
                return None
            width, height = self.a04["cameras"]["inward_cargo_camera"]["resolution_px"]
            corners = cargo_camera_geometry(self.a04)["code_corners_px"]
        elif camera == "lower_layer_camera":
            layer = normalize_layer(ctx.get("layer") or self.layer)
            payload = self.plate_code
            width, height = self.a04["cameras"]["lower_layer_camera"]["resolution_px"]
            corners = layer_scan_geometry(layer, self.a04)["code_corners_px"]
        else:
            return None
        image = render_projected_frame(payload, corners, width, height)
        image = self._disturb(image, index)
        self.calls.append({"camera": camera, "payload": payload,
                           "layer": ctx.get("layer") or self.layer,
                           "lift_mm": ctx.get("lift_mm"),
                           "fork_x_mm": ctx.get("fork_x_mm")})
        return image

    def __call__(self, camera: str, context: dict = None):
        return self.frame(camera, context)
