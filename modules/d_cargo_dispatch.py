"""D 的货物码派单与 A03 路线规划接口。"""
from .vision import decode_qr, classify_qr
from .d_a03_planning import plan_a03, START


def plan_cargo_delivery(image, destinations, start=START):
    """识别货物后查表派单。destinations 将货物码映射到目标停靠格。

    返回规划结果，不代表到站、机构可达或已经完成投递。
    """
    qr = decode_qr(image)
    if not qr["success"]:
        return {"ok": False, "reason": qr["reason"], "path": []}
    payload = qr["content"]
    if classify_qr(payload) != "cargo":
        return {"ok": False, "reason": "not_cargo_code", "path": []}
    if payload not in destinations:
        return {"ok": False, "reason": "destination_not_found", "path": []}
    target = tuple(destinations[payload])
    plan = plan_a03(start=start, goal=target)
    if not plan["analysis"]["valid"]:
        return {"ok": False, "reason": "destination_unreachable", "path": []}
    return {"ok": True, "reason": "planned", "payload": payload,
            "goal": target, "path": plan["path"],
            "length_m": plan["analysis"]["length_m"],
            "radius_m": plan["radius_m"]}
