"""类别校验接线测试：按 B 的 D6 规范，投递目标只认货物码（cargo）。"""
import copy
import json
import unittest
from pathlib import Path

from modules.d_a03_planning import GOAL, START, load_world_map
from modules.d_delivery_task import run_delivery_task
from modules.d_visual_gate import make_delivery_validator, verify_delivery_target
from modules.params import active_params
from modules.simulation import run_mission
from modules.vision import classify_qr, decode_qr, verify_qr
from modules.vision_evaluation import standard_image

ROOT = Path(__file__).resolve().parents[1]


class CategoryWiringTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(
            (ROOT / "config/d_delivery_example.json").read_text(encoding="utf-8"))
        self.cargo_img = standard_image("AGV-BIN-001")[0]

    def test_decode_qr_frozen_return_structure_unchanged(self):
        """分类另起函数包装，decode_qr 返回结构不变。"""
        r = decode_qr(standard_image("AGV-BIN-001")[0])
        self.assertEqual(set(r), {"success", "content", "reason"})

    def test_classify_matches_b_d6_spec(self):
        self.assertEqual(classify_qr("AGV-BIN-001"), "cargo")
        self.assertEqual(classify_qr("LMK-A01"), "landmark")
        self.assertEqual(classify_qr("RACK-A1-L6"), "shelf")
        self.assertEqual(classify_qr("STN-LOCKER-01"), "unknown")

    def test_verify_delivery_target_enforces_cargo(self):
        ok = verify_delivery_target(standard_image("AGV-BIN-001")[0],
                                    "AGV-BIN-001", 0.15, expected_category="cargo")
        self.assertTrue(ok["ok"])
        self.assertEqual(ok["category"], "cargo")
        for code in ("LMK-A01", "RACK-A1-L1", "STN-OTHER-01"):
            r = verify_delivery_target(standard_image(code)[0], code,
                                       0.15, expected_category="cargo")
            self.assertFalse(r["ok"])
            self.assertEqual(r["reason"], "category_mismatch")

    def test_wrapper_category_is_optional(self):
        """expected_category=None 时等同关闭类别门控（B 的前置条件未满足时）。"""
        r = verify_delivery_target(standard_image("LMK-A01")[0], "LMK-A01",
                                   0.15, expected_category=None)
        self.assertTrue(r["ok"])

    def test_demo_config_uses_cargo_target_and_enables_category(self):
        self.assertEqual(self.config["expected_category"], "cargo")
        order = next(iter(self.config["orders"].values()))
        self.assertEqual(classify_qr(order["target_qr"]), "cargo")

    def test_multi_order_config_uses_cargo_targets(self):
        """30 个教学假设订单的到站目标码统一为货物码（cargo），与演示口径一致。"""
        cfg = json.loads((ROOT / "config/d_orders_30.json").read_text(encoding="utf-8"))
        self.assertEqual(cfg["expected_category"], "cargo")
        self.assertEqual(len(cfg["orders"]), 30)
        for cargo, order in cfg["orders"].items():
            self.assertEqual(order["target_qr"], cargo)
            self.assertEqual(classify_qr(order["target_qr"]), "cargo")

    def test_main_chain_rejects_non_cargo_target(self):
        """接线生效：把目标码改成品类不符的码，主链路必须 SAFE_STOP。"""
        for code in ("LMK-A01", "RACK-A1-L1", "STN-LOCKER-01"):
            cfg = copy.deepcopy(self.config)
            next(iter(cfg["orders"].values()))["target_qr"] = code
            r = run_delivery_task(self.cargo_img, standard_image(code)[0], cfg)
            self.assertEqual(r["state"], "SAFE_STOP", code)
            self.assertEqual(r["reason"], "category_mismatch", code)

    def test_main_chain_disabled_category_keeps_old_behavior(self):
        """去掉 expected_category 后回到等 A 统一前的口径，不被类别门控拦截。"""
        cfg = copy.deepcopy(self.config)
        cfg.pop("expected_category")
        r = run_delivery_task(self.cargo_img, standard_image("AGV-BIN-001")[0], cfg)
        self.assertEqual(r["state"], "DONE")

    def test_make_delivery_validator_for_c_integration(self):
        """D 提供的回调可一行接入 run_mission，类别门控按需启用。"""
        validator = make_delivery_validator("AGV-BIN-001", 0.15)
        img = standard_image("LMK-A01")[0]
        self.assertTrue(validator(img, "LMK-A01")["ok"])  # 默认不启用类别
        strict = make_delivery_validator("AGV-BIN-001", 0.15,
                                         expected_category="cargo")
        self.assertFalse(strict(img, "LMK-A01")["ok"])
        self.assertEqual(strict(img, "LMK-A01")["reason"], "category_mismatch")

        grid, res = load_world_map()
        params = active_params()
        result = run_mission(
            grid, START, GOAL, str(ROOT / "data/qr_dataset/base.png"), params,
            expected_payload="AGV-BIN-001", identify_validator=strict,
            arm_enabled=True)
        self.assertEqual(result["state"], "DONE")
        self.assertTrue(result["visual_check"]["ok"])
        self.assertEqual(result["visual_check"]["category"], "cargo")


if __name__ == "__main__":
    unittest.main()
