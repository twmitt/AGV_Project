"""D 负责二维码识别与路径分析测试。"""
import unittest
from modules.vision import decode_qr
from modules.path_analysis import analyze_path


class AlgorithmTests(unittest.TestCase):
    def test_empty_image(self):
        self.assertFalse(decode_qr(None)["success"])

    def test_path_length(self):
        result = analyze_path([[0, 0]], [(0, 0), (1, 0)], 0.1)
        self.assertTrue(result["valid"])
        self.assertAlmostEqual(result["length_m"], 0.1)
