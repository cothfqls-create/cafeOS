"""Offline, hardware-free compatibility baseline for the pinned team contract.

Run: python3 tests/integration_contract_smoke.py /path/to/cafe_interfaces
This checks message/data contracts and existing pure Modbus framing, not ROS
transport, physical motion, or the missing cup-pick implementation.
"""
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if len(sys.argv) != 2:
    raise SystemExit("Usage: python3 tests/integration_contract_smoke.py TEAM_SOURCE_ROOT")
team_root = Path(sys.argv.pop()).resolve()
sys.path.insert(0, str(team_root / "cafe_common"))
sys.path.insert(0, str(ROOT / "modules/manipulation/solbin_doosan/src"))

from cafe_common import messages, names
from cafe_common.errors import MessageError
from cafe_common.recipes import build_steps, load, split_steps
from modbus_rtu import frame, read_holding, response_words, value, validate_write_reply


class ContractSmoke(unittest.TestCase):
    def test_recipe_roundtrip(self):
        for code in load("recipes"):
            with self.subTest(menu=code):
                order = messages.parse_order(messages.make_order(code, "TABLE-01"))
                steps = build_steps(order["menu"], order["options"])
                self.assertEqual(messages.parse_task(
                    messages.make_task("smoke", names.MAKE, steps=steps),
                    names.ARM_TASKS)["steps"], steps)
                omx, arm = split_steps(steps)
                self.assertEqual(omx + arm, steps)
                self.assertTrue(arm)

    def test_option_roundtrip(self):
        order = messages.parse_order(messages.make_order(
            "RCP-COLDBREW", "TABLE-01", [{"code": "OPT-NO-ICE", "count": 1},
                                         {"code": "OPT-EXTRA-SHOT", "count": 1}]))
        amounts = {s["material"]: s["qty"] for s in build_steps(order["menu"], order["options"])}
        self.assertEqual(amounts, {"MAT-001": 90, "MAT-002": 110})

    def test_bad_menu_and_options(self):
        cases = [
            ("RCP-NOPE", [], "UNKNOWN_MENU"),
            ("RCP-COLDBREW", [{"code": "OPT-NOPE", "count": 1}], "UNKNOWN_OPTION"),
            ("RCP-LEMON-ADE", [{"code": "OPT-EXTRA-SHOT", "count": 1}], "OPTION_NOT_ALLOWED"),
            ("RCP-COLDBREW", [{"code": "OPT-EXTRA-SHOT", "count": 3}], "INVALID_OPTION_COUNT"),
            ("RCP-COLDBREW", [{"code": "OPT-LESS-ICE", "count": 1},
                             {"code": "OPT-NO-ICE", "count": 1}], "OPTION_CONFLICT"),
        ]
        for menu, options, code in cases:
            with self.subTest(code=code), self.assertRaises(MessageError) as caught:
                messages.make_order(menu, "TABLE-01", options)
            self.assertEqual(caught.exception.code, code)

    def test_invalid_amounts(self):
        for qty in [0, -1, float("nan"), True, "60"]:
            with self.subTest(qty=qty), self.assertRaises(MessageError):
                messages.parse_task(json.dumps({
                    "task_id": "smoke-test", "order_id": "smoke", "task": names.MAKE,
                    "steps": [{"material": "MAT-001", "qty": qty, "unit": "ml"}]
                }))

    def test_pickup_and_load_contract(self):
        place = load("locations")["pickup"]
        pickup = messages.parse_task(messages.make_task(
            "smoke", names.GO_PICKUP, location=place), names.SERVING_TASKS)
        load_goal = messages.parse_task(messages.make_task(
            "smoke", names.LOAD, location=place, cup_location=None), names.ARM_TASKS)
        self.assertEqual(pickup["location"], load_goal["location"])
        self.assertNotEqual(pickup["task_id"], load_goal["task_id"])
        self.assertTrue(messages.parse_result(messages.make_result(load_goal["task_id"]), names.LOAD)["success"])
        with self.assertRaises(MessageError):
            messages.parse_result(messages.make_result("smoke-MAKE"), names.MAKE)

    def test_action_and_topic_names_are_distinct(self):
        endpoints = [names.ORDER_SERVICE, names.ARM_TASK, names.OMX_TASK,
                     names.SERVING_TASK, names.REQUEST, names.ORDER_STATUS,
                     names.ARM_STATUS, names.OMX_STATUS, names.SERVING_STATUS]
        self.assertEqual(len(endpoints), len(set(endpoints)))
        self.assertTrue(all(x.startswith("/cafe/") for x in endpoints))


class ExistingModbusSmoke(unittest.TestCase):
    def test_standard_read_frame_crc(self):
        self.assertEqual(read_holding(1, 0, 1).hex(), "010300000001840a")

    def test_response_and_signed_current(self):
        words = response_words(frame(bytes.fromhex("010302fffe")), 1, 1)
        self.assertEqual(value(words, 574, 2, signed=True), -2)

    def test_bad_crc_rejected(self):
        good = frame(bytes.fromhex("0103020001"))
        with self.assertRaises(RuntimeError):
            response_words(good[:-1] + bytes([good[-1] ^ 1]), 1, 1)

    def test_write_reply_validation(self):
        packet = frame(bytes.fromhex("010600000001"))
        validate_write_reply(packet, packet)
        with self.assertRaises(RuntimeError):
            validate_write_reply(packet[:-1], packet)


if __name__ == "__main__":
    unittest.main(verbosity=2)
