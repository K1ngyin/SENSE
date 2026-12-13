import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from cloud_agent.legacy.workbench import load_snapshot, run_demo_instruction, workspace_info


def run(text):
    return run_demo_instruction({"instruction": text})


class WorkbenchTests(unittest.TestCase):
    def test_snapshot_absent_and_integrations_stay_pending(self):
        info = workspace_info(load_snapshot(None))
        self.assertIsNone(info["snapshot"])
        self.assertEqual({row["status"] for row in info["integrations"]}, {"waiting"})
        self.assertEqual({row["id"] for row in info["integrations"]},
                         {"map", "pose", "camera", "yolo", "navigation"})

    def test_only_observed_fields_and_available_counts_are_exposed(self):
        with TemporaryDirectory() as folder:
            file = Path(folder) / "inspection.json"
            data = {"time": "2026-12-02T06:00:00Z", "host": "board", "domain": "0",
                    "nodes": [{"name": "/rviz", "sub": ["private"]}],
                    "samples": {"/camera/image": {"messages": 0},
                                "/diagnostics": {"messages": 5, "details": "private"},
                                "/custom": {"error": "ValueError"}}}
            receipt = {"result": data, "complete": True, "exit_code": 0}
            file.write_text(json.dumps(receipt), encoding="utf-8")
            snapshot = load_snapshot(file)
            self.assertEqual(snapshot, {"observed_at": "2026-12-02T06:00:00+00:00",
                                        "host": "board", "domain": "0", "nodes": ["/rviz"],
                                        "samples": {"/camera/image": 0, "/diagnostics": 5}})
            for invalid in ({**receipt, "complete": False},
                            {**receipt, "result": {**data, "time": "2026-12-02T06:00:00"}},
                            {**receipt, "result": {**data, "samples": {"/camera": {"messages": True}}}}):
                file.write_text(json.dumps(invalid), encoding="utf-8")
                with self.assertRaises(ValueError):
                    load_snapshot(file)

    def test_preset_full_workflow_runs_in_memory_and_state_is_per_request(self):
        preset = next(row for row in workspace_info(None)["presets"] if row["id"] == "classroom_demo")
        result = run(preset["instruction"])
        self.assertEqual((result["mode"], result["status"], result["data"]["arrived"]),
                         ("simulation", "SUCCESS", True))
        self.assertIn("generate_navigation_goal", [item["tool"] for item in result["trace"]])
        self.assertEqual(run("会议桌在哪？")["data"]["objects"], [])

    def test_search_observe_and_navigation_have_distinct_outcomes(self):
        self.assertEqual(run("镜头里有什么？")["data"]["objects"], [])
        blackboard = run("帮我找黑板")
        self.assertEqual(blackboard["status"], "NOT_FOUND")
        self.assertIn("start_exploration", [step["tool"] for step in blackboard["trace"]])
        self.assertEqual([step["tool"] for step in run("黑板在哪？")["trace"]], ["query_semantic_map"])
        row = run("前往第2排右侧过道")
        self.assertEqual(row["trace"][0]["arguments"]["region"], "第2排右侧")
        self.assertEqual(row["status"], "NOT_FOUND")
        self.assertNotIn("navigate_to_pose", [step["tool"] for step in row["trace"]])

    def test_unknown_task_with_and_without_a_configured_model(self):
        with patch.dict(os.environ, {}, clear=True), patch("cloud_agent.legacy.workbench.interpret") as classify:
            self.assertEqual(run("请完成任务")["status"], "NEEDS_CLARIFICATION")
            classify.assert_not_called()
            os.environ.update(SENSE_MODEL_URL="http://localhost/model", SENSE_MODEL="demo")
            classify.return_value = {"task": "map"}
            self.assertEqual(run("请完成任务")["trace"][0]["tool"], "get_map_summary")
            classify.side_effect = ValueError("private provider data")
            self.assertEqual(run("请完成任务")["status"], "MODEL_ERROR")

    def test_request_validation_and_no_client_backend_selection(self):
        for body in ({}, {"instruction": " "}, {"instruction": "x" * 301},
                     {"instruction": "查看小车状态", "mode": "gateway"}):
            with self.assertRaises(ValueError):
                run_demo_instruction(body)
