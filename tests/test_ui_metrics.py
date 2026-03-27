import unittest

from ui_metrics import RunStatsStore


class RunStatsStoreTests(unittest.TestCase):
    def test_record_run_updates_latest_summary_and_comparison(self):
        store = RunStatsStore()

        record = store.record_run("BFS", [(0, 0), (0, 1), (0, 2)], 12.3456)

        self.assertEqual(record["algorithm"], "BFS")
        self.assertTrue(record["found"])
        self.assertEqual(record["path_length"], 3)
        self.assertEqual(record["elapsed_ms"], "12.35")
        self.assertEqual(store.latest_summary()["algorithm"], "BFS")
        self.assertEqual(store.comparison_rows()["BFS"]["status"], "已找到")

    def test_record_run_marks_missing_path(self):
        store = RunStatsStore()

        record = store.record_run("DFS", None, 7.0)

        self.assertFalse(record["found"])
        self.assertEqual(record["path_length"], 0)
        self.assertEqual(store.comparison_rows()["DFS"]["status"], "未找到")

    def test_record_run_appends_log_entries(self):
        store = RunStatsStore()

        store.record_run("DFS", [(0, 0)], 3.2)
        store.record_run("BFS", None, 4.8)

        logs = store.log_entries()

        self.assertEqual(len(logs), 2)
        self.assertEqual(logs[0], "DFS 已找到 1步 3.20ms")
        self.assertEqual(logs[1], "BFS 未找到 0步 4.80ms")

    def test_log_entries_keep_recent_history_only(self):
        store = RunStatsStore(max_logs=3)

        store.record_run("DFS", [(0, 0)], 1)
        store.record_run("BFS", [(0, 0)], 2)
        store.record_run("GREEDY BFS", [(0, 0)], 3)
        store.record_run("A*", [(0, 0)], 4)

        self.assertEqual(
            store.log_entries(),
            [
                "BFS 已找到 1步 2.00ms",
                "GREEDY BFS 已找到 1步 3.00ms",
                "A* 已找到 1步 4.00ms",
            ],
        )


if __name__ == "__main__":
    unittest.main()
