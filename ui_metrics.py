class RunStatsStore:
    def __init__(self, max_logs=8):
        self._max_logs = max_logs
        self._latest = None
        self._logs = []
        self._recent_runs = []  # 记录最近的运行
        self._rows = {
            "DFS": self._empty_row("DFS"),
            "BFS": self._empty_row("BFS"),
            "GREEDY BFS": self._empty_row("GREEDY BFS"),
            "A*": self._empty_row("A*"),
            "双向BFS": self._empty_row("双向BFS"),
            "Dijkstra": self._empty_row("Dijkstra"),
            "IDA*": self._empty_row("IDA*"),
            "JPS": self._empty_row("JPS"),
        }

    def record_run(self, algorithm, path, elapsed_ms):
        found = path is not None
        record = {
            "algorithm": algorithm,
            "found": found,
            "status": "已找到" if found else "未找到",
            "path_length": len(path) if found else 0,
            "elapsed_ms": f"{elapsed_ms:.2f}",
        }
        self._latest = record
        self._rows[algorithm] = {
            "algorithm": algorithm,
            "status": record["status"],
            "path_length": record["path_length"],
            "elapsed_ms": record["elapsed_ms"],
        }
        # 添加到最近运行列表
        self._recent_runs.append(
            {
                "algorithm": algorithm,
                "status": record["status"],
                "path_length": record["path_length"],
                "elapsed_ms": record["elapsed_ms"],
            }
        )
        self._recent_runs = self._recent_runs[-4:]  # 只保留最近4个

        self._logs.append(
            "{} {} {}步 {}ms".format(
                algorithm,
                record["status"],
                record["path_length"],
                record["elapsed_ms"],
            )
        )
        self._logs = self._logs[-self._max_logs :]
        return record

    def latest_summary(self):
        return self._latest

    def comparison_rows(self):
        return self._rows

    def recent_runs(self):
        """返回最近运行的记录列表"""
        return list(reversed(self._recent_runs))  # 最新的在前

    def log_entries(self):
        return list(self._logs)

    def _empty_row(self, algorithm):
        return {
            "algorithm": algorithm,
            "status": "未执行",
            "path_length": "-",
            "elapsed_ms": "-",
        }
