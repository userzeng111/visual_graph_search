import pygame
import sys
import time
import random

from solver import Solver
from board import Board
from ui_metrics import RunStatsStore


def load_ui_font(size):
    candidate_fonts = [
        "microsoftyaheiui",
        "microsoftyahei",
        "simhei",
        "simsun",
    ]

    for font_name in candidate_fonts:
        font_path = pygame.font.match_font(font_name)
        if font_path:
            return pygame.font.Font(font_path, size)

    return pygame.font.Font("assets/fonts/OpenSans-Regular.ttf", size)


def main():
    width = 900
    height = 600

    padding = 20

    pygame.init()
    screen = pygame.display.set_mode((width, height))

    # 字体
    OPEN_SANS = "assets/fonts/OpenSans-Regular.ttf"
    smallFont = pygame.font.Font(OPEN_SANS, 20)
    mediumFont = pygame.font.Font(OPEN_SANS, 28)
    uiSmallFont = load_ui_font(18)
    uiMediumFont = load_ui_font(24)
    uiButtonFont = load_ui_font(22)

    # 计算棋盘区域尺寸
    board_width = ((2 / 3) * width) - (padding * 2)
    board_height = height - (padding * 2)

    board = Board(screen, (padding, padding), (board_width, board_height), 25, 25)
    stats_store = RunStatsStore()

    def run_algorithm(algorithm, algorithm_name):
        if board.source is None or board.target is None:
            return

        solver = Solver(board)
        board.clean()

        started_at = time.perf_counter()
        board.path = solver.search_path(algorithm)
        elapsed_ms = (time.perf_counter() - started_at) * 1000

        stats_store.record_run(algorithm_name, board.path, elapsed_ms)

    # 按钮布局常量
    button_height = 36
    button_gap = 6
    panel_x = int((2 / 3) * width + padding)
    panel_width = int((width / 3) - padding * 2)
    half_width = (panel_width - button_gap) // 2

    while True:
        # 检查是否关闭窗口
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                sys.exit()

        screen.fill((0, 0, 0))
        board.draw()

        # 算法标签
        algo_label_y = padding
        algoLabel = uiSmallFont.render("寻路算法", True, (200, 200, 200))
        screen.blit(algoLabel, (panel_x, algo_label_y))

        # 算法按钮区域（两列布局，4行）
        algo_start_y = algo_label_y + 22

        # 左列按钮
        # DFS 按钮
        dfsButton = pygame.Rect(panel_x, algo_start_y, half_width, button_height)
        buttonText = uiButtonFont.render("DFS", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = dfsButton.center
        pygame.draw.rect(screen, (255, 255, 255), dfsButton)
        screen.blit(buttonText, buttonRect)

        # GREEDY BFS 按钮
        greedyBfsButton = pygame.Rect(
            panel_x,
            algo_start_y + button_height + button_gap,
            half_width,
            button_height,
        )
        buttonText = uiButtonFont.render("GREEDY", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = greedyBfsButton.center
        pygame.draw.rect(screen, (255, 255, 255), greedyBfsButton)
        screen.blit(buttonText, buttonRect)

        # 双向BFS 按钮
        bidirectionalButton = pygame.Rect(
            panel_x,
            algo_start_y + 2 * (button_height + button_gap),
            half_width,
            button_height,
        )
        buttonText = uiButtonFont.render("双向BFS", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = bidirectionalButton.center
        pygame.draw.rect(screen, (200, 255, 200), bidirectionalButton)
        screen.blit(buttonText, buttonRect)

        # IDA* 按钮
        idaStarButton = pygame.Rect(
            panel_x,
            algo_start_y + 3 * (button_height + button_gap),
            half_width,
            button_height,
        )
        buttonText = uiButtonFont.render("IDA*", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = idaStarButton.center
        pygame.draw.rect(screen, (255, 220, 200), idaStarButton)
        screen.blit(buttonText, buttonRect)

        # 右列按钮
        right_col_x = panel_x + half_width + button_gap

        # BFS 按钮
        bfsButton = pygame.Rect(right_col_x, algo_start_y, half_width, button_height)
        buttonText = uiButtonFont.render("BFS", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = bfsButton.center
        pygame.draw.rect(screen, (255, 255, 255), bfsButton)
        screen.blit(buttonText, buttonRect)

        # A* 按钮
        aStarButton = pygame.Rect(
            right_col_x,
            algo_start_y + button_height + button_gap,
            half_width,
            button_height,
        )
        buttonText = uiButtonFont.render("A*", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = aStarButton.center
        pygame.draw.rect(screen, (255, 255, 255), aStarButton)
        screen.blit(buttonText, buttonRect)

        # Dijkstra 按钮
        dijkstraButton = pygame.Rect(
            right_col_x,
            algo_start_y + 2 * (button_height + button_gap),
            half_width,
            button_height,
        )
        buttonText = uiButtonFont.render("Dijkstra", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = dijkstraButton.center
        pygame.draw.rect(screen, (200, 200, 255), dijkstraButton)
        screen.blit(buttonText, buttonRect)

        # JPS 按钮
        jpsButton = pygame.Rect(
            right_col_x,
            algo_start_y + 3 * (button_height + button_gap),
            half_width,
            button_height,
        )
        buttonText = uiButtonFont.render("JPS", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = jpsButton.center
        pygame.draw.rect(screen, (200, 255, 255), jpsButton)
        screen.blit(buttonText, buttonRect)

        # 操作按钮区域
        ops_label_y = algo_start_y + 4 * (button_height + button_gap) + 8
        opsLabel = uiSmallFont.render("操作", True, (200, 200, 200))
        screen.blit(opsLabel, (panel_x, ops_label_y))

        ops_start_y = ops_label_y + 22

        # 清空路径按钮
        cleanButton = pygame.Rect(panel_x, ops_start_y, half_width, button_height)
        buttonText = uiButtonFont.render("清空路径", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = cleanButton.center
        pygame.draw.rect(screen, (255, 255, 255), cleanButton)
        screen.blit(buttonText, buttonRect)

        # 重置棋盘按钮
        resetButton = pygame.Rect(
            right_col_x,
            ops_start_y,
            half_width,
            button_height,
        )
        buttonText = uiButtonFont.render("重置棋盘", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = resetButton.center
        pygame.draw.rect(screen, (255, 255, 255), resetButton)
        screen.blit(buttonText, buttonRect)

        # 随机迷宫按钮
        randomMazeButton = pygame.Rect(
            panel_x,
            ops_start_y + button_height + button_gap,
            panel_width,
            button_height,
        )
        buttonText = uiButtonFont.render("随机迷宫", True, (0, 0, 0))
        buttonRect = buttonText.get_rect()
        buttonRect.center = randomMazeButton.center
        pygame.draw.rect(screen, (255, 200, 200), randomMazeButton)
        screen.blit(buttonText, buttonRect)

        # 信息区域 - 使用表格布局
        info_start_y = ops_start_y + 2 * (button_height + button_gap) + 12
        comparison_rows = stats_store.comparison_rows()
        log_entries = stats_store.log_entries()

        # 最近运行结果区域
        resultLabel = uiSmallFont.render("最近运行结果", True, (180, 220, 255))
        screen.blit(resultLabel, (panel_x, info_start_y))

        # 表头
        header_y = info_start_y + 22
        header_bg = pygame.Rect(panel_x, header_y, panel_width, 20)
        pygame.draw.rect(screen, (50, 50, 70), header_bg)

        col_algo = panel_x + 4
        col_status = panel_x + 65
        col_steps = panel_x + 115
        col_time = panel_x + 165

        header_font = load_ui_font(13)
        screen.blit(
            header_font.render("算法", True, (200, 200, 200)), (col_algo, header_y + 3)
        )
        screen.blit(
            header_font.render("状态", True, (200, 200, 200)),
            (col_status, header_y + 3),
        )
        screen.blit(
            header_font.render("步数", True, (200, 200, 200)), (col_steps, header_y + 3)
        )
        screen.blit(
            header_font.render("耗时", True, (200, 200, 200)), (col_time, header_y + 3)
        )

        # 表格内容 - 只显示最近运行的4个
        recent_algorithms = stats_store.recent_runs()
        row_height = 18
        content_start_y = header_y + 20

        for index, row in enumerate(recent_algorithms[:4]):
            row_y = content_start_y + index * row_height
            # 交替行背景色
            if index % 2 == 0:
                row_bg = pygame.Rect(panel_x, row_y, panel_width, row_height)
                pygame.draw.rect(screen, (35, 35, 45), row_bg)

            # 状态颜色
            status_color = (
                (100, 255, 100)
                if row["status"] == "已找到"
                else (255, 100, 100)
                if row["status"] == "未找到"
                else (180, 180, 180)
            )

            screen.blit(
                header_font.render(row["algorithm"], True, (255, 255, 255)),
                (col_algo, row_y + 2),
            )
            screen.blit(
                header_font.render(row["status"], True, status_color),
                (col_status, row_y + 2),
            )
            screen.blit(
                header_font.render(str(row["path_length"]), True, (255, 255, 255)),
                (col_steps, row_y + 2),
            )
            screen.blit(
                header_font.render(
                    str(row["elapsed_ms"]) + "ms", True, (255, 255, 255)
                ),
                (col_time, row_y + 2),
            )

        # 运行日志区域
        log_title_y = content_start_y + 4 * row_height + 12
        logLabel = uiSmallFont.render("运行日志", True, (180, 220, 255))
        screen.blit(logLabel, (panel_x, log_title_y))

        log_box = pygame.Rect(panel_x, log_title_y + 22, panel_width, 54)
        pygame.draw.rect(screen, (25, 25, 35), log_box)
        pygame.draw.rect(screen, (80, 80, 100), log_box, 1)

        visible_logs = log_entries[-3:] if log_entries else ["等待执行算法..."]
        for index, line in enumerate(visible_logs):
            # 添加序号
            log_text = f"{index + 1}. {line}" if log_entries else line
            text = header_font.render(log_text, True, (200, 200, 200))
            screen.blit(text, (log_box.x + 8, log_box.y + 6 + index * 16))

        # 鼠标操作
        left, _, right = pygame.mouse.get_pressed()

        if left == 1:
            mouse = pygame.mouse.get_pos()

            # 点击 DFS 按钮
            if dfsButton.collidepoint(mouse):
                run_algorithm(Solver.DFS, "DFS")
                time.sleep(0.2)

            # 点击 BFS 按钮
            elif bfsButton.collidepoint(mouse):
                run_algorithm(Solver.BFS, "BFS")
                time.sleep(0.2)

            # 点击 GREEDY BFS 按钮
            elif greedyBfsButton.collidepoint(mouse):
                run_algorithm(Solver.GREEDY_BFS, "GREEDY BFS")
                time.sleep(0.2)

            # 点击 A* 按钮
            elif aStarButton.collidepoint(mouse):
                run_algorithm(Solver.A_STAR, "A*")
                time.sleep(0.2)

            # 点击双向BFS 按钮
            elif bidirectionalButton.collidepoint(mouse):
                run_algorithm(Solver.BIDIRECTIONAL_BFS, "双向BFS")
                time.sleep(0.2)

            # 点击 Dijkstra 按钮
            elif dijkstraButton.collidepoint(mouse):
                run_algorithm(Solver.DIJKSTRA, "Dijkstra")
                time.sleep(0.2)

            # 点击 IDA* 按钮
            elif idaStarButton.collidepoint(mouse):
                run_algorithm(Solver.IDA_STAR, "IDA*")
                time.sleep(0.2)

            # 点击 JPS 按钮
            elif jpsButton.collidepoint(mouse):
                run_algorithm(Solver.JPS, "JPS")
                time.sleep(0.2)

            # 点击清空路径按钮
            elif cleanButton.collidepoint(mouse):
                board.clean()
                time.sleep(0.2)

            # 点击重置棋盘按钮
            elif resetButton.collidepoint(mouse):
                board.reset()
                time.sleep(0.2)

            # 点击随机迷宫按钮
            elif randomMazeButton.collidepoint(mouse):
                board.reset()
                # 随机生成迷宫墙壁
                wall_count = int(board.rows * board.cols * 0.25)
                all_positions = [
                    (i, j) for i in range(board.rows) for j in range(board.cols)
                ]
                random.shuffle(all_positions)
                for pos in all_positions[:wall_count]:
                    board.walls.add(pos)
                # 随机设置起点和终点
                free_positions = [
                    p for p in all_positions[wall_count:] if p not in board.walls
                ]
                if len(free_positions) >= 2:
                    board.source = free_positions[0]
                    board.target = free_positions[1]
                board.draw()
                time.sleep(0.2)

            # 左键点击格子，设置墙体
            else:
                for row in board.cells:
                    for cell in row:
                        if cell.rect.collidepoint(mouse):
                            board.walls.add(cell.position)

        elif right == 1:
            mouse = pygame.mouse.get_pos()

            # 右键点击格子，先设置起点，再设置终点
            for row in board.cells:
                for cell in row:
                    if cell.rect.collidepoint(mouse):
                        if board.source is None:
                            board.source = cell.position
                        elif board.target is None:
                            board.target = cell.position

            time.sleep(0.1)

        pygame.display.flip()


if __name__ == "__main__":
    main()
