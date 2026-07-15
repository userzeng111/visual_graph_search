import sys
import time

import pygame

from board import Board
from frenet_planner import FrenetLatticePlanner
from hybrid_astar import HybridAStarPlanner
from local_planner import DynamicWindowPlanner
from solver import Solver
from ui_metrics import RunStatsStore


WIDTH, HEIGHT = 1180, 760
PADDING = 18
MAP_SIZES = (25, 50, 75, 100)
ALGORITHMS = (
    ("DFS", Solver.DFS), ("BFS", Solver.BFS), ("贪心", Solver.GREEDY_BFS), ("A*", Solver.A_STAR),
    ("双向BFS", Solver.BIDIRECTIONAL_BFS), ("Dijkstra", Solver.DIJKSTRA), ("IDA*", Solver.IDA_STAR), ("JPS", Solver.JPS),
)


def load_font(size):
    for name in ("microsoftyaheiui", "microsoftyahei", "simhei", "simsun"):
        path = pygame.font.match_font(name)
        if path:
            return pygame.font.Font(path, size)
    return pygame.font.Font("assets/fonts/OpenSans-Regular.ttf", size)


def draw_button(screen, rect, label, font, selected=False, enabled=True):
    color = (80, 187, 235) if selected else (70, 77, 92)
    if not enabled:
        color = (47, 50, 60)
    pygame.draw.rect(screen, color, rect, border_radius=5)
    pygame.draw.rect(screen, (140, 153, 178), rect, 1, border_radius=5)
    text = font.render(label, True, (245, 247, 250) if enabled else (150, 150, 150))
    screen.blit(text, text.get_rect(center=rect.center))


def draw_legend(screen, font, x, y):
    items = (
        (Board.SOURCE, "起点"), (Board.TARGET, "终点"), (Board.ROBOT, "机器人"),
        (Board.WALL, "静态障碍"), (Board.DYNAMIC_OBSTACLE, "动态障碍"),
        (Board.GLOBAL_EXPLORED, "全局遍历"), (Board.GLOBAL_PATH, "全局路径"),
        (Board.LOCAL_EXPLORED, "局部候选"), (Board.LOCAL_PATH, "局部预测"),
        (Board.EXECUTED_PATH, "实际轨迹"),
    )
    for index, (color, label) in enumerate(items):
        row, col = divmod(index, 3)
        left = x + col * 102
        top = y + row * 24
        pygame.draw.rect(screen, color, (left, top + 3, 15, 15))
        screen.blit(font.render(label, True, (210, 218, 230)), (left + 20, top))


def main():
    pygame.init()
    pygame.display.set_caption("全局 + 局部路径规划演示")
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    clock = pygame.time.Clock()
    title_font, font, small_font = load_font(25), load_font(17), load_font(14)

    board_width = 730
    board = Board(screen, (PADDING, PADDING), (board_width, board_width), 50, 50)
    dwa_planner = DynamicWindowPlanner()
    frenet_planner = FrenetLatticePlanner()
    hybrid_planner = HybridAStarPlanner()
    local_planner_name = "DWA"
    stats = RunStatsStore()
    selected_algorithm = Solver.A_STAR
    selected_name = "A*"
    running = False
    message = "请生成地图，然后选择全局算法并计算路径。"
    last_step_at = 0
    obstacle_count_text = "3"
    obstacle_input_active = False

    panel_x = PADDING + board_width + 18

    def calculate_global_path():
        nonlocal message, running
        if board.source is None or board.target is None:
            message = "请先生成随机地图或设置起点、终点。"
            return
        running = False
        board.clean(clear_global=True)
        board.search_layer = "global"
        started = time.perf_counter()
        path = Solver(board).search_path(selected_algorithm)
        elapsed_ms = (time.perf_counter() - started) * 1000
        board.global_path = path or []
        board.path = board.global_path
        board.robot = board.source
        requested_obstacle_count = max(1, min(12, int(obstacle_count_text or "3")))
        if path:
            board.place_dynamic_obstacles(board.global_states(), requested_obstacle_count)
        stats.record_run(selected_name, path, elapsed_ms)
        message = (
            f"全局路径已生成，已布置 {len(board.dynamic_obstacles)}/{requested_obstacle_count} 个动态障碍。"
            if path
            else "未找到全局可行路径，请重新生成地图。"
        )

    def simulation_step():
        nonlocal running, message
        board.update_dynamic_obstacles()
        if local_planner_name == "Hybrid A*":
            trajectory, explored = hybrid_planner.plan(
                board.robot, board.target, board.walls, board.dynamic_positions(), board.rows, board.cols,
            )
            target = board.target
        else:
            planner = dwa_planner if local_planner_name == "DWA" else frenet_planner
            trajectory, explored, target = planner.plan(
                board.robot, board.global_states(), board.walls, board.dynamic_positions(), board.rows, board.cols,
            )
        trajectory = board.expand_orthogonal_trajectory(board.robot, trajectory)
        board.local_traversed = explored
        board.local_path = trajectory
        if not trajectory:
            recovery, explored = hybrid_planner.plan(
                board.robot, board.target, board.walls, board.dynamic_positions(), board.rows, board.cols,
            )
            trajectory = board.expand_orthogonal_trajectory(board.robot, recovery)
            board.local_traversed = explored
            board.local_path = trajectory
            if not trajectory:
                running = False
                message = "局部规划与 Hybrid A* 恢复规划均未找到安全轨迹，仿真已暂停。"
                return
            message = "局部规划失败，已切换 Hybrid A* 恢复轨迹。"
        board.robot = trajectory[0]
        board.executed_path.append(board.robot)
        if board.robot == board.target:
            running = False
            message = "机器人已到达终点。"
        else:
            message = f"DWA 正在避障，局部参考点：({target[0]}, {target[1]})"

    while True:
        now = pygame.time.get_ticks()
        algo_rects = []
        for index in range(len(ALGORITHMS)):
            row, col = divmod(index, 2)
            algo_rects.append(pygame.Rect(panel_x + col * 205, 82 + row * 42, 195, 34))
        size_rects = [pygame.Rect(panel_x + i * 101, 290, 93, 32) for i in range(len(MAP_SIZES))]
        maze_rect = pygame.Rect(panel_x, 340, 128, 36)
        standard_rect = pygame.Rect(panel_x + 136, 340, 128, 36)
        global_rect = pygame.Rect(panel_x + 272, 340, 128, 36)
        obstacle_input_rect = pygame.Rect(panel_x, 386, 128, 36)
        planner_rect = pygame.Rect(panel_x + 136, 386, 128, 36)
        start_rect = pygame.Rect(panel_x + 272, 386, 128, 36)
        clear_rect = pygame.Rect(panel_x, 432, 400, 32)

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
            if event.type == pygame.KEYDOWN and obstacle_input_active:
                if event.key == pygame.K_BACKSPACE:
                    obstacle_count_text = obstacle_count_text[:-1]
                elif event.unicode.isdigit() and len(obstacle_count_text) < 2:
                    candidate = obstacle_count_text + event.unicode
                    if int(candidate) <= 12:
                        obstacle_count_text = candidate
                continue
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                mouse = event.pos
                if obstacle_input_rect.collidepoint(mouse):
                    if not obstacle_input_active:
                        obstacle_count_text = ""
                    obstacle_input_active = True
                    continue
                if obstacle_input_active and not obstacle_count_text:
                    obstacle_count_text = "3"
                obstacle_input_active = False
                for index, rect in enumerate(algo_rects):
                    if rect.collidepoint(mouse):
                        selected_name, selected_algorithm = ALGORITHMS[index]
                        message = f"已选择全局规划器：{selected_name}"
                for index, rect in enumerate(size_rects):
                    if rect.collidepoint(mouse):
                        board.set_grid_size(MAP_SIZES[index], MAP_SIZES[index])
                        running = False
                        message = f"已切换为 {MAP_SIZES[index]}×{MAP_SIZES[index]} 地图，请生成随机地图。"
                if maze_rect.collidepoint(mouse):
                    board.generate_maze()
                    running = False
                    message = f"已生成有效随机地图（种子 {board.random_seed}），请计算全局路径。"
                elif standard_rect.collidepoint(mouse):
                    board.generate_maze(seed=20260714)
                    running = False
                    message = "已生成可复现的标准演示地图，请计算全局路径。"
                elif global_rect.collidepoint(mouse):
                    calculate_global_path()
                elif planner_rect.collidepoint(mouse):
                    planners = ("DWA", "Frenet-Lattice", "Hybrid A*")
                    local_planner_name = planners[(planners.index(local_planner_name) + 1) % len(planners)]
                    running = False
                    board.local_path = []
                    board.local_traversed = set()
                    message = f"已切换局部规划器：{local_planner_name}"
                elif start_rect.collidepoint(mouse):
                    if board.global_path:
                        running = not running
                        message = "DWA 局部仿真已启动。" if running else "DWA 局部仿真已暂停。"
                    else:
                        message = "请先计算全局路径。"
                elif clear_rect.collidepoint(mouse):
                    board.clean(clear_global=True)
                    running = False
                    message = "已清除路径与搜索显示。"
                else:
                    cell = board.cell_at_pixel(mouse)
                    if cell and cell not in (board.source, board.target, board.robot):
                        if cell in board.walls:
                            board.walls.remove(cell)
                        else:
                            board.walls.add(cell)
                        board.clean(clear_global=True)
                        running = False
                        message = "已修改静态障碍；请重新计算全局路径。"

        if running and now - last_step_at >= 260:
            simulation_step()
            last_step_at = now

        screen.fill((20, 23, 31))
        board.draw()
        pygame.draw.rect(screen, (142, 153, 172), (PADDING, PADDING, board_width, board_width), 1)
        screen.blit(title_font.render("全局 + 局部路径规划", True, (238, 242, 250)), (panel_x, 18))
        screen.blit(font.render(f"全局规划器：{selected_name}", True, (180, 220, 255)), (panel_x, 52))

        for index, ((name, algorithm), rect) in enumerate(zip(ALGORITHMS, algo_rects)):
            draw_button(screen, rect, name, small_font, algorithm == selected_algorithm)

        screen.blit(font.render("地图尺寸", True, (220, 224, 235)), (panel_x, 258))
        for size, rect in zip(MAP_SIZES, size_rects):
            draw_button(screen, rect, f"{size}×{size}", small_font, board.rows == size)
        draw_button(screen, maze_rect, "有效随机", small_font)
        draw_button(screen, standard_rect, "标准演示", small_font)
        draw_button(screen, global_rect, "计算全局", small_font, bool(board.global_path))
        input_color = (80, 187, 235) if obstacle_input_active else (48, 54, 67)
        pygame.draw.rect(screen, input_color, obstacle_input_rect, border_radius=5)
        pygame.draw.rect(screen, (140, 153, 178), obstacle_input_rect, 1, border_radius=5)
        value = obstacle_count_text or "-"
        screen.blit(small_font.render(f"动态数量：{value}", True, (245, 247, 250)), (obstacle_input_rect.x + 9, obstacle_input_rect.y + 10))
        draw_button(screen, planner_rect, local_planner_name, small_font, local_planner_name == "Frenet-Lattice")
        draw_button(screen, start_rect, "暂停" if running else "启动", small_font, running, bool(board.global_path))
        draw_button(screen, clear_rect, "清除显示", small_font)

        screen.blit(font.render("显示图例", True, (220, 224, 235)), (panel_x, 480))
        draw_legend(screen, small_font, panel_x, 509)
        pygame.draw.rect(screen, (35, 40, 52), (panel_x, 606, 400, 78), border_radius=5)
        screen.blit(font.render("状态", True, (180, 220, 255)), (panel_x + 10, 615))
        for index, line in enumerate((message[i:i + 29] for i in range(0, len(message), 29))):
            screen.blit(small_font.render(line, True, (220, 225, 235)), (panel_x + 10, 641 + index * 18))
        summary = stats.latest_summary()
        if summary:
            info = f"最近全局结果：{summary['algorithm']}，{summary['path_length']} 步，{summary['elapsed_ms']}ms"
            screen.blit(small_font.render(info, True, (195, 205, 220)), (panel_x, 695))
        screen.blit(small_font.render("点击“动态数量”后输入 1–12；左键地图可增删静态障碍", True, (160, 170, 185)), (panel_x, 728))
        pygame.display.flip()
        clock.tick(60)


if __name__ == "__main__":
    main()
