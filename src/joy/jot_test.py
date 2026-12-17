'''
手柄键位测试脚本
实时显示所有轴（摇杆/扳机）和按键（按钮）的状态，并在终端记录每次变化。
运行：python joy_test.py [手柄序号，默认 0]
退出：关闭窗口 / 按 ESC / Ctrl+C
'''
import sys
import time
import pygame

WIN_W, WIN_H = 900, 640
FPS = 60
AXIS_DEADZONE = 0.05


def load_font(size, bold=False):
    for path in (r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\simhei.ttf"):
        try:
            return pygame.font.Font(path, size)
        except Exception:
            pass
    return pygame.font.SysFont(None, size, bold=bold)


def axis_to_bar(v):
    """把 -1~1 的轴值映射为 0~1 的填充比例，中间位 0.5"""
    return max(0.0, min(1.0, (v + 1.0) / 2.0))


def main():
    index = 0
    if len(sys.argv) > 1:
        try:
            index = int(sys.argv[1])
        except ValueError:
            print(f"无效的手柄序号：{sys.argv[1]}")
            return

    pygame.init()
    pygame.joystick.init()
    count = pygame.joystick.get_count()
    if count == 0:
        print("没有找到手柄！请确认手柄已连接。")
        return

    print(f"检测到 {count} 个手柄：")
    for i in range(count):
        j = pygame.joystick.Joystick(i)
        j.init()
        print(f"  [{i}] {j.get_name()}  "
              f"轴={j.get_numaxes()} 按键={j.get_numbuttons()} 帽={j.get_numhats()}")
        j.quit()

    if not (0 <= index < count):
        print(f"手柄序号 {index} 超出范围（有效 0~{count - 1}）")
        return

    joy = pygame.joystick.Joystick(index)
    joy.init()

    num_axes = joy.get_numaxes()
    num_buttons = joy.get_numbuttons()
    num_hats = joy.get_numhats()

    screen = pygame.display.set_mode((WIN_W, WIN_H))
    pygame.display.set_caption(f"手柄测试 - [{index}] {joy.get_name()}")
    clock = pygame.time.Clock()

    font_title = load_font(20)
    font = load_font(16)
    font_small = load_font(13)

    # 记录上一帧状态，用于检测变化
    prev_axes = [0.0] * num_axes
    prev_buttons = [0] * num_buttons
    prev_hats = [(0, 0)] * num_hats
    # 最近一次变化的时间戳，用于高亮
    axis_flash = [0.0] * num_axes
    button_flash = [0.0] * num_buttons
    hat_flash = [0.0] * num_hats

    print(f"\n手柄名称：{joy.get_name()}")
    print(f"轴数量：{num_axes}  按键数量：{num_buttons}  帽数量：{num_hats}")
    print("===== 开始测试，操作手柄查看键位，ESC/关闭窗口退出 =====\n")

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                running = False

        pygame.event.pump()
        now = time.time()

        # ---------- 读取状态并记录变化 ----------
        axes = [joy.get_axis(i) for i in range(num_axes)]
        buttons = [joy.get_button(i) for i in range(num_buttons)]
        hats = [joy.get_hat(i) for i in range(num_hats)]

        for i in range(num_axes):
            v = axes[i]
            if abs(v - prev_axes[i]) > AXIS_DEADZONE:
                axis_flash[i] = now
                print(f"[轴 {i}] {prev_axes[i]:+.2f} -> {v:+.2f}")
                prev_axes[i] = v
        for i in range(num_buttons):
            if buttons[i] != prev_buttons[i]:
                button_flash[i] = now
                print(f"[按键 {i}] {'按下' if buttons[i] else '松开'}")
                prev_buttons[i] = buttons[i]
        for i in range(num_hats):
            if hats[i] != prev_hats[i]:
                hat_flash[i] = now
                print(f"[帽 {i}] {prev_hats[i]} -> {hats[i]}")
                prev_hats[i] = hats[i]

        # ---------- 绘制 ----------
        screen.fill((22, 24, 30))

        title = font_title.render(
            f"手柄[{index}] {joy.get_name()}   轴:{num_axes} 按键:{num_buttons} 帽:{num_hats}",
            True, (235, 235, 240))
        screen.blit(title, (20, 14))

        hint = font_small.render("按 ESC 或关闭窗口退出", True, (140, 145, 155))
        screen.blit(hint, (WIN_W - hint.get_width() - 20, 18))

        # ---- 轴区域 ----
        y = 56
        screen.blit(font.render("轴（Axis）", True, (180, 190, 210)), (20, y))
        y += 26
        for i in range(num_axes):
            v = axes[i]
            label = font_small.render(f"A{i}", True, (220, 220, 225))
            screen.blit(label, (20, y))

            bar_x, bar_w, bar_h = 70, 420, 18
            # 底色
            pygame.draw.rect(screen, (50, 54, 64), (bar_x, y, bar_w, bar_h), border_radius=4)
            # 中位线
            pygame.draw.line(screen, (90, 95, 110),
                             (bar_x + bar_w // 2, y),
                             (bar_x + bar_w // 2, y + bar_h), 1)
            # 填充（从中间向两侧）
            ratio = axis_to_bar(v)
            mid = bar_x + bar_w // 2
            if ratio >= 0.5:
                fx = mid
                fw = int((ratio - 0.5) * bar_w)
            else:
                fw = int((0.5 - ratio) * bar_w)
                fx = mid - fw
            flash = (now - axis_flash[i]) < 0.15
            color = (255, 200, 80) if flash else (90, 170, 255)
            if fw > 0:
                pygame.draw.rect(screen, color, (fx, y, fw, bar_h), border_radius=4)

            val_text = font_small.render(f"{v:+.3f}", True, (230, 230, 235))
            screen.blit(val_text, (bar_x + bar_w + 12, y + 1))
            y += 26

        # ---- 按键区域 ----
        y += 8
        screen.blit(font.render("按键（Button）", True, (180, 190, 210)), (20, y))
        y += 28

        btn_size = 46
        gap = 10
        per_row = 10
        max_btn_x = 20
        for i in range(num_buttons):
            row = i // per_row
            col = i % per_row
            bx = 20 + col * (btn_size + gap)
            by = y + row * (btn_size + gap)
            max_btn_x = max(max_btn_x, bx + btn_size)

            pressed = buttons[i] == 1
            flash = (now - button_flash[i]) < 0.2
            if pressed:
                fill = (255, 200, 80) if flash else (80, 200, 120)
                text_color = (20, 20, 20)
            else:
                fill = (52, 56, 68)
                text_color = (200, 205, 215)
            pygame.draw.rect(screen, fill, (bx, by, btn_size, btn_size), border_radius=8)
            txt = font.render(str(i), True, text_color)
            screen.blit(txt, (bx + (btn_size - txt.get_width()) // 2,
                              by + (btn_size - txt.get_height()) // 2))

        y += ((max(1, num_buttons) - 1) // per_row + 1) * (btn_size + gap) + 8

        # ---- 帽区域 ----
        if num_hats > 0:
            screen.blit(font.render("方向帽（Hat）", True, (180, 190, 210)), (20, y))
            y += 28
            for i, h in enumerate(hats):
                flash = (now - hat_flash[i]) < 0.2
                color = (255, 200, 80) if flash else (230, 230, 235)
                txt = font_small.render(f"H{i}: ({h[0]:+d}, {h[1]:+d})", True, color)
                screen.blit(txt, (20 + i * 160, y))

        # ---- 底部汇总 ----
        summary = (
            f"当前按下的按键: {[i for i, b in enumerate(buttons) if b] or '无'}   "
            f"轴值: {[round(v, 2) for v in axes]}"
        )
        summary_surf = font_small.render(summary, True, (150, 155, 170))
        screen.blit(summary_surf, (20, WIN_H - 28))

        pygame.display.flip()
        clock.tick(FPS)

    joy.quit()
    pygame.quit()
    print("测试结束。")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n测试结束。")
        pygame.quit()
