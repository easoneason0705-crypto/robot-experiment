'''手持标定 AprilTag，仅启用视觉模式，不启动电机。'''

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from envs.frozen_lake_env import MAPS
from sdk.SerialThread import SerialThread


def stable_tag(rdp):
    '''Ignore the cached sample and require three consecutive fresh detections.'''
    previous = rdp.get_vision()
    deadline = time.monotonic() + 5
    candidate, count = None, 0
    while time.monotonic() < deadline:
        frame = rdp.get_vision()
        if frame is not previous:
            previous = frame
            if frame is None or not (frame.flag & 0x10):
                candidate, count = None, 0
            else:
                count = count + 1 if frame.tag_id == candidate else 1
                candidate = frame.tag_id
                if count == 3:
                    return candidate
        time.sleep(0.05)
    return None


def watch(rdp):
    print('正在观察视觉数据，按 Ctrl+C 退出。')
    previous = None
    while True:
        frame = rdp.get_vision()
        if frame is None:
            print('vision=None（尚未收到视觉帧）', flush=True)
        else:
            valid = bool(frame.flag & 0x10)
            freshness = '缓存，无新帧' if frame is previous else '新帧'
            print(f'flag=0x{frame.flag:02X} valid(flag & 0x10)={valid} '
                  f'tag_id={frame.tag_id}（{freshness}）', flush=True)
        previous = frame
        time.sleep(1)


def interactive(rdp, output, grid_size=4):
    grid_map = MAPS[grid_size]
    count = grid_size ** 2
    tags = {}
    print('手持标定：S 起点，F 冰面，H 冰洞，G 终点。')
    for state in range(count):
        row, col = divmod(state, grid_size)
        while True:
            print(f'\nstate={state}  r={row}  c={col}  角色={grid_map[row][col]}')
            print('站在起点正后方：r 向前增加，c 向右增加。')
            answer = input('请手托无人机离该格二维码正上方 30~50cm 后按回车'
                           '（s 跳过，q 退出不保存）：').strip().lower()
            if answer == 'q':
                return
            if answer == 's':
                break
            if answer:
                continue
            tag = stable_tag(rdp)
            if tag is None:
                print('5 秒内未连续收到 3 帧相同的有效标签，请调整位置重测。')
            elif tag in tags:
                print(f'标签 {tag} 已绑定 state={tags[tag]}，请检查位置并重测。')
            else:
                tags[tag] = state
                print(f'已绑定 tag_id={tag} → state={state}')
                break

    by_state = {state: tag for tag, state in tags.items()}
    print('\n核对表（角色:标签，远端在上，-- 表示跳过）')
    for row in reversed(range(grid_size)):
        cells = [f'{role}:{by_state.get(row * grid_size + col, "--")}'
                 for col, role in enumerate(grid_map[row])]
        print(f'r={row}', *(cell.rjust(8) for cell in cells))
    if not tags:
        print('没有绑定任何标签，未写入文件。')
        return
    if len(tags) < count and output.exists():
        if input('标定不完整，覆盖原文件？输入 y 确认：').strip().lower() != 'y':
            return
    output.write_text(json.dumps(tags, indent=2) + '\n', encoding='utf-8')
    print(f'已保存 {len(tags)}/{count} 格到 {output}。')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='COM7')
    parser.add_argument('--map-size', type=int, choices=MAPS, default=4)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--mode', choices=('interactive', 'watch'), default='interactive')
    args = parser.parse_args(argv)
    try:
        st = SerialThread(args.port)
        try:
            st.send().vision_mode(3)
            rdp = st.thead_local_read.rdp
            if args.mode == 'watch':
                watch(rdp)
            else:
                output = args.output or Path('tags_8x8.json' if args.map_size == 8 else 'tags.json')
                interactive(rdp, output, args.map_size)
        finally:
            st.shutdown()
            print(f'{args.port} 已关闭。')
    except (KeyboardInterrupt, EOFError):
        print('标定已停止。')
    except OSError as error:
        parser.exit(1, f'串口或文件操作失败：{error}\n')


if __name__ == '__main__':
    main()
