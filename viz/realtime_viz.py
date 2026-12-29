from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patheffects as effects
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.font_manager import fontManager
from matplotlib.lines import Line2D
from matplotlib.patches import FancyArrowPatch, Patch, Rectangle
from PIL import Image

from envs.frozen_lake_env import MAPS, WEIGHTED_STEP_COST, weighted_entry_cost

ACTION_LABELS = {0: ('Left', '←'), 1: ('Forward', '↓'), 2: ('Right', '→'),
                 3: ('Back', '↑'), None: ('Hold', '•')}
TILES = {'S': ('#5bd7e2', '#0a4258', 'S'), 'F': ('#e3f4ff', '#2e5270', ''),
         'H': ('#323c50', '#ffcb87', '× H'), 'G': ('#9bf560', '#214a13', '✓ G')}
BACKGROUND = '#101b30'
FOREGROUND = '#f4f8ff'
GOLD = '#ffb323'
CORRECTION = '#925314'
TRAIL = LinearSegmentedColormap.from_list('trail', ['#5480d7', '#8550d4', '#ea4260', '#d90830'])
COST_COLORS = LinearSegmentedColormap.from_list('cell_cost', ['#ffc78d', '#ce5360'])


def action_text(action):
    name, symbol = ACTION_LABELS[action]
    return f'{name}({symbol})'


class RealtimeViz:
    def __init__(self, headless=False, grid_size=4, grid_map=None, weighted_costs=None):
        self.grid_size = grid_size
        self.grid_map = MAPS[grid_size] if grid_map is None else grid_map
        if len(self.grid_map) != grid_size or any(len(row) != grid_size for row in self.grid_map):
            raise ValueError('map size mismatch')
        self.weighted_costs = None if weighted_costs is None else dict(weighted_costs)
        levels = sorted({cost for cost in (self.weighted_costs or {}).values() if cost > 0})
        self.cost_palette = {cost: COST_COLORS((i + 1) / len(levels)) for i, cost in enumerate(levels)}
        installed_fonts = {font.name for font in fontManager.ttflist}
        self.fonts = [name for name in ('Microsoft YaHei', 'SimHei', 'DejaVu Sans') if name in installed_fonts]
        self.frames = []
        self.headless = headless
        with plt.rc_context({'font.family': self.fonts}):
            self.fig, self.ax = plt.subplots(figsize=(10.4, 9.2), dpi=110, facecolor=BACKGROUND)
            self.fig.subplots_adjust(left=.095, right=.92, top=.80 if levels else .84, bottom=.115)
            self.title = self.fig.text(.07, .942, '', fontsize=21, weight='bold', color=FOREGROUND)
            self.details = self.fig.text(.07, .891, '', fontsize=17, color='#bde6f9')
            self.slip = self.fig.text(.93, .944, '[SLIP]', ha='right', fontsize=17, weight='bold', color=BACKGROUND,
                                      bbox={'boxstyle': 'round,pad=.35', 'facecolor': GOLD, 'edgecolor': 'none'})
            handles = [
                Patch(facecolor=TILES['S'][0], label='Start'), Patch(facecolor=TILES['F'][0], label='Ice'),
                Patch(facecolor=TILES['H'][0], edgecolor='#ffcb87', label='Hole'),
                Patch(facecolor=TILES['G'][0], label='Goal'),
                Line2D([], [], marker='o', color='none', markerfacecolor='white', markeredgecolor=GOLD,
                       markeredgewidth=2.5, markersize=9, label='Drone'),
                Line2D([], [], color=CORRECTION, ls='--', lw=2.5, label='Position fix'),
            ]
            if self.weighted_costs is not None:
                handles[1].set_label(f'Ice {WEIGHTED_STEP_COST:.2f}')
                handles[2:2] = [
                    Patch(facecolor=color, label=f'High {WEIGHTED_STEP_COST + cost:.2f}')
                    for cost, color in self.cost_palette.items()
                ]
            self.fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5, .048),
                            ncols=min(7, len(handles)), frameon=False, labelcolor=FOREGROUND, fontsize=12)
            self.cost_details = self.fig.text(.07, .854, '', fontsize=13, color='#ffce95')
            self.fig.text(.5, .027, 'TRAIL  ·  EARLIER (BLUE) → LATEST (RED)', ha='center',
                          fontsize=10, weight='bold', color='#bde6f9')

    def _draw_tiles(self):
        size = self.grid_size
        ax = self.ax
        for state in range(size**2):
            row, col = divmod(state, size)
            tile = self.grid_map[row][col]
            fill, ink, label = TILES[tile]
            surcharge = (self.weighted_costs or {}).get(state, 0.)
            if surcharge > 0:
                fill, ink = self.cost_palette[surcharge], '#24121a'
            ax.add_patch(Rectangle((col, row), 1, 1, facecolor=fill, edgecolor='#829ab5', linewidth=1))
            ax.text(col+.08, row+.09, str(state), va='top', color='#dce8f4' if tile == 'H' else '#4b637a',
                    fontsize=10, weight='medium')
            if label:
                ax.text(col+.91, row+.87, label, ha='right', va='bottom', color=ink, fontsize=16, weight='bold')
            if self.weighted_costs is not None and tile != 'H':
                cost = weighted_entry_cost(state, self.weighted_costs)
                ax.text(col+.91, row+.09, f'{cost:.2f}', ha='right', va='top', color=ink,
                        fontsize=10, weight='bold' if surcharge > 0 else 'regular')
        centers = np.arange(size) + .5
        ax.set(xlim=(0, size), ylim=(size, 0), aspect='equal')
        ax.set_xticks(centers, labels=[f'c={col}' for col in range(size)])
        ax.set_yticks(centers, labels=[f'r={row}' for row in range(size)])
        ax.tick_params(length=0, pad=8, labelsize=12, colors=FOREGROUND)
        for spine in ax.spines.values():
            spine.set_color('#829ab5')

    def _draw_trail(self, path):
        size = self.grid_size
        edges = {edge: step for step, edge in enumerate(zip(path, path[1:])) if edge[0] != edge[1]}
        latest = max(edges.values(), default=0)
        for (start, end), step in sorted(edges.items(), key=lambda item: item[1]):
            row, col = divmod(start, size)
            end_row, end_col = divmod(end, size)
            is_fix = abs(row-end_row) + abs(col-end_col) > 1
            arc = .14 if (end, start) in edges else 0
            progress = step / latest if latest else 1
            color = CORRECTION if is_fix else TRAIL(progress)
            arrow = FancyArrowPatch((col+.5, row+.5), (end_col+.5, end_row+.5),
                                    arrowstyle='-|>', connectionstyle=f'arc3,rad={arc}',
                                    mutation_scale=20, shrinkA=11, shrinkB=13, color=color,
                                    linestyle='--' if is_fix else '-', linewidth=3, zorder=3)
            if not is_fix:
                arrow.set_path_effects([effects.withStroke(linewidth=4.8, foreground='white')])
            self.ax.add_patch(arrow)

    def update(self, path, intended=None, actual=None, source='Trajectory', status='flying', *,
               slipped=None, abort_reason=None):
        with plt.rc_context({'font.family': self.fonts}):
            self.ax.clear()
            self._draw_tiles()
            self._draw_trail(path)
            state = path[-1]
            row, col = divmod(state, self.grid_size)
            self.ax.scatter(col+.5, row+.5, s=720, color=GOLD, alpha=.32, edgecolors='none', zorder=4)
            self.ax.scatter(col+.5, row+.5, s=330, facecolors='white', edgecolors='#452706', linewidths=5.5, zorder=5)
            self.ax.scatter(col+.5, row+.5, s=330, facecolors='white', edgecolors=GOLD, linewidths=3.5, zorder=6)
            self.title.set_text(f'Step {len(path)-1} | Intended: {action_text(intended)} -> Actual: {action_text(actual)}')
            self.details.set_text(f'Pos: ({row},{col}) [{state}] | Source: {source} | Status: {status.upper()}')
            self.details.set_color({'goal': '#a9f784', 'hole': '#ffae91',
                                    'aborted': '#ffae91'}.get(status.lower(), '#bde6f9'))
            cost_text = ''
            if self.weighted_costs is not None:
                total = sum(weighted_entry_cost(state, self.weighted_costs) for state in path[1:])
                cost_text = f'Cumulative cost: {total:.2f}'
            if abort_reason:
                cost_text = '  |  '.join(filter(None, (cost_text, abort_reason)))
            self.cost_details.set_text(cost_text)
            self.slip.set_visible(intended != actual if slipped is None else slipped)
            self.fig.canvas.draw()
            self.frames.append(Image.fromarray(np.asarray(self.fig.canvas.buffer_rgba())).convert('RGB'))
        if not self.headless:
            plt.pause(.1)

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.suffix == '.gif':
            durations = [300] * len(self.frames)
            durations[-1] = 1600
            self.frames[0].save(path, save_all=True, append_images=self.frames[1:], duration=durations, loop=0)
        self.fig.savefig(path.with_suffix('.png'), dpi=180)
        plt.close(self.fig)
