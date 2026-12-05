"""Pygame interactive two-controller replay, with a Matplotlib Agg chart.

Install requirements, then run python launch_demo.py.
"""
from __future__ import annotations
import io
import math
import os
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg
from simulator.experiments.lab import SCENARIOS, CONTROLLERS, DEFAULT_PAIR, run, evaluate, save_csv

WIDTH, HEIGHT = 1260, 820
SCENE_KEYS = list(SCENARIOS)
COLOR_A, COLOR_B = (82, 163, 255), (255, 172, 83)


def chart_surface(pygame, traces, names, frame_index, scenario):
    fig = Figure(figsize=(11.75, 3.1), dpi=100, facecolor='#101b2c')
    canvas = FigureCanvasAgg(fig)
    ax = fig.add_subplot(111)
    ax.set_facecolor('#101b2c')
    for j, (name, data) in enumerate(zip(names, traces)):
        ax.plot(data['time'], data['angle_deg'], color=('#52a3ff', '#ffac53')[j], lw=2,
                label=name)
    ax.axhline(0, lw=1, color='#e5e7eb', ls='--', alpha=.5)
    ax.axvline(traces[0]['time'][frame_index], color='#78e2c6', lw=1.6)
    if scenario.impulse_at >= 0:
        ax.axvline(scenario.impulse_at, color='#a3a3a3', alpha=.7, ls=':')
    if scenario.bias_at >= 0:
        ax.axvspan(scenario.bias_at, min(scenario.bias_end, scenario.duration), color='#ffac53', alpha=.08)
    ax.set(xlim=(0, scenario.duration), ylabel='Roll angle (deg)', xlabel='Simulation time (s)')
    ax.tick_params(colors='#cbd5e1', labelsize=9)
    for spine in ax.spines.values(): spine.set_color('#405169')
    ax.xaxis.label.set_color('#cbd5e1')
    ax.yaxis.label.set_color('#cbd5e1')
    ax.grid(alpha=.14, color='#ffffff')
    ax.legend(facecolor='#17283d', edgecolor='#405169', labelcolor='white', fontsize=9, loc='upper right')
    fig.tight_layout(pad=1.5)
    canvas.draw()
    w, h = canvas.get_width_height()
    surface = pygame.image.frombuffer(canvas.buffer_rgba().tobytes(), (w,h), 'RGBA').convert_alpha()
    return surface


def text(screen, font, value, x, y, color=(222,230,240)):
    screen.blit(font.render(str(value), True, color), (x,y))


def button(pg, screen, font, rect, label, active=False):
    pg.draw.rect(screen, '#244d66' if active else '#23354c', rect, border_radius=8)
    pg.draw.rect(screen, '#3d6179', rect, width=1, border_radius=8)
    surface = font.render(label, True, '#ffffff')
    screen.blit(surface, surface.get_rect(center=rect.center))


def render_drone(pg, screen, cx, cy, angle, theme):
    pg.draw.line(screen, '#526176', (cx-156,cy+84), (cx+156,cy+84), 1)
    pg.draw.line(screen, '#526176', (cx,cy-105), (cx,cy+100), 1)
    arm = pg.Surface((290, 90), pg.SRCALPHA)
    pg.draw.line(arm, '#bac5d4', (31,45),(259,45),9)
    pg.draw.rect(arm, theme, (127,30,36,30), border_radius=7)
    for x in [31,259]:
        pg.draw.rect(arm, '#8898ac', (x-9,39,18,15), border_radius=4)
        pg.draw.ellipse(arm, '#55c3e9', (x-33,29,66,7))
    rotated = pg.transform.rotozoom(arm, -angle, 1)
    screen.blit(rotated, rotated.get_rect(center=(cx,cy)))


def main():
    try:
        import pygame as pg
    except ImportError:
        sys.exit('Pygame is required. Run: python -m pip install -r requirements.txt')
    pg.init()
    screen = pg.display.set_mode((WIDTH, HEIGHT))
    pg.display.set_caption('Drone PID Laboratory | deterministic P / PD / PID replay')
    clock = pg.time.Clock()
    font = pg.font.SysFont('arial', 18)
    small = pg.font.SysFont('arial', 15)
    title = pg.font.SysFont('arial', 27, bold=True)
    scenario_index = 1
    names = list(DEFAULT_PAIR[SCENE_KEYS[scenario_index]])
    speed_options = [.25, .5, 1, 2, 4]
    speed_index = 2
    paused = False
    simulation_time = 0.
    dirty = True
    chart = None
    last_plot_frame = -1000
    out_dir = os.path.join(os.path.dirname(__file__), 'outputs', 'interactive')

    def rerun():
        s = SCENARIOS[SCENE_KEYS[scenario_index]]
        return s, [run(s, CONTROLLERS[n]) for n in names]

    scenario, traces = rerun()
    rectangles = {}
    running = True
    while running:
        elapsed = min(clock.tick(60) / 1000, .1)
        for event in pg.event.get():
            if event.type == pg.QUIT:
                running = False
            elif event.type == pg.KEYDOWN:
                if event.key == pg.K_ESCAPE: running = False
                if event.key == pg.K_SPACE: paused = not paused
                if event.key == pg.K_r: simulation_time = 0.; paused = False; dirty=True
                if event.key == pg.K_RIGHT and paused: simulation_time = min(scenario.duration, simulation_time+.2);dirty=True
                if event.key == pg.K_LEFT and paused: simulation_time = max(0, simulation_time-.2);dirty=True
                if event.key in (pg.K_1,pg.K_2,pg.K_3,pg.K_4):
                    scenario_index = event.key-pg.K_1
                    names = list(DEFAULT_PAIR[SCENE_KEYS[scenario_index]])
                    scenario,traces=rerun();simulation_time=0.;dirty=True
                if event.key == pg.K_s:
                    for name,trace in zip(names,traces):
                        save_csv(trace, __import__('pathlib').Path(out_dir) / f'{scenario.key}_{name.replace(" ","_")}.csv')
                    print('Exported CSV traces to',out_dir)
            elif event.type == pg.MOUSEBUTTONDOWN and event.button == 1:
                mouse=event.pos
                for key,rect in rectangles.items():
                    if rect.collidepoint(mouse):
                        if key.startswith('scene:'):
                            scenario_index=int(key.split(':')[1]); names=list(DEFAULT_PAIR[SCENE_KEYS[scenario_index]])
                            scenario,traces=rerun();simulation_time=0.;dirty=True
                        elif key.startswith('ctrl:'):
                            idx=int(key.split(':')[1]); opts=list(CONTROLLERS)
                            names[idx]=opts[(opts.index(names[idx])+1)%len(opts)]
                            scenario,traces=rerun();simulation_time=0.;dirty=True
                        elif key=='play': paused=not paused
                        elif key=='reset':simulation_time=0.;dirty=True;paused=False
                        elif key=='speed':speed_index=(speed_index+1)%len(speed_options)
                        elif key=='export':
                            from pathlib import Path
                            for name,trace in zip(names,traces):
                                save_csv(trace,Path(out_dir)/f'{scenario.key}_{name.replace(" ","_")}.csv')
                            print('Exported CSV traces to',out_dir)
                        break
        if not paused:
            simulation_time=min(scenario.duration,simulation_time+elapsed*speed_options[speed_index])
            if simulation_time >= scenario.duration: paused=True
        frame = min(len(traces[0]['time'])-1, round(simulation_time / (traces[0]['time'][1]-traces[0]['time'][0])))
        screen.fill('#0c1422')
        text(screen,title,'DRONE PID  /  EXPERIMENT LAB',32,18)
        text(screen,small,'1-4 scenario  |  Space pause  |  R reset  |  Left/Right step (paused)  |  S save CSV',33,56,(152,174,196))
        rectangles={}
        for i,key in enumerate(SCENE_KEYS):
            rect=pg.Rect(30+i*305,86,292,43)
            button(pg,screen,small,rect,SCENARIOS[key].title,scenario_index==i)
            rectangles[f'scene:{i}']=rect
        text(screen,small,scenario.description,35,142,(158,188,207))
        for i,(name,trace) in enumerate(zip(names,traces)):
            x=30+i*610
            pg.draw.rect(screen,'#152237',(x,173,595,252),border_radius=12)
            render_drone(pg,screen,x+296,290,float(trace['angle_deg'][frame]),COLOR_A if i==0 else COLOR_B)
            rect=pg.Rect(x+14,185,168,33)
            button(pg,screen,small,rect,f'Controller: {name}  >')
            rectangles[f'ctrl:{i}']=rect
            text(screen,font,f"Roll   {trace['angle_deg'][frame]:+.2f} deg",x+17,382)
            text(screen,small,f"Torque  {trace['torque_nm'][frame]:+.3f} Nm",x+330,387,(182,201,221))
        text(screen,small,f'PLOT  /  ROLL RESPONSE     t = {simulation_time:.2f} / {scenario.duration:g} s',37,437,(174,201,221))
        # Agg render only when needed; avoids redrawing at each physics frame.
        if chart is None or dirty or abs(frame-last_plot_frame)>=20:
            chart=chart_surface(pg,traces,names,frame,scenario)
            last_plot_frame=frame;dirty=False
        screen.blit(chart,(38,452))
        # The plot is 1175x310, with a compact footer overlay at bottom.
        pg.draw.rect(screen,'#0c1422',(0,764,WIDTH,56))
        labels=[]
        for name,trace in zip(names,traces):
            metrics=evaluate(trace,scenario)
            settle=metrics['settle_s_after_event']
            labels.append(f"{name}: settle {settle:.2f}s" if math.isfinite(settle) else f"{name}: not settled")
        text(screen,small,'    |    '.join(labels),42,772,(179,207,222))
        controls=[('play','Play' if paused else 'Pause'),('reset','Reset'),('speed',f'{speed_options[speed_index]}x'),('export','Export CSV')]
        for j,(key,label) in enumerate(controls):
            rect=pg.Rect(725+j*129,770,118,36)
            button(pg,screen,small,rect,label)
            rectangles[key]=rect
        pg.display.flip()
    pg.quit()


if __name__=='__main__': main()
