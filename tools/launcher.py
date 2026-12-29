"""Desktop configuration page for the RMUC simulation."""
from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys
import tkinter as tk
from tkinter import ttk,messagebox

from project_env import ROOT,resolve_ue
sys.path.insert(0,str(ROOT/"bridge"))
from vehicle_profiles import load_profiles

BG="#101822"
PANEL="#182534"
TEXT="#edf4fa"
DIM="#a8bac9"
ACCENT="#5dd6ff"

CONTROLS=[
    ("W / A / S / D","底盘前后左右移动"),
    ("Q / E   ·   J / L","底盘旋转   ·   比赛购弹 / 远程回血"),
    ("Shift + WASD / 按住 R","储能加速 / 自由训练翻车救援"),
    ("1–6   [ / ]","键盘模式选择和调节机械臂关节"),
    ("G / 按住 K","开合夹爪 / 降低夹持力"),
    ("H / 鼠标 / RMB","工程回收 / 重装鼠标瞄准、右键精瞄"),
    ("P / Shift+P / LMB","物理供矿 / 辅助供矿 / 重装发射 42 mm"),
    ("V / M","切换车辆相机 / 场地观察视角"),
    ("Tab","切换红蓝核心 / 四级双侧装配"),
    ("B / N / U","基地展开 / 前哨站停止 / 释放资源区单元"),
    ("F / Shift+F","科技核心工作位 / 一至四级"),
    ("C / Shift+U","确认兑矿 / 机构动作演示"),
    ("Enter / T","开始比赛或跳过进场动画 / 重置"),
    ("I / F1","金币立即复活 / 查看按键说明"),
]


class Launcher:
    def __init__(self,root,args):
        self.root=root
        self.args=args
        self.default,self.profiles=load_profiles()
        root.title("RoboMaster | UE5 + MuJoCo")
        root.geometry("1040x680")
        root.minsize(920,640)
        root.configure(bg=BG)
        style=ttk.Style(root)
        style.theme_use("clam")
        style.configure("TNotebook",background=BG,borderwidth=0)
        style.configure("TNotebook.Tab",background=PANEL,foreground=DIM,padding=(24,12),font=("Microsoft YaHei UI",11))
        style.map("TNotebook.Tab",background=[("selected","#274057")],foreground=[("selected",TEXT)])
        style.configure("TFrame",background=BG)
        style.configure("TCombobox",fieldbackground="#26384a",background="#26384a",foreground=TEXT,
                        arrowcolor=TEXT,padding=7)
        style.map("TCombobox",fieldbackground=[("readonly","#26384a")],foreground=[("readonly",TEXT)])
        self.player=tk.StringVar(value=self.default)
        self.opponent=tk.StringVar(value=self.default)
        self.control=tk.StringVar(value="实物控制器" if args.controller else "键盘")
        self.drill=tk.StringVar(value="自由训练")
        self.motion=tk.StringVar(value="巡航")
        self.camera=tk.StringVar(value="双目左相机")
        self.quality=tk.StringVar(value="性能优先" if args.fast else "标准画质")
        self.intro=tk.BooleanVar(value=True)
        self.competition=tk.BooleanVar(value=False)
        self.result=None
        self.heading()
        self.tabs=ttk.Notebook(root)
        self.tabs.pack(fill="both",expand=True,padx=28,pady=(0,12))
        config=ttk.Frame(self.tabs)
        controls=ttk.Frame(self.tabs)
        self.tabs.add(config,text="车辆配置")
        self.tabs.add(controls,text="按键说明")
        self.configuration(config)
        self.controls(controls)
        footer=tk.Frame(root,bg=BG)
        footer.pack(fill="x",padx=28,pady=(0,20))
        self.status=tk.Label(footer,text="准备就绪  ·  UE 5.7 / MuJoCo",bg=BG,fg=DIM,font=("Microsoft YaHei UI",10))
        self.status.pack(side="left")
        tk.Button(footer,text="进入场地  →",command=self.start,bg=ACCENT,fg="#071822",relief="flat",
                  activebackground="#a0e9ff",font=("Microsoft YaHei UI",13,"bold"),padx=28,pady=11,
                  cursor="hand2").pack(side="right")

    def heading(self):
        head=tk.Frame(self.root,bg=BG)
        head.pack(fill="x",padx=28,pady=(22,17))
        tk.Label(head,text="RoboMaster 2027",fg=TEXT,bg=BG,font=("Bahnschrift",27,"bold")).pack(anchor="w")
        tk.Label(head,text="UE5 画面渲染 / MuJoCo 物理仿真",fg=ACCENT,bg=BG,font=("Microsoft YaHei UI",10)).pack(anchor="w",pady=(3,0))

    def card(self,parent,title,subtitle):
        frame=tk.Frame(parent,bg=PANEL,highlightthickness=1,highlightbackground="#30445a")
        tk.Label(frame,text=title,bg=PANEL,fg=TEXT,font=("Microsoft YaHei UI",14,"bold")).pack(anchor="w",padx=18,pady=(15,2))
        tk.Label(frame,text=subtitle,bg=PANEL,fg=DIM,font=("Microsoft YaHei UI",9)).pack(anchor="w",padx=18,pady=(0,12))
        return frame

    def choice(self,parent,label,var,values):
        row=tk.Frame(parent,bg=PANEL)
        row.pack(fill="x",padx=18,pady=5)
        tk.Label(row,text=label,bg=PANEL,fg=TEXT,font=("Microsoft YaHei UI",10),width=12,anchor="w").pack(side="left")
        box=ttk.Combobox(row,textvariable=var,values=values,state="readonly",font=("Microsoft YaHei UI",10))
        box.pack(side="right",fill="x",expand=True)
        return box

    def configuration(self,page):
        page.columnconfigure(0,weight=1)
        page.columnconfigure(1,weight=1)
        page.rowconfigure(0,weight=1)
        left=self.card(page,"车辆","选择当前已接入的车辆模型")
        left.grid(row=0,column=0,sticky="nsew",padx=(0,8),pady=8)
        names={p["name"]:k for k,p in self.profiles.items()}
        self.names=names
        self.player.set(self.profiles[self.default]["name"])
        self.opponent.set(self.profiles[self.default]["name"])
        self.choice(left,"红方操作车辆",self.player,[p["name"] for p in self.profiles.values() if "player" in p["roles"]])
        self.choice(left,"蓝方训练车辆",self.opponent,[p["name"] for p in self.profiles.values() if "opponent" in p["roles"]])
        self.choice(left,"蓝方行为",self.motion,["巡航","静止","机动对抗"])
        self.vehicle_description=tk.Label(left,fg=DIM,bg=PANEL,justify="left",wraplength=360,font=("Microsoft YaHei UI",9))
        self.vehicle_description.pack(anchor="w",padx=18,pady=(14,5))
        self.preview=tk.Label(left,bg=PANEL)
        self.preview.pack(anchor="w",padx=18,pady=(4,14))
        right=self.card(page,"操控与进场","配置本次训练的输入、相机和画质")
        right.grid(row=0,column=1,sticky="nsew",padx=(8,0),pady=8)
        self.control_box=self.choice(right,"控制方式",self.control,["实物控制器","键盘"])
        self.camera_box=self.choice(right,"初始视角",self.camera,["双目左相机","第三人称跟随"])
        self.drill_box=self.choice(right,"限时任务",self.drill,["自由训练"])
        self.choice(right,"画质预设",self.quality,["标准画质","性能优先"])
        tk.Checkbutton(right,text="比赛规则（限弹、购弹、兑矿解锁）",variable=self.competition,bg=PANEL,fg=TEXT,
                       activebackground=PANEL,activeforeground=TEXT,selectcolor="#26384a",
                       font=("Microsoft YaHei UI",10)).pack(anchor="w",padx=18,pady=4)
        tk.Checkbutton(right,text="播放进场动画（Enter 可跳过）",variable=self.intro,bg=PANEL,fg=TEXT,
                       activebackground=PANEL,activeforeground=TEXT,selectcolor="#26384a",
                       font=("Microsoft YaHei UI",10)).pack(anchor="w",padx=18,pady=(16,4))
        tk.Button(right,text="打开本地复盘目录",command=self.reviews,bg="#263c50",fg=TEXT,relief="flat",
                  font=("Microsoft YaHei UI",9)).pack(anchor="w",padx=18,pady=2)
        self.vehicle_controls=tk.Label(right,bg=PANEL,fg=ACCENT,justify="left",font=("Microsoft YaHei UI",10))
        self.vehicle_controls.pack(anchor="w",padx=18,pady=16)
        self.player.trace_add("write",self.update_vehicle)
        self.update_vehicle()

    def update_vehicle(self,*_):
        profile=self.profiles[self.names[self.player.get()]]
        heavy=profile["layout"]=="heavy_42mm"
        self.vehicle_description.configure(text=profile["description"])
        self.control_box.configure(values=["键盘"] if heavy else ["实物控制器","键盘"])
        options=["自由训练"]+(["60 秒命中两次"] if heavy else ["90 秒夹取储矿","180 秒装配"])
        self.drill_box.configure(values=options)
        if self.drill.get() not in options: self.drill.set(options[0])
        if heavy: self.control.set("键盘")
        first="炮管瞄准视角" if heavy else "双目左相机"
        self.camera_box.configure(values=[first,"第三人称跟随"])
        if self.camera.get()!="第三人称跟随": self.camera.set(first)
        self.vehicle_controls.configure(text="移动鼠标控制云台，按住右键精瞄，左键发射 42 mm。\n1/2 和 [ ] 可微调偏航、俯仰。" if heavy else
            "机械臂 J1–J6 可通过飞特控制器跟随；\n夹爪使用 G 键开合，J7 不参与驱动。")
        path=ROOT/"docs/public"/("heavy.png" if heavy else "vehicle.png")
        self.preview.configure(image="")
        if path.is_file():
            try:
                from PIL import Image,ImageTk
                pic=Image.open(path)
                pic.thumbnail((390,218))
                self.image=ImageTk.PhotoImage(pic)
                self.preview.configure(image=self.image)
            except (ImportError,tk.TclError): pass

    def controls(self,page):
        container=tk.Frame(page,bg=PANEL,highlightbackground="#30445a",highlightthickness=1)
        container.pack(fill="both",expand=True,pady=8)
        for i,(key,desc) in enumerate(CONTROLS):
            col=i//7
            row=i%7
            card=tk.Frame(container,bg=PANEL)
            card.grid(row=row,column=col,sticky="ew",padx=12,pady=4)
            tk.Label(card,text=key,bg="#263c50",fg=ACCENT,font=("Microsoft YaHei UI",10,"bold"),
                     padx=8,pady=8).pack(side="left")
            tk.Label(card,text=desc,bg=PANEL,fg=TEXT,font=("Microsoft YaHei UI",9),
                     wraplength=272,justify="left").pack(side="left",padx=9,fill="x",expand=True)
        container.columnconfigure(0,weight=1)
        container.columnconfigure(1,weight=1)

    def reviews(self):
        import os
        folder=ROOT/"reports"
        folder.mkdir(exist_ok=True)
        os.startfile(folder)

    def command(self):
        result=[sys.executable,"-B","-X","utf8","-u",str(ROOT/"tools/run_rm.py"),
                "--player-vehicle",self.names[self.player.get()],"--opponent-vehicle",self.names[self.opponent.get()],
                "--drill",{"自由训练":"free","90 秒夹取储矿":"store","180 秒装配":"assemble","60 秒命中两次":"hits"}[self.drill.get()],
                "--opponent-mode",{"巡航":"patrol","静止":"stationary","机动对抗":"sparring"}[self.motion.get()],
                "--camera","chase" if self.camera.get()=="第三人称跟随" else "stereo"]
        if self.control.get()=="实物控制器": result.append("--controller")
        if self.quality.get()=="性能优先": result.append("--fast")
        if self.competition.get(): result.append("--competition")
        if not self.intro.get(): result.append("--skip-intro")
        return result

    def start(self):
        try:
            resolve_ue()
            if self.control.get()=="实物控制器" and not (ROOT/"bridge/controller.json").is_file():
                raise FileNotFoundError("未找到控制器标定文件 bridge/controller.json，请先标定。")
        except (FileNotFoundError,ValueError) as exc:
            messagebox.showerror("启动检查",str(exc),parent=self.root)
            return
        self.result=self.command()
        self.root.destroy()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--controller",action="store_true")
    parser.add_argument("--fast",action="store_true")
    parser.add_argument("--direct",action="store_true")
    parser.add_argument("--self-test",action="store_true")
    args=parser.parse_args()
    if args.direct:
        return subprocess.call([sys.executable,"-B","-X","utf8",str(ROOT/"tools/run_rm.py"),
                                *(["--controller"] if args.controller else []),*(["--fast"] if args.fast else [])],cwd=ROOT)
    root=tk.Tk()
    app=Launcher(root,args)
    if args.self_test:
        root.update_idletasks()
        assert len(app.tabs.tabs())==2 and "engineer_v27" in app.command()
        app.drill.set("90 秒夹取储矿")
        assert "store" in app.command()
        app.motion.set("静止");app.camera.set("第三人称跟随")
        assert "stationary" in app.command() and "chase" in app.command()
        app.motion.set("机动对抗")
        assert "sparring" in app.command()
        app.competition.set(True)
        assert "--competition" in app.command()
        if "heavy_42mm" in app.profiles:
            app.player.set(app.profiles["heavy_42mm"]["name"])
            assert "free" in app.command()
            app.drill.set("60 秒命中两次")
            assert "hits" in app.command()
            assert "heavy_42mm" in app.command() and "--controller" not in app.command()
        root.destroy()
        print("PASS launcher vehicle registry, control selection, key page")
        return 0
    root.mainloop()
    return subprocess.call(app.result,cwd=ROOT) if app.result else 0


if __name__=="__main__":
    raise SystemExit(main())
