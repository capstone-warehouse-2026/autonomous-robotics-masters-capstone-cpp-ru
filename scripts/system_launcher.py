#!/usr/bin/env python3
"""G6 graphical launcher: pick a method per group and start the stack.

    make start
    python3 scripts/system_launcher.py --check   # validate the config, print the command

The window lists G1-G5 with their classical and learned methods. Unavailable methods stay
greyed out with the reason (for example, G4 needs its FollowPath node). Start launches the
selected components inside the dev container together with the safety monitor; the log pane
shows their output. Stop removes the container and, optionally, stops the simulator.

Python is used only on the host as a development tool; the robot runtime stays C++.
"""

import argparse
import json
import os
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_PATH = os.path.join(REPO, "ros2_ws", "src", "capstone_bringup", "config", "launcher.json")
CONTAINER = "g6-start"


def load_config(path=CONFIG_PATH):
    with open(path, "r", encoding="utf-8") as stream:
        config = json.load(stream)
    if not config.get("groups"):
        raise ValueError("launcher.json: no groups")
    if not config.get("launch"):
        raise ValueError("launcher.json: no launch command")
    for group in config["groups"]:
        if not group.get("argument"):
            raise ValueError(f"group {group.get('id')}: no argument")
        if not group.get("options"):
            raise ValueError(f"group {group.get('id')}: no options")
    return config


def default_selection(config):
    selection = {}
    for group in config["groups"]:
        available = [option for option in group["options"] if option.get("available")]
        selection[group["id"]] = available[0]["method"] if available else ""
    return selection


def build_stack_command(config, selection):
    arguments = []
    for group in config["groups"]:
        method = selection.get(group["id"], "")
        if not method:
            continue
        available = any(option["method"] == method and option.get("available")
                        for option in group["options"])
        if available:
            arguments.append(f"{group['argument']}:={method}")
    if not arguments:
        raise ValueError("nothing selected: choose at least one available component")
    return "source /etc/capstone_dev.sh && " + config["launch"] + " " + " ".join(arguments)


class Launcher:
    def __init__(self, root, config):
        self.root = root
        self.config = config
        self.log_queue = queue.Queue()
        self.process = None
        self.worker = None
        self.selection = {}
        self.simulator = tk.BooleanVar(value=True)
        self.stop_simulator = tk.BooleanVar(value=True)

        root.title("Capstone G6 — запуск системы")
        root.geometry("980x680")
        root.minsize(760, 520)

        top = ttk.Frame(root, padding=10)
        top.pack(fill=tk.X)
        ttk.Label(top, text="Выберите метод каждой группы", font=("", 12, "bold")).pack(anchor=tk.W)
        ttk.Label(top, text="Серые варианты ещё не влиты в main — они станут доступны после мерджа.",
                  foreground="#666").pack(anchor=tk.W)

        groups_frame = ttk.Frame(root, padding=(10, 0, 10, 0))
        groups_frame.pack(fill=tk.X)
        for index, group in enumerate(config["groups"]):
            frame = ttk.LabelFrame(groups_frame, text=group["title"], padding=6)
            frame.grid(row=index // 2, column=index % 2, sticky="nsew", padx=4, pady=4)
            groups_frame.columnconfigure(index % 2, weight=1)
            variable = tk.StringVar(value=default_selection(config).get(group["id"], ""))
            self.selection[group["id"]] = variable
            for option in group["options"]:
                available = option.get("available", False)
                text = option["label"]
                if not available and option.get("note"):
                    text += f"  ({option['note']})"
                radio = ttk.Radiobutton(frame, text=text, value=option["method"], variable=variable)
                if not available:
                    radio.state(["disabled"])
                radio.pack(anchor=tk.W)

        options = ttk.Frame(root, padding=10)
        options.pack(fill=tk.X)
        ttk.Checkbutton(options, text="Запустить симулятор (headless)", variable=self.simulator).pack(side=tk.LEFT)
        ttk.Checkbutton(options, text="Останавливать симулятор при «Стоп»",
                        variable=self.stop_simulator).pack(side=tk.LEFT, padx=16)

        buttons = ttk.Frame(root, padding=(10, 0, 10, 0))
        buttons.pack(fill=tk.X)
        self.start_button = ttk.Button(buttons, text="Запустить", command=self.start)
        self.start_button.pack(side=tk.LEFT)
        self.stop_button = ttk.Button(buttons, text="Остановить", command=self.stop, state=tk.DISABLED)
        self.stop_button.pack(side=tk.LEFT, padx=8)
        ttk.Button(buttons, text="Открыть RViz", command=self.open_rviz).pack(side=tk.LEFT)
        self.status = ttk.Label(buttons, text="Остановлено", foreground="#a00")
        self.status.pack(side=tk.RIGHT)

        self.log = scrolledtext.ScrolledText(root, height=22, state=tk.DISABLED, wrap=tk.WORD)
        self.log.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        self.root.after(100, self.drain_log)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---------------------------------------------------------------- logging
    def write(self, line):
        self.log_queue.put(line)

    def drain_log(self):
        while True:
            try:
                line = self.log_queue.get_nowait()
            except queue.Empty:
                break
            self.log.configure(state=tk.NORMAL)
            self.log.insert(tk.END, line.rstrip("\n") + "\n")
            self.log.see(tk.END)
            self.log.configure(state=tk.DISABLED)
        self.root.after(100, self.drain_log)

    # ---------------------------------------------------------------- actions
    def start(self):
        try:
            command = build_stack_command(
                self.config, {key: value.get() for key, value in self.selection.items()})
        except ValueError as error:
            messagebox.showerror("Нечего запускать", str(error))
            return
        self.start_button.configure(state=tk.DISABLED)
        self.stop_button.configure(state=tk.NORMAL)
        self.status.configure(text="Запуск…", foreground="#a60")
        self.write("$ " + command)
        self.worker = threading.Thread(target=self.run_stack, args=(command,), daemon=True)
        self.worker.start()

    def run_stack(self, command):
        try:
            if self.simulator.get():
                self.write(">>> docker compose up -d simulator")
                self.run_and_log(["docker", "compose", "up", "-d", "simulator"])
                startup = float(self.config.get("simulator", {}).get("startup_s", 25))
                self.write(f">>> ждём {startup:.0f} с загрузки Webots")
                time.sleep(startup)
            self.write(">>> запуск компонентов")
            self.process = subprocess.Popen(
                ["docker", "compose", "run", "--rm", "--name", CONTAINER, "dev",
                 "bash", "-c", command],
                cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1,
            )
            for line in self.process.stdout:
                self.write(line)
            code = self.process.wait()
            self.write(f">>> стек завершился с кодом {code}")
        except Exception as error:  # noqa: BLE001 - the GUI must report any failure
            self.write(f">>> ошибка: {error}")
        finally:
            self.process = None
            self.root.after(0, self.mark_stopped)

    def run_and_log(self, args):
        result = subprocess.run(args, cwd=REPO, capture_output=True, text=True)
        for line in (result.stdout + result.stderr).splitlines():
            self.write(line)

    def stop(self):
        self.write(">>> остановка")
        if self.process is not None:
            self.process.terminate()
        subprocess.run(["docker", "rm", "-f", CONTAINER], cwd=REPO,
                       capture_output=True, text=True)
        if self.stop_simulator.get():
            subprocess.run(["docker", "compose", "stop", "simulator"], cwd=REPO,
                           capture_output=True, text=True)
            self.write(">>> симулятор остановлен")
        self.mark_stopped()

    def mark_stopped(self):
        self.start_button.configure(state=tk.NORMAL)
        self.stop_button.configure(state=tk.DISABLED)
        self.status.configure(text="Остановлено", foreground="#a00")

    def open_rviz(self):
        self.write(">>> make rviz")
        subprocess.Popen(["make", "rviz"], cwd=REPO)

    def on_close(self):
        if self.process is not None:
            if not messagebox.askyesno("Выход", "Система запущена. Остановить и выйти?"):
                return
            self.stop()
        self.root.destroy()


def check(config):
    selection = default_selection(config)
    command = build_stack_command(config, selection)
    print("config:", CONFIG_PATH)
    for group in config["groups"]:
        available = [o["method"] for o in group["options"] if o.get("available")]
        missing = [f"{o['method']} ({o.get('note', 'нет')})" for o in group["options"]
                   if not o.get("available")]
        print(f"  {group['id']}: available={available or '-'} unavailable={missing or '-'}")
    print("default command:")
    print("  " + command)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="validate the config and exit")
    args = parser.parse_args()
    try:
        config = load_config()
    except (OSError, ValueError, json.JSONDecodeError) as error:
        print(f"launcher: {error}", file=sys.stderr)
        return 2
    if args.check:
        return check(config)
    root = tk.Tk()
    Launcher(root, config)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
