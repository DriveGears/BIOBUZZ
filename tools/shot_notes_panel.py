"""Small operator annotation window for the pose viewer."""

import tkinter as tk
from tkinter import messagebox, ttk

from shot_notes import OUTCOMES, anchor_status


class ShotNotesPanel:
    def __init__(self, root, session, anchor_provider):
        self.session = session
        self.refresh_after_id = None
        self.anchor_provider = anchor_provider
        self.window = tk.Toplevel(root)
        self.window.title("BIOBUZZ shot notes — operator observations")
        self.window.geometry(f"600x{min(690, root.winfo_screenheight() - 100)}")
        self.window.minsize(480, 640)
        self.window.protocol("WM_DELETE_WINDOW", self.window.withdraw)
        body = ttk.Frame(self.window, padding=12)
        body.pack(fill="both", expand=True)
        ttk.Label(body, text="SHOT NOTES", font=("TkDefaultFont", 13, "bold")).pack(anchor="w")
        replay = session.source["mode"] == "replay"
        clock_text = ("Replay: pause/seek to the shot, then choose its outcome." if replay else
                      "Live: laptop timestamps only—not synchronized to the robot CSV.")
        ttk.Label(body, text=clock_text, wraplength=550, foreground="#875700").pack(fill="x", pady=(4, 8))
        self.telemetry_status = ttk.Label(body, wraplength=550, font=("TkDefaultFont", 10, "bold"))
        self.telemetry_status.pack(fill="x", pady=(0, 8))
        self.context = {}
        fields = ttk.Frame(body)
        fields.pack(fill="x")
        fields.columnconfigure(1, weight=1)
        for index, (key, label, default) in enumerate((
                ("trial", "Trial / settings", ""), ("motion", "Robot motion / speed", ""),
                ("ball", "Ball / burst (e.g. 2/3)", ""),
                ("reference", "Left/right reference", "Behind shooter, looking toward target"),
                ("note", "Extra note / range", ""))):
            ttk.Label(fields, text=label).grid(row=index, column=0, sticky="w", padx=(0, 10), pady=3)
            self.context[key] = tk.StringVar(value=default)
            if key == "reference":
                widget = ttk.Combobox(fields, textvariable=self.context[key], state="readonly", values=(
                    default, "Camera image", "Observer view (describe in extra note)"))
            else:
                widget = ttk.Entry(fields, textvariable=self.context[key])
            widget.grid(row=index, column=1, sticky="ew", pady=3)
        ttk.Label(body, text="Optional: mark the release first, then click the result after impact.\n"
                            "Without a mark, a live click records observation time—not ball-exit time.",
                  wraplength=550).pack(fill="x", pady=8)
        actions = ttk.Frame(body)
        actions.pack(fill="x")
        ttk.Button(actions, text="Mark release (estimate)", command=lambda: self.save("mark")).pack(side="left")
        ttk.Button(actions, text="Undo last saved action", command=lambda: self.save("undo")).pack(side="right")
        self.pending = ttk.Label(body, text="No release marked")
        self.pending.pack(fill="x", pady=5)
        buttons = ttk.Frame(body)
        buttons.pack(fill="x")
        for column in range(3):
            buttons.columnconfigure(column, weight=1)
        for index, (key, label) in enumerate(OUTCOMES):
            ttk.Button(buttons, text=label, command=lambda result=key: self.save(result)).grid(
                row=index // 3, column=index % 3, sticky="ew", padx=2, pady=3, ipady=5)
        self.feedback = tk.StringVar(value="Each action saves immediately to the laptop; robot files are untouched.")
        ttk.Label(body, textvariable=self.feedback, wraplength=550).pack(fill="x", pady=8)
        ttk.Label(body, text="Recent saved outcomes (observations, not automatic shot counts)").pack(anchor="w")
        self.history = tk.Listbox(body, height=5)
        footer = ttk.Frame(body)
        footer.pack(side="bottom", fill="x")
        ttk.Label(footer, text="Send this file WITH the robot CSV/config/events:").pack(anchor="w", pady=(6, 0))
        path = ttk.Entry(footer)
        path.insert(0, str(session.journal.path))
        path.config(state="readonly")
        path.pack(fill="x", pady=3)
        self.history.pack(fill="both", expand=True, pady=4)
        self.refresh()
        self.refresh_telemetry()

    def refresh_telemetry(self):
        try:
            text, color = anchor_status(self.anchor_provider())
        except (OSError, ValueError):
            text, color = "SNAPSHOT UNAVAILABLE - reopen the recording or check the live stream", "#b91c1c"
        self.telemetry_status.config(text=text, foreground=color)
        self.refresh_after_id = self.window.after(500, self.refresh_telemetry)

    def close(self):
        if self.refresh_after_id is not None:
            self.window.after_cancel(self.refresh_after_id)
        self.window.destroy()

    def show(self):
        self.window.deiconify()
        self.window.lift()

    def save(self, action):
        context = {key: value.get().strip() for key, value in self.context.items()}
        try:
            if action in ("left", "right") and context["reference"].startswith("Observer") and not context["note"]:
                raise ValueError("describe where the observer is standing in the extra note so left/right is unambiguous")
            if action == "undo":
                event = self.session.undo()
            elif action == "mark":
                event = self.session.mark(self.anchor_provider(), context)
            else:
                event = self.session.outcome(action, self.anchor_provider(), context)
        except (OSError, ValueError) as error:
            messagebox.showerror("Shot note was not confirmed saved", str(error), parent=self.window)
            return
        self.feedback.set(f"SAVED: {dict(OUTCOMES).get(action, action)}. "
                          + ("Earlier content retained; Undo appends a correction." if action == "undo" else
                             event["anchor"]["clock_note"]
                             + ("; no fresh telemetry snapshot" if not event["anchor"]["telemetry_fresh"] else "")))
        self.refresh()

    def refresh(self):
        marked = self.session.pending
        self.pending.config(text="Release marked: choose ONE outcome next" if marked else "No release marked")
        self.history.delete(0, "end")
        outcomes = [event for event in self.session.journal.active_events if event["event"] == "outcome"]
        for event in outcomes[-20:]:
            anchor = event["anchor"]
            clock = f"CSV {anchor['csv_t_ms'] / 1000:.2f}s" if anchor["csv_t_ms"] is not None else (
                anchor.get("captured_at_utc", event["saved_at_utc"])[11:23] + "Z")
            context = event["context"]
            self.history.insert("end", f"{clock} | {dict(OUTCOMES)[event['outcome']]} | "
                                f"{context.get('ball', '')} {context.get('motion', '')} {context.get('trial', '')}"
                                + (" | NO FRESH SNAPSHOT" if not anchor.get("telemetry_fresh") else ""))
        self.history.yview_moveto(1)
