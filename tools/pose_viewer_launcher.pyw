import sys
import traceback
from pathlib import Path
import tkinter.messagebox

sys.path.insert(0, str(Path(__file__).resolve().parent))

if __name__ == "__main__":
    try:
        from live_pose_view import main
        main()
    except SystemExit as failure:
        if failure.code not in (None, 0):
            tkinter.messagebox.showerror("BIOBUZZ pose viewer could not open this file",
                                         "Open the viewer without a file, then use Open CSV to see the recording error.")
    except Exception:
        error = traceback.format_exc()
        tkinter.messagebox.showerror("BIOBUZZ pose viewer could not start", error)
