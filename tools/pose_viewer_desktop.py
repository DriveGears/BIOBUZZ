"""Standard-library Windows file-drop support for the pose viewer."""

import ctypes
from ctypes import wintypes
import sys
from pathlib import Path


def csv_path(paths):
    if len(paths) != 1:
        raise ValueError("Open one loop CSV at a time.")
    path = Path(paths[0]).expanduser().resolve()
    if path.suffix.lower() != ".csv" or not path.is_file():
        raise ValueError("Choose an existing loop .csv file, not its config or shot-notes file.")
    return path


class WindowsFileDrop:
    def __init__(self, root, on_files, on_error):
        if sys.platform != "win32":
            raise OSError("Native file drop is available on Windows; use Open CSV or Ctrl+O here.")
        self.on_files = on_files
        self.on_error = on_error
        self.user = ctypes.WinDLL("user32", use_last_error=True)
        self.shell = ctypes.WinDLL("shell32", use_last_error=True)
        self.user.GetAncestor.argtypes = [wintypes.HWND, wintypes.UINT]
        self.user.GetAncestor.restype = wintypes.HWND
        self.user.IsWindow.argtypes = [wintypes.HWND]
        self.user.IsWindow.restype = wintypes.BOOL
        pointer_name = "SetWindowLongPtrW" if ctypes.sizeof(ctypes.c_void_p) == 8 else "SetWindowLongW"
        self.set_proc = getattr(self.user, pointer_name)
        self.set_proc.argtypes = [wintypes.HWND, ctypes.c_int, ctypes.c_void_p]
        self.set_proc.restype = ctypes.c_void_p
        self.user.CallWindowProcW.argtypes = [ctypes.c_void_p, wintypes.HWND, wintypes.UINT,
                                            wintypes.WPARAM, wintypes.LPARAM]
        self.user.CallWindowProcW.restype = ctypes.c_ssize_t
        self.shell.DragAcceptFiles.argtypes = [wintypes.HWND, wintypes.BOOL]
        self.shell.DragAcceptFiles.restype = None
        self.shell.DragQueryFileW.argtypes = [wintypes.HANDLE, wintypes.UINT, wintypes.LPWSTR, wintypes.UINT]
        self.shell.DragQueryFileW.restype = wintypes.UINT
        self.shell.DragFinish.argtypes = [wintypes.HANDLE]
        self.shell.DragFinish.restype = None
        root.update_idletasks()
        self.hwnd = self.user.GetAncestor(root.winfo_id(), 2)
        if not self.hwnd:
            raise ctypes.WinError(ctypes.get_last_error())
        procedure = ctypes.WINFUNCTYPE(ctypes.c_ssize_t, wintypes.HWND, wintypes.UINT,
                                      wintypes.WPARAM, wintypes.LPARAM)
        self.callback = procedure(self._message)
        ctypes.set_last_error(0)
        self.previous = self.set_proc(self.hwnd, -4, ctypes.cast(self.callback, ctypes.c_void_p))
        if not self.previous:
            raise ctypes.WinError(ctypes.get_last_error())
        self.shell.DragAcceptFiles(self.hwnd, True)

    def _message(self, hwnd, message, wparam, lparam):
        if message == 0x0233:
            try:
                count = self.shell.DragQueryFileW(wparam, 0xFFFFFFFF, None, 0)
                paths = []
                for index in range(count):
                    length = self.shell.DragQueryFileW(wparam, index, None, 0)
                    buffer = ctypes.create_unicode_buffer(length + 1)
                    self.shell.DragQueryFileW(wparam, index, buffer, len(buffer))
                    paths.append(buffer.value)
                self.on_files(paths)
            except Exception as error:
                self.on_error(str(error))
            finally:
                self.shell.DragFinish(wparam)
            return 0
        return self.user.CallWindowProcW(self.previous, hwnd, message, wparam, lparam)

    def close(self):
        if self.previous and self.user.IsWindow(self.hwnd):
            self.shell.DragAcceptFiles(self.hwnd, False)
            self.set_proc(self.hwnd, -4, self.previous)
        self.previous = None
