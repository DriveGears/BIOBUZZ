import ctypes
from pathlib import Path
import queue
import sys
import tempfile
import time
import tkinter as tk
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from live_pose_view import ViewerApp
from pose_view_data import ReplayLog, ReplayPlayer
from pose_viewer_desktop import WindowsFileDrop, csv_path


class DesktopPathTest(unittest.TestCase):
    def test_spaces_unicode_and_uppercase_extension(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'Edward robot é.CSV'
            path.write_text('t_ms\n0\n', encoding='utf-8')
            self.assertEqual(path.resolve(), csv_path([str(path)]))

    def test_requires_one_existing_csv(self):
        with tempfile.TemporaryDirectory() as folder:
            text = Path(folder) / 'config.txt'
            text.write_text('config')
            for paths in [[], ['one.csv', 'two.csv'], [str(text)], [folder], [str(Path(folder) / 'missing.csv')]]:
                with self.subTest(paths=paths), self.assertRaises(ValueError):
                    csv_path(paths)


class ViewerSwitchTest(unittest.TestCase):
    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(str(error))
        self.root.withdraw()
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.live_patch = patch('live_pose_view.live_source')
        self.live_source = self.live_patch.start()
        self.addCleanup(self.live_patch.stop)
        self.options = SimpleNamespace(host='127.0.0.1', port=8000, raw=False,
                                       mode='advanced', notes=None, speed=1, ticks_per_degree=None)
        self.app = ViewerApp(self.root, self.options)
        self.addCleanup(lambda: self.app.close() if not self.app.closed else None)

    def recording(self, name='first_loop.csv', text=None):
        path = Path(self.folder.name) / name
        path.write_text(text or 't_ms,odo_x_in,odo_y_in,odo_heading_deg\n100,56,8,0\n1100,57,8,0\n')
        return path

    def loaded(self):
        deadline = time.monotonic() + 5
        while self.app.events.empty() and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertFalse(self.app.events.empty())
        self.app.poll()

    def test_open_csv_stops_old_live_reader_and_changes_notes_destination(self):
        old_view = self.app.view
        old_stop = self.app.stop
        path = self.recording('Edward é run_loop.csv')
        self.app.open_csv([str(path)])
        self.loaded()
        self.assertTrue(old_stop.is_set())
        self.assertTrue(old_view.closed)
        self.assertTrue(self.app.view.replay)
        self.assertEqual(path.resolve(), self.app.view.player.recording.path.resolve())
        self.assertEqual('replay', self.app.view.notes_source['mode'])
        self.assertIn('Edward é run', str(self.app.view.notes_path))
        self.assertIsNot(self.app.view.messages, old_view.messages)

    def test_invalid_csv_preserves_old_source(self):
        old_view = self.app.view
        self.app.open_csv([str(self.recording(text='bad,header\n1,2\n'))])
        with patch('live_pose_view.messagebox.showerror') as error:
            self.loaded()
        error.assert_called_once()
        self.assertIs(old_view, self.app.view)
        self.assertFalse(old_view.closed)

    def test_latest_file_request_wins_and_reload_uses_new_config(self):
        first = self.recording()
        second = self.recording('second_loop.csv')
        second.with_name('second_config.txt').write_text('turret.TICKS_PER_DEGREE = 3.5\n')
        first_player = ReplayPlayer(ReplayLog(first))
        second_player = ReplayPlayer(ReplayLog(second))
        self.app.request = 2
        self.app.events.put(('loaded', 1, first_player))
        self.app.events.put(('loaded', 2, second_player))
        self.app.poll()
        self.assertEqual(second, self.app.view.player.recording.path)
        self.assertEqual('3.5', self.app.view.player.recording.config['turret.TICKS_PER_DEGREE'])

    def test_live_button_invalidates_pending_replay_load(self):
        player = ReplayPlayer(ReplayLog(self.recording()))
        old_request = self.app.request
        self.app.go_live()
        self.app.events.put(('loaded', old_request, player))
        self.app.poll()
        self.assertFalse(self.app.view.replay)

    def test_pending_note_can_cancel_source_switch(self):
        old_view = self.app.view
        old_view.notes_panel = Mock()
        old_view.notes_panel.session.pending = {'release': True}
        with patch('live_pose_view.messagebox.askyesno', return_value=False):
            self.app.go_live()
        self.assertIs(old_view, self.app.view)
        old_view.notes_panel.close.assert_not_called()

    @unittest.skipUnless(sys.platform == 'win32', 'native Windows drop')
    def test_native_unicode_drop_message_is_queued_and_handle_freed(self):
        from ctypes import wintypes

        class DropFiles(ctypes.Structure):
            _fields_ = [('offset', wintypes.DWORD), ('point_x', wintypes.LONG),
                        ('point_y', wintypes.LONG), ('non_client', wintypes.BOOL), ('wide', wintypes.BOOL)]

        path = self.recording('native é test_loop.csv')
        payload = (str(path) + '\0\0').encode('utf-16-le')
        kernel = ctypes.WinDLL('kernel32', use_last_error=True)
        kernel.GlobalAlloc.argtypes = [wintypes.UINT, ctypes.c_size_t]
        kernel.GlobalAlloc.restype = wintypes.HANDLE
        kernel.GlobalLock.argtypes = [wintypes.HANDLE]
        kernel.GlobalLock.restype = ctypes.c_void_p
        kernel.GlobalUnlock.argtypes = [wintypes.HANDLE]
        kernel.GlobalUnlock.restype = wintypes.BOOL
        handle = kernel.GlobalAlloc(0x42, ctypes.sizeof(DropFiles) + len(payload))
        self.assertTrue(handle)
        memory = kernel.GlobalLock(handle)
        self.assertTrue(memory)
        header = DropFiles.from_address(memory)
        header.offset = ctypes.sizeof(DropFiles)
        header.wide = True
        ctypes.memmove(memory + header.offset, payload, len(payload))
        kernel.GlobalUnlock(handle)
        hook = self.app.drop
        self.assertIsNotNone(hook)
        hook.user.SendMessageW.argtypes = [wintypes.HWND, wintypes.UINT, wintypes.WPARAM, wintypes.LPARAM]
        hook.user.SendMessageW.restype = ctypes.c_ssize_t
        result = hook.user.SendMessageW(hook.hwnd, 0x0233, handle, 0)
        self.assertEqual(0, result)
        event = self.app.events.get_nowait()
        self.assertEqual(('files', [str(path)]), event)


if __name__ == '__main__':
    unittest.main()
