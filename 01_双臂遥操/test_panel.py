"""Test the real buttons using stub coordinators, with all subprocesses blocked."""
from contextlib import ExitStack
from queue import Queue
import threading
import tkinter as tk
import unittest
from unittest.mock import patch

import teleop_panel as panel


class Client:
    def __init__(self, args):
        self.calls = self.cancels = 0
        self.pending = False
        self.events = Queue()
        self.state = {}
        self.stop = threading.Event()

    def snapshot(self):
        return self.state

    def start(self):
        self.calls += 1
        self.pending = True
        return True

    def cancel_for_stop(self):
        self.cancels += 1

    def complete(self, **kwargs):
        self.events.put(dict(event='complete', **kwargs))
        self.pending = False


class PanelTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.addCleanup(self.root.destroy)
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch('subprocess.Popen', side_effect=AssertionError('no subprocess allowed')))
        for name in ('PowerDownClient', 'TeleopStartClient', 'TeleopStatusClient', 'TeleopMonitor'):
            stack.enter_context(patch.object(panel, name, Client))
        self.confirm = stack.enter_context(patch.object(panel.messagebox, 'askyesno', return_value=True))
        self.panel = p = panel.Panel(self.root)
        self.start, self.stop = p.start_client, p.stop_client
        self.assertEqual((self.start.calls, self.stop.calls), (0,0))
        p.status_client.complete(ok=True, stopped=False)
        p.poll()

    def test_decline_makes_no_request(self):
        self.confirm.return_value = False
        self.panel.start_button.invoke()
        self.panel.stop_button.invoke()
        self.panel.poll()
        self.assertEqual(self.confirm.call_count, 2)
        self.assertEqual(self.confirm.call_args.kwargs['default'],'no')
        self.assertEqual((self.start.calls, self.stop.calls), (0,0))

    def test_start_cancel_then_verified_stop(self):
        p = self.panel
        p.start_button.invoke()
        p.poll()
        p.start_button.invoke()
        self.assertEqual(self.start.calls, 1)
        p.stop_button.invoke()
        p.poll()
        self.assertEqual((self.start.cancels, self.stop.calls), (1,0))
        self.start.complete(ok=False, message='启动取消')
        p.poll()
        self.assertEqual(self.stop.calls, 1)
        self.stop.complete(ok=True, devices={s:dict(ok=True,verified=True) for s in ('host','follower')})
        p.poll()
        self.assertIn('双端失能已核验', p.status.get())
        self.assertFalse(p.busy())

    def test_incomplete_stop_never_claims_success(self):
        p = self.panel
        p.stop_button.invoke()
        p.poll()
        self.stop.complete(ok=True,devices={'host':dict(ok=True,verified=True)})
        p.poll()
        self.assertIn('待核验',p.status.get())
        self.assertIn('从端双臂 · 失能待核验',p.detail.get())
        self.assertFalse(p.stopped)

    def test_preflight_error(self):
        p = self.panel
        p.start_button.invoke()
        self.start.complete(ok=False, message='服务未就绪')
        p.poll()
        self.assertIn('服务未就绪',p.detail.get())
        self.assertEqual(self.start.calls,1)

    def test_pending_stop_is_visible_on_reopen(self):
        p = self.panel
        p.status_client.complete(ok=True, stopped=False, verification_pending=True,
                                 message='上次停止待核验 · 从端未确认')
        p.poll()
        self.assertIn('待核验',p.status.get())
        self.assertIn('从端未确认',p.detail.get())
        self.assertIn('复核',p.stop_button.cget('text'))
        self.assertEqual(self.stop.calls,0)

    def test_old_verified_stop_cannot_survive_new_start_failure(self):
        p = self.panel
        p.stopped = True
        p.start_button.invoke()
        self.start.complete(ok=False, message='未确认')
        p.poll()
        self.assertFalse(p.stopped)
        self.assertNotIn('失能已核验',p.status.get())

    def test_running_session_cannot_be_started_again(self):
        p = self.panel
        p.monitor.state = dict(teleop_ready=True, collection=dict(left_mode='HOLD',right_mode='FOLLOW'))
        p.poll()
        self.assertIn('左臂保持', p.status.get())
        self.assertIn('右臂可遥操', p.status.get())
        p.start_button.invoke()
        self.confirm.assert_not_called()
        self.assertEqual(self.start.calls,0)

    def test_fault_does_not_resume_on_status_change(self):
        p = self.panel
        p.monitor.state = dict(connected=True, state="FAULT", fault_bits=1,
                               reason="leader action receive timeout", leader_session_id=90)
        p.poll()
        self.assertIn("跟随已停止", p.status.get())
        self.assertIn("先失能再归位", p.detail.get())
        self.assertEqual(str(p.start_button['state']), 'normal')
        p.monitor.state = dict(connected=False)
        p.poll()
        p.monitor.state = dict(connected=True, state="FAULT", fault_bits=1,
                               reason="leader action receive timeout", leader_session_id=90)
        p.poll()
        self.assertEqual((self.start.calls, self.stop.calls), (0, 0))
        self.confirm.assert_not_called()


if __name__ == '__main__':
    unittest.main()
