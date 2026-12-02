"""Timeout cleanup must stop owned descendants and preserve other runs."""
import ctypes
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts import process_cleanup as cleanup
from scripts import run_inspection_experiments as runner


def alive(pid):
    if os.name=='nt':
        kernel=ctypes.WinDLL('kernel32',use_last_error=True)
        kernel.OpenProcess.argtypes=[ctypes.c_uint32,ctypes.c_int,ctypes.c_uint32]
        kernel.OpenProcess.restype=ctypes.c_void_p
        kernel.GetExitCodeProcess.argtypes=[ctypes.c_void_p,ctypes.POINTER(ctypes.c_uint32)]
        kernel.CloseHandle.argtypes=[ctypes.c_void_p]
        handle=kernel.OpenProcess(0x1000,False,pid)
        if not handle:return False
        try:
            code=ctypes.c_uint32()
            if not kernel.GetExitCodeProcess(handle,ctypes.byref(code)):
                raise ctypes.WinError(ctypes.get_last_error())
            return code.value==259
        finally:kernel.CloseHandle(handle)
    result=subprocess.run(['ps','-o','stat=','-p',str(pid)],capture_output=True,text=True,timeout=5)
    status=result.stdout.strip()
    return bool(status) and not status.startswith('Z')


def wait_until(predicate,timeout=10):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        if predicate():return True
        time.sleep(.05)
    return False


FIXTURE='''import os,signal,subprocess,sys,time
from pathlib import Path
role,folder=sys.argv[1:]
folder=Path(folder)
if os.name!='nt' and role!='root':signal.signal(signal.SIGTERM,signal.SIG_IGN)
if role=='root':subprocess.Popen([sys.executable,__file__,'child',str(folder)])
if role=='child':subprocess.Popen([sys.executable,__file__,'grandchild',str(folder)])
(folder/(role+'.pid')).write_text(str(os.getpid()))
time.sleep(120)
'''


class LauncherTests(unittest.TestCase):
    def test_invalid_timeout_never_starts_a_process(self):
        with tempfile.TemporaryDirectory() as temporary:
            with patch.object(runner.subprocess,'Popen') as start:
                for value in (0.,-1.,float('nan'),float('inf')):
                    with self.assertRaises(ValueError):runner.launch(Path(temporary),Path('webots'),1400,value)
            start.assert_not_called()

    def test_posix_launch_creates_a_new_session(self):
        with patch.object(cleanup,'os',SimpleNamespace(name='posix')):
            self.assertEqual(cleanup.isolated_process_options(),{'start_new_session':True})

    def test_posix_kills_group_before_reaping_even_when_parent_exits_on_term(self):
        events=[]
        process=Mock(pid=32123,returncode=-15)
        process.wait.side_effect=lambda **kw:events.append(('wait',kw))
        fake=SimpleNamespace(name='posix',getpgrp=lambda:12,getpgid=lambda pid:pid,
                             killpg=lambda pid,sig:events.append(('signal',pid,sig)))
        with patch.object(cleanup,'os',fake),patch.object(cleanup,'signal',SimpleNamespace(SIGTERM=15,SIGKILL=9)),\
             patch.object(cleanup.time,'sleep',side_effect=lambda n:events.append(('grace',n))):
            cleanup.stop_owned_process_tree(process,.1)
        self.assertEqual(events,[('signal',32123,15),('grace',.1),('signal',32123,9),('wait',{'timeout':5})])

    def test_posix_refuses_an_unisolated_group(self):
        signal_group=Mock()
        fake=SimpleNamespace(name='posix',getpgrp=lambda:12,getpgid=lambda pid:99,killpg=signal_group)
        with patch.object(cleanup,'os',fake),self.assertRaises(RuntimeError):
            cleanup.stop_owned_process_tree(Mock(pid=32123))
        signal_group.assert_not_called()

    def test_posix_group_disappearing_is_not_a_cleanup_error(self):
        fake=SimpleNamespace(name='posix',getpgrp=lambda:12,getpgid=lambda pid:pid,
                             killpg=Mock(side_effect=ProcessLookupError))
        process=Mock(pid=32123,returncode=0)
        with patch.object(cleanup,'os',fake):
            result=cleanup.stop_owned_process_tree(process)
        self.assertTrue(result['already_exited'])
        process.wait.assert_called_once_with(timeout=5)

    def test_posix_rechecks_group_after_reaping_a_zombie_leader(self):
        for denied_signal in (15, 9):
            with self.subTest(denied_signal=denied_signal):
                def send(pid, sig):
                    if sig == denied_signal:
                        raise PermissionError
                    if sig == 0:
                        process.poll.assert_called_once_with()
                        raise ProcessLookupError
                process = Mock(pid=32123, returncode=-15)
                process.poll.return_value = -15
                fake = SimpleNamespace(name='posix', getpgrp=lambda:12, getpgid=lambda pid:pid,
                                       killpg=Mock(side_effect=send))
                with patch.object(cleanup, 'os', fake), patch.object(
                        cleanup, 'signal', SimpleNamespace(SIGTERM=15, SIGKILL=9)):
                    result = cleanup.stop_owned_process_tree(process, 0.)
                self.assertTrue(result['already_exited'])
                fake.killpg.assert_called_with(process.pid, 0)

    def test_posix_propagates_signal_denial_when_group_still_exists(self):
        denied = PermissionError('cannot terminate live descendant')
        fake = SimpleNamespace(name='posix', getpgrp=lambda:12, getpgid=lambda pid:pid,
                               killpg=Mock(side_effect=[denied, None]))
        process = Mock(pid=32123)
        process.poll.return_value = -15
        with patch.object(cleanup, 'os', fake), self.assertRaises(PermissionError) as error:
            cleanup.stop_owned_process_tree(process)
        self.assertIs(error.exception, denied)

    def test_success_and_nonzero_exit_have_distinct_launcher_outcomes(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);(root/'observer_result.json').write_text('{}')
            for code in (0,1):
                process=Mock(pid=32123);process.wait.return_value=code
                with patch.object(runner.subprocess,'Popen',return_value=process) as start:
                    self.assertEqual(runner.launch(root,Path('webots'),1400,2.),code==0)
                command = start.call_args.args[0]
                self.assertIn('--no-rendering', command)
                self.assertIn('--mode=fast', command)
                self.assertEqual(runner.launcher_outcome(root)['returncode'],code)

    def test_timeout_is_not_success_even_with_an_observer_file(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);(root/'observer_result.json').write_text('{}')
            process=Mock(pid=32123);process.wait.side_effect=subprocess.TimeoutExpired('webots',1)
            with patch.object(runner.subprocess,'Popen',return_value=process),\
                 patch.object(runner,'stop_owned_process_tree',return_value={'method':'test'}) as stop:
                self.assertFalse(runner.launch(root,Path('webots'),1400,1.))
            stop.assert_called_once_with(process)
            self.assertEqual(runner.launcher_outcome(root)['status'],'wall_timeout')

    def test_cleanup_failure_aborts_the_batch(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);process=Mock(pid=32123)
            process.wait.side_effect=subprocess.TimeoutExpired('webots',1)
            with patch.object(runner.subprocess,'Popen',return_value=process),\
                 patch.object(runner,'stop_owned_process_tree',side_effect=RuntimeError('owned child remains')):
                with self.assertRaises(RuntimeError):runner.launch(root,Path('webots'),1400,1.)
            self.assertEqual(runner.launcher_outcome(root)['status'],'cleanup_failed')

    def test_interrupt_cleans_up_before_reraising(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);process=Mock(pid=32123);process.wait.side_effect=KeyboardInterrupt
            with patch.object(runner.subprocess,'Popen',return_value=process),\
                 patch.object(runner,'stop_owned_process_tree',return_value={'method':'test'}) as stop:
                with self.assertRaises(KeyboardInterrupt):runner.launch(root,Path('webots'),1400,1.)
            stop.assert_called_once_with(process)
            self.assertEqual(runner.launcher_outcome(root)['status'],'interrupted')

    def test_spawn_error_is_recorded(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            with patch.object(runner.subprocess,'Popen',side_effect=FileNotFoundError('missing executable')):
                self.assertFalse(runner.launch(root,Path('webots'),1400,1.))
            self.assertEqual(runner.launcher_outcome(root)['status'],'spawn_error')

    def test_real_descendants_die_and_an_unrelated_run_survives(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);fixture=root/'fixture.py';fixture.write_text(FIXTURE)
            owned=subprocess.Popen([sys.executable,str(fixture),'root',str(root)],**cleanup.isolated_process_options())
            other=subprocess.Popen([sys.executable,'-c','import time; time.sleep(120)'],**cleanup.isolated_process_options())
            try:
                self.assertTrue(wait_until(lambda:all((root/(r+'.pid')).exists() for r in ('root','child','grandchild'))))
                pids=[int((root/(r+'.pid')).read_text()) for r in ('root','child','grandchild')]
                cleanup.stop_owned_process_tree(owned,.1)
                self.assertTrue(wait_until(lambda:not any(alive(pid) for pid in pids)))
                self.assertIsNone(other.poll())
            finally:
                for process in (owned,other):
                    if process.poll() is None:cleanup.stop_owned_process_tree(process,.1)

    def test_a_real_timeout_does_not_block_the_next_launch(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);fixture=root/'fixture.py';fixture.write_text(FIXTURE)
            original=subprocess.Popen
            first=root/'first';second=root/'second';first.mkdir();second.mkdir()
            children=[]
            def launch_fake(command,**kwargs):
                if command[0]!='dummy-webots':return original(command,**kwargs)
                folder=Path(command[-1]).parents[1]
                args=([sys.executable,str(fixture),'root',str(folder)] if folder==first else
                      [sys.executable,'-c',"from pathlib import Path; import sys; Path(sys.argv[1]).write_text('{}')",str(folder/'observer_result.json')])
                child=original(args,**kwargs);children.append(child);return child
            try:
                with patch.object(runner.subprocess,'Popen',side_effect=launch_fake):
                    self.assertFalse(runner.launch(first,Path('dummy-webots'),1400,1.))
                    self.assertTrue(runner.launch(second,Path('dummy-webots'),1400,10.))
                self.assertEqual(runner.launcher_outcome(first)['status'],'wall_timeout')
                for p in first.glob('*.pid'):self.assertFalse(alive(int(p.read_text())))
            finally:
                for process in children:
                    if process.poll() is None:cleanup.stop_owned_process_tree(process,.1)


if __name__=='__main__':
    unittest.main(verbosity=2)
