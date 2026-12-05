"""Bounded cleanup for an isolated subprocess owned by an experiment runner."""
import os
import signal
import subprocess
import time


def isolated_process_options():
    if os.name!='nt':
        return {'start_new_session':True}
    startup=subprocess.STARTUPINFO()
    startup.dwFlags|=subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow=0
    return {'startupinfo':startup,'creationflags':subprocess.CREATE_NEW_PROCESS_GROUP}


def stop_owned_process_tree(process,grace_s=2.):
    """Only accept a child launched with isolated_process_options().

    POSIX session/group IDs are the launcher's PID. Do not reap that leader
    until after the final group signal: an exiting parent must not leave a
    SIGTERM-ignoring controller alive, or release its PID for reuse mid-cleanup.
    Windows targets the exact owned PID and descendants, never image names.
    Failure aborts the batch rather than silently leaving another instance.
    """
    detail={'pid':process.pid}
    if os.name=='nt':
        result=subprocess.run(['taskkill','/PID',str(process.pid),'/T','/F'],
                              capture_output=True,text=True,timeout=10,
                              creationflags=subprocess.CREATE_NO_WINDOW)
        detail.update(method='owned_pid_tree',taskkill_returncode=result.returncode)
        if result.returncode and process.poll() is None:
            raise RuntimeError(f'Unable to stop owned process tree {process.pid}: {result.stderr.strip()}')
    else:
        if process.pid<=1 or process.pid==os.getpgrp():
            raise RuntimeError('Refusing to signal the runner process group')
        # Check isolation while the leader exists. The child may already have
        # exited naturally between the timeout and cleanup; its group can
        # still contain controllers and retains the launch-time group ID.
        try:
            if os.getpgid(process.pid)!=process.pid:
                raise RuntimeError('Owned launcher is not an isolated process-group leader')
        except ProcessLookupError:
            pass
        detail.update(method='owned_posix_group',process_group=process.pid)
        try:
            os.killpg(process.pid,signal.SIGTERM)
            # Keep the unreaped leader until SIGKILL so every descendant in
            # this group is stopped even if the parent handled SIGTERM first.
            time.sleep(grace_s)
            os.killpg(process.pid,signal.SIGKILL)
            detail['forced_group_stop']=True
        except ProcessLookupError:
            detail['already_exited']=True
        except PermissionError:
            # macOS can report EPERM for a group containing only its zombie
            # leader. Reap it, then verify the group is gone before proceeding.
            if process.poll() is None:
                raise
            try:
                os.killpg(process.pid,0)
            except ProcessLookupError:
                detail['already_exited']=True
            else:
                raise
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError(f'Owned launcher {process.pid} did not stop after cleanup') from error
    detail['returncode']=process.returncode
    return detail
