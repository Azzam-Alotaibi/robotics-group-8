"""Keep localisation startup and recoverable pauses distinct from completion."""
from integration.localisation_recovery import StoppedRecovery


def mission_checkpoint_key(path):
    """Order checkpoint millisecond suffixes numerically across digit changes."""
    prefix,_,suffix=path.stem.rpartition('_')
    # A replayed checkpoint is saved as inspection_test.json; it comes before timed ones.
    return prefix,int(suffix) if suffix.isdigit() else -1


def terminal_mission(record):
    """A saved pause is a checkpoint, not the end of a simulation."""
    state=record.get('state')
    return state in ('complete','incomplete','cancelled') or (
        state=='paused_localisation' and
        record.get('localisation_recovery',{}).get('state')=='failed')


class InspectionStartup:
    """Wait stationary for the same fresh, stable evidence used for resuming."""
    def __init__(self,guard,now,report):
        self.guard=guard
        self.recovery=StoppedRecovery(now,report,guard.recovery_timeout,
                                      **guard.recovery_options)

    def update(self,now,report):
        status=self.recovery.update(now,report,self.guard.reasons(report))
        return {**status,'state':('ready_to_start' if status['state']=='ready_to_resume'
                                else status['state'])}
