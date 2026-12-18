# The sequence the arm runs or would run, and where it is. Latched on /sequence_state.

string IDLE=idle          # nothing running: steps are the saved sequence
string RUNNING=running
string DONE=done
string FAILED=failed
string STOPPED=stopped    # by /stop_sequence

string[] steps            # one short readable line per step, in order
int32 current             # index of the step running, or of the one that failed; -1 if none
string state
string message            # result of the last run, or why the saved sequence cannot be read
