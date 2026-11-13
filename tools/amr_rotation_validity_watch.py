# Compatibility entry; implementation is maintained in the grouped path.
from pathlib import Path as _AMR_entry_path
import sys as _AMR_entry_sys
_AMR_entry_sys.path.insert(0, str(_AMR_entry_path(__file__).resolve().parent))
from _tool_entry import execute as _AMR_execute
_AMR_execute(globals(), 'diagnostics/amr_rotation_validity_watch.py')
