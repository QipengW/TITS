"""Run the installed workbook formatter with Windows file-mode compatibility."""
import os
import runpy
import sys

if __name__ == '__main__':
    # Windows has no POSIX descriptor permission bits to copy from the old ZIP.
    # The formatter still flushes, syncs and replaces the workbook atomically.
    if os.name == 'nt' and not hasattr(os, 'fchmod'):
        os.fchmod = lambda descriptor, mode: None
    formatter = sys.argv.pop(1)
    sys.argv[0] = formatter
    runpy.run_path(formatter, run_name='__main__')
