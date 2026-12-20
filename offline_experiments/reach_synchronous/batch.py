"""Share read-only imports on Linux. Each child creates its own CPU environment."""

import os
import sys
import traceback
from run import main

if __name__ == "__main__":
    binary, workers = sys.argv[1], int(sys.argv[2])
    children = []
    for worker in range(workers):
        pid = os.fork()
        if pid == 0:
            try:
                main(binary, 5 + worker, 100, workers)
            except Exception:
                traceback.print_exc()
                os._exit(1)
            os._exit(0)
        children.append(pid)
    codes = [os.waitpid(pid, 0)[1] for pid in children]
    print("workers", codes, flush=True)
    os._exit(int(any(codes)))
