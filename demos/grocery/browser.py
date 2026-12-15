from pathlib import Path
import re
import sys

script = Path(sys.argv[1])
probe = r"try\s*\{\s*Atomics\.wait\(HEAP32,\s*0,\s*0,\s*0\);?\s*can_block\s*=\s*true;?\s*\}\s*catch\s*\(e\)\s*\{\}"
script.write_text(re.sub(probe, "", script.read_text()))
