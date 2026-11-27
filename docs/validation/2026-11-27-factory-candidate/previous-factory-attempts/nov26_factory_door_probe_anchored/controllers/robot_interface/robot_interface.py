from pathlib import Path
import traceback
try:
    exec(compile(Path(__file__).with_name('implementation.txt').read_text(encoding='utf-8'),__file__,'exec'),globals())
except BaseException:
    (Path(__file__).resolve().parents[2]/'controller_error.txt').write_text(traceback.format_exc())
    raise
