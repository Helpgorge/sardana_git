"""Однократная установка примера по инструкции; меняет MacroPath в Tango DB.
После выполнения перезапустить только MacroServer при отсутствии активных макросов.
"""
from pathlib import Path
import shutil
import tango

source = Path(__file__).with_name("user_macros.py")
destination = Path.home() / "sardana" / "macros"
destination.mkdir(parents=True, exist_ok=True)
target = destination / source.name
if target.exists():
    raise SystemExit(f"Файл уже существует: {target}; сравните и обновите вручную")
shutil.copy2(source, target)
db = tango.Database()
name = "macroserver/test/1"
paths = list(db.get_device_property(name, ["MacroPath"])["MacroPath"])
if str(destination) not in paths:
    paths.append(str(destination))
    db.put_device_property(name, {"MacroPath": paths})
print("MacroPath:", paths)
print("После завершения макросов: systemctl --user restart tango-macroserver.service")
